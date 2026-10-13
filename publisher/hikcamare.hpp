#pragma once
#ifndef HIKCAMARE_HPP
#define HIKCAMARE_HPP

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "MvCameraControl.h"

// zenoh 只在实现文件里出现：本头文件只用前向声明，加上一个「按值返回 zenoh::Publisher」的工厂类型，
// 实例由拥有完整 zenoh 头文件的调用者（publisher/viewer/test）提供。
namespace zenoh
{
    class Publisher;
}

// 层次结构（自下而上，每层只依赖下层，生命周期全部由 RAII 类型表达）：
//   第 0 层 MvsRuntime     MV_CC_Initialize/Finalize
//   第 1 层 DeviceList     MV_CC_EnumDevices 的结果 + 按 SN 查询
//   第 2 层 DeviceSession  设备句柄（Create/Destroy）+ 打开状态（Open/Close）+ 图像缓存归还记账
//   第 3 层 Grabber        图像回调注册 + 启停取流
//   第 4 层 HikCamare      门面：设备会话 + 取流 + Zenoh 发布 + 时标标定
namespace hikcamare
{
    // ============================================================
    // 第 0 层：MVS SDK 运行时
    // MV_CC_Initialize()/MV_CC_Finalize() 的 RAII 包装。进程内引用计数：
    // 首个 acquire() 完成初始化，最后一个引用释放时反初始化。
    // 设备列表与设备句柄的有效性都依赖 SDK 处于初始化状态，因此持有设备的一方应同时持有运行时。
    // ============================================================
    class MvsRuntime
    {
    public:
        // 初始化失败返回 nullptr
        static std::shared_ptr<MvsRuntime> acquire();

        ~MvsRuntime();
        MvsRuntime(const MvsRuntime &) = delete;
        MvsRuntime &operator=(const MvsRuntime &) = delete;

    private:
        MvsRuntime() = default;
    };

    // ============================================================
    // 第 1 层：设备列表
    // 设备信息内存由 SDK 持有（随 MvsRuntime 释放），本类只负责枚举、查询与字符串转换，
    // 因此不需要（也没有对应的）释放接口。
    // ============================================================
    class DeviceList
    {
    public:
        // transport: 传输层掩码，如 MV_USB_DEVICE | MV_GIGE_DEVICE
        explicit DeviceList(unsigned int transport = MV_USB_DEVICE);

        // 设备信息里的定长字符串字段（不保证有终止符），安全转 std::string
        static std::string SerialOf(const MV_CC_DEVICE_INFO *info);
        static std::string NameOf(const MV_CC_DEVICE_INFO *info);

        // MV_CC_EnumDevices 的返回码
        int result() const { return result_; }
        unsigned int count() const { return list_.nDeviceNum; }
        // 越界返回 nullptr
        const MV_CC_DEVICE_INFO *at(unsigned int index) const;
        // 按序列号查找，找不到返回 nullptr
        const MV_CC_DEVICE_INFO *findBySerial(const std::string &sn) const;

    private:
        MV_CC_DEVICE_INFO_LIST list_{};
        int result_ = MV_OK;
    };

    // ============================================================
    // 第 2 层：设备会话
    // 句柄（CreateHandle/DestroyHandle）+ 打开状态（OpenDevice/CloseDevice）+ 图像缓存归还记账。
    //
    // 必须用 shared_ptr 持有：每个引用 SDK 图像缓存的 Zenoh payload 都会强引用它，
    // 因此 close() 只会在「没有在途帧」时发生，也绝不会提前释放仍被引用的图像缓存内存。
    // ============================================================
    class DeviceSession
    {
    public:
        DeviceSession() = default;
        ~DeviceSession(); // close()
        DeviceSession(const DeviceSession &) = delete;
        DeviceSession &operator=(const DeviceSession &) = delete;

        // CreateHandle + OpenDevice；任一步失败都会回滚到未打开状态
        int open(const MV_CC_DEVICE_INFO *info);
        // CloseDevice + DestroyHandle，幂等；仍有在途帧时拒绝关闭（打印原因并返回）
        void close();
        bool isOpen() const { return handle_ != nullptr; }
        const std::string &userDefinedName() const { return user_name_; }

        // 仅供 MVS C API 使用（取流与特性访问已在内部使用）
        void *nativeHandle() const { return handle_; }

        // ---- 设备特性 ----
        int setEnumUInt(const char *feature, unsigned int value) const;
        int getIntValue(const char *feature, uint64_t &out) const;
        // 锁存设备时间戳：同一时刻取回设备 tick 与主机 Unix 纳秒（system_clock）
        int latchTimestamp(uint64_t &unix_ns, uint64_t &device_ticks) const;
        int dumpGenICamXml() const;

        // ---- 图像缓存归还（payload 的 deleter 可能在任意 Zenoh 线程执行）----
        // 把 SDK 图像缓存借给 Zenoh 之前调用 holdFrame()，payload 释放时调用 releaseFrame()
        void holdFrame();
        void releaseFrame(MV_FRAME_OUT frame);
        size_t framesInFlight() const;
        bool waitFramesIdle(std::chrono::milliseconds timeout) const;

    private:
        void *handle_ = nullptr; // MV_CC_CreateHandle 生成的句柄
        std::string user_name_;
        mutable std::mutex mtx_;
        mutable std::condition_variable cv_;
        size_t in_flight_ = 0; // 已借给 Zenoh、尚未归还的帧数
    };

    // ============================================================
    // 第 3 层：取流会话
    // 回调注册（RegisterImageCallBackEx2，bAutoFree=false）+ 启停采集。
    // 注册与取流分开：attach() 一次注册，startGrabbing()/stopGrabbing() 可反复启停。
    // 回调上下文由本类自持：detach() 会确认正在执行的回调已退出，SDK 不会拿到悬空 pUser。
    // ============================================================
    class Grabber
    {
    public:
        // 一帧的处理器。frame 指向 SDK 内部缓存（bAutoFree=false），由处理器负责归还。
        using FrameHandler = std::function<void(MV_FRAME_OUT *frame)>;

        Grabber() = default;
        ~Grabber(); // detach()
        Grabber(const Grabber &) = delete;
        Grabber &operator=(const Grabber &) = delete;

        // 设置缓存节点数 + 注册图像回调（幂等：重复调用会先释放旧上下文）
        int attach(std::shared_ptr<DeviceSession> device, FrameHandler handler, unsigned int buffer_nodes);
        // 开始/停止取流（回调注册保持不变，可反复调用），幂等
        int startGrabbing();
        // 停止取流：先关闭发布闸门并在途帧归还完毕，再调用 MV_CC_StopGrabbing
        int stopGrabbing();
        // 停止取流并释放回调上下文（幂等）；析构函数也会调用
        void detach();
        bool isGrabbing() const { return grabbing_; }

    private:
        struct CallbackContext;
        static void __stdcall Trampoline(MV_FRAME_OUT *frame, void *user, bool auto_free);

        std::shared_ptr<DeviceSession> device_; // 借出的图像缓存需要归还的目标
        std::shared_ptr<CallbackContext> ctx_;
        void *handle_ = nullptr;
        bool grabbing_ = false;
    };

    // ============================================================
    // 第 4 层：相机门面
    // 组合「设备会话 + 取流 + Zenoh 发布」，对外只暴露生命周期与启停。
    // 实现细节（含 zenoh 类型）全部藏在 Impl，因此本头文件不依赖 zenoh。
    // ============================================================
    class HikCamare
    {
    public:
        // 为每台相机创建一个发布者；由上层在拥有 zenoh 完整类型的地方提供
        using PublisherFactory = std::function<zenoh::Publisher(std::string)>;

        // SDK 内部图像缓存节点数：回调把图像缓存交给 Zenoh 之后才归还，
        // 节点数不足时 Zenoh 稍慢就会丢帧。每个节点占一份 payload 大小的内存。
        static constexpr unsigned int kImageBufferNodes = 8;

        HikCamare();
        explicit HikCamare(std::string sn_code);
        ~HikCamare(); // deactivate()

        HikCamare(HikCamare &&other) noexcept;
        HikCamare &operator=(HikCamare &&other) noexcept;
        HikCamare(const HikCamare &) = delete;
        HikCamare &operator=(const HikCamare &) = delete;

        // 打开设备（按 SN 在 devices 中查找）、建立发布者、标定时标、注册回调
        int activate(const DeviceList &devices, const PublisherFactory &makePublisher);
        // 开始/停止取流，可反复调用
        int start();
        int stop();
        // 释放全部资源（幂等），析构函数也会调用
        int deactivate();
        // 用锁存法标定「设备 tick -> Unix 纳秒」偏移
        int calibrateTimestamp();

        bool isGrabbing() const;
        // 诊断用：当前已借给 Zenoh、尚未归还给 SDK 的帧数
        size_t framesInFlight() const;
        const std::string &serialNumber() const { return sn_code_; }

        void debug() const;

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
        std::string sn_code_;
        std::string cam_name_;
    };
} // namespace hikcamare

#endif // HIKCAMARE_HPP
