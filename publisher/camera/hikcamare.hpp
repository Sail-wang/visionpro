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
#include "frame_sink.h"

// 层次结构（自下而上，每层只依赖下层，生命周期全部由 RAII 类型表达）：
//   第 0 层 MvsRuntime     MV_CC_Initialize/Finalize，进程内引用计数
//   第 1 层 DeviceList     MV_CC_EnumDevices 的结果 + 按 SN 查询
//   第 2 层 DeviceSession  设备句柄 + 打开状态 + 在途帧记账
//   第 3 层 Grabber        图像回调注册 + 启停取流
//   第 4 层 HikCamare      门面（pImpl）：缓冲区池 + 注册 + 取流 + 交付 pv::FrameSink
//
// 零拷贝路径：相机把自有的 N 块缓存注册给驱动，驱动直写；交付时把"这块缓存什么时候
// 交还驱动"放进 pv::Frame 的 owner（shared_ptr 自定义 deleter）里，因此
// 只要还有 FramePtr，驱动就拿不回这块缓存，读者永远不可能读到半帧。
// 本层不依赖任何通信库：帧交给 pv::FrameSink，去向由使用方决定。
namespace hikcamare
{
    // ============================================================
    // 第 0 层：MVS SDK 运行时
    // 设备列表与设备句柄的有效性都依赖 SDK 处于初始化状态，
    // 因此持有设备的一方应同时持有运行时。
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
    // 设备信息内存由 SDK 持有（随 MvsRuntime 释放），本类只做枚举与查询。
    // ============================================================
    class DeviceList
    {
    public:
        // transport: 传输层掩码，如 MV_USB_DEVICE | MV_GIGE_DEVICE
        explicit DeviceList(unsigned int transport = MV_USB_DEVICE);

        // 设备信息里的定长字符串字段（不保证有终止符），安全转 std::string
        static std::string SerialOf(const MV_CC_DEVICE_INFO *info);
        static std::string NameOf(const MV_CC_DEVICE_INFO *info);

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
    // 必须用 shared_ptr 持有：每个尚未归还的帧都会强引用它，因此 close() 不会在
    // 还有帧在途时发生，也绝不会提前释放仍被引用的图像缓存。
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
        // CloseDevice + DestroyHandle，幂等；仍有在途帧时拒绝关闭
        void close();
        bool isOpen() const { return handle_ != nullptr; }
        const std::string &userDefinedName() const { return user_name_; }

        // 仅供 MVS C API 使用
        void *nativeHandle() const { return handle_; }

        // ---- 设备特性 ----
        int setEnumUInt(const char *feature, unsigned int value) const;
        int getIntValue(const char *feature, uint64_t &out) const;
        // MV_CC_GetPayloadSize：单帧最大负载，失败返回 0
        uint64_t payloadSize() const;
        // 锁存设备时间戳：同一时刻取回设备 tick 与主机 Unix 纳秒
        int latchTimestamp(uint64_t &unix_ns, uint64_t &device_ticks) const;
        int dumpGenICamXml() const;

        // ---- 图像缓存归还 ----
        // 交付一帧前 holdFrame()，帧的 owner 析构时 releaseFrame() 归还驱动
        void holdFrame();
        void releaseFrame(MV_FRAME_OUT frame);
        size_t framesInFlight() const;
        bool waitFramesIdle(std::chrono::milliseconds timeout) const;

    private:
        void *handle_ = nullptr;
        std::string user_name_;
        mutable std::mutex mtx_;
        mutable std::condition_variable cv_;
        size_t in_flight_ = 0;
    };

    // ============================================================
    // 第 3 层：取流会话
    // 回调上下文由本类自持：detach() 会确认正在执行的回调已退出，
    // SDK 不会拿到悬空 pUser。
    // ============================================================
    class Grabber
    {
    public:
        // 一帧的处理器。frame 指向驱动缓存（bAutoFree=false），由处理器负责归还。
        using FrameHandler = std::function<void(MV_FRAME_OUT *frame)>;

        Grabber() = default;
        ~Grabber(); // detach()
        Grabber(const Grabber &) = delete;
        Grabber &operator=(const Grabber &) = delete;

        // 注册图像回调。buffer_nodes == 0 表示调用方已把自有缓冲区注册给驱动，
        // 不需要 SDK 自己的缓存节点。
        int attach(std::shared_ptr<DeviceSession> device, FrameHandler handler, unsigned int buffer_nodes);
        int startGrabbing();
        // 停止取流：先关闭发布闸门并等在途帧归还，再调用 MV_CC_StopGrabbing
        int stopGrabbing();
        // 停止取流并释放回调上下文（幂等）；析构函数也会调用
        void detach();
        bool isGrabbing() const { return grabbing_; }

    private:
        struct CallbackContext;
        static void __stdcall Trampoline(MV_FRAME_OUT *frame, void *user, bool auto_free);

        std::shared_ptr<DeviceSession> device_;
        std::shared_ptr<CallbackContext> ctx_;
        void *handle_ = nullptr;
        bool grabbing_ = false;
    };

    // ============================================================
    // 第 4 层：相机门面（pImpl）
    // ============================================================
    class HikCamare
    {
    public:
        struct Options
        {
            // 注册给驱动的图像缓冲区数量：决定最多有多少帧可以同时在途
            unsigned int buffers = 8;
        };

        HikCamare();
        explicit HikCamare(std::string sn_code);
        ~HikCamare(); // deactivate()

        HikCamare(HikCamare &&other) noexcept;
        HikCamare &operator=(HikCamare &&other) noexcept;
        HikCamare(const HikCamare &) = delete;
        HikCamare &operator=(const HikCamare &) = delete;

        // 打开设备（按 SN）、标定时标、分配并注册缓冲区、接上回调。
        // sink 由相机持有引用，保证回调期间它一定存活。
        int activate(const DeviceList &devices, std::shared_ptr<pv::FrameSink> sink, Options options = Options{});
        // 开始/停止取流，可反复调用
        int start();
        int stop();
        // 释放全部资源（幂等），析构函数也会调用
        int deactivate();
        // 用锁存法标定「设备 tick -> Unix 纳秒」偏移
        int calibrateTimestamp();

        bool isGrabbing() const;
        // 诊断：已交付给 sink、尚未归还给驱动的帧数
        size_t framesInFlight() const;
        const std::string &serialNumber() const { return sn_code_; }
        const std::string &cameraName() const { return cam_name_; }

        void debug() const;

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
        std::string sn_code_;
        std::string cam_name_;
    };
} // namespace hikcamare

#endif // HIKCAMARE_HPP
