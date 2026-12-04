#pragma once
#ifndef PV_HIK_CAMERA_HPP
#define PV_HIK_CAMERA_HPP

// ============================================================
// 海康 MVS 相机驱动：唯一引用 MVS SDK 的地方。
//
// 层次（自下而上，每层只依赖下层，生命周期全部由 RAII 表达）：
//   第 0 层 MvsRuntime     MV_CC_Initialize/Finalize，进程内引用计数
//   第 1 层 DeviceList     MV_CC_EnumDevices 的结果 + 按 SN 查询（只能在控制线程构造）
//   第 2 层 DeviceSession  设备句柄 + 打开状态 + 在途帧记账 + 异常回调
//   第 3 层 Grabber        图像回调注册 + 启停取流
//   第 4 层 HikCamera      实现 pv::core::ICamera：缓冲池 + 注册 + 取流 + 交付 FrameSink
//
// 零拷贝：相机把自有的 N 块缓存注册给驱动，驱动直写；交付时把"这块缓存什么时候
// 交还驱动"放进 pv::PixelLease（析构 = FreeImageBuffer），只要还有 FramePtr，
// 驱动就拿不回这块缓存，读者永远不可能读到半帧。
//
// 时间：主路径水印锚点（曝光结束）→ CameraClock；水印不可用时降级锁存法。
// ============================================================

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// Windows SDK 的 `interface` 宏会污染 zenoh.hxx 等：先包含 MvCameraControl.h
#include "MvCameraControl.h"

#include "core/camera/camera_clock.h"
#include "core/camera/icamera.h"
#include "libs/protocol/frame_sink.h"

namespace pv::hik
{
    using pv::core::CameraCapabilities;
    using pv::core::CameraDescriptor;
    using pv::core::CameraSettings;
    using pv::core::CameraStats;
    using pv::core::ClockInfo;
    using pv::core::DeviceInfo;
    using pv::core::ICamera;
    using pv::Status;

    // ============================================================
    // 第 0 层：MVS SDK 运行时
    // ============================================================
    class MvsRuntime
    {
    public:
        static std::shared_ptr<MvsRuntime> acquire(); // 失败返回 nullptr
        ~MvsRuntime();
        MvsRuntime(const MvsRuntime &) = delete;
        MvsRuntime &operator=(const MvsRuntime &) = delete;

    private:
        MvsRuntime() = default;
    };

    // ============================================================
    // 第 1 层：设备列表。
    // 枚举结果内存由 SDK 持有且非线程安全：只能在控制线程构造，并立刻 toDeviceInfos() 深拷贝。
    // ============================================================
    class DeviceList
    {
    public:
        explicit DeviceList(unsigned int transport = MV_USB_DEVICE | MV_GIGE_DEVICE);

        static std::string SerialOf(const MV_CC_DEVICE_INFO *info);
        static std::string ModelOf(const MV_CC_DEVICE_INFO *info);
        static std::string NameOf(const MV_CC_DEVICE_INFO *info);
        static std::string AddressOf(const MV_CC_DEVICE_INFO *info);

        int result() const { return result_; }
        unsigned int count() const { return list_.nDeviceNum; }
        const MV_CC_DEVICE_INFO *at(unsigned int index) const;

        // 深拷贝成我们自己的 POD（vendor="hik"），之后不再引用 SDK 列表内存
        std::vector<DeviceInfo> toDeviceInfos(uint64_t now_ns) const;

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

        int open(const MV_CC_DEVICE_INFO *info);
        void close();
        bool isOpen() const { return handle_ != nullptr; }
        const std::string &userDefinedName() const { return user_name_; }
        void *nativeHandle() const { return handle_; }

        // ---- 设备特性 ----
        int setEnumUInt(const char *feature, unsigned int value) const;
        int setInt(const char *feature, uint64_t value) const;
        int setFloat(const char *feature, double value) const;
        int getFloat(const char *feature, double &out) const;
        int getIntValue(const char *feature, uint64_t &out) const;
        int getBool(const char *feature, bool &out) const;
        int setBool(const char *feature, bool value) const;
        uint64_t payloadSize() const;
        int latchTimestamp(uint64_t &unix_ns, uint64_t &device_ticks) const;
        int dumpGenICamXml() const;

        // ---- 异常回调（断线）----
        void setExceptionHandler(std::function<void(unsigned int)> handler);
        void clearExceptionHandler();
        void onSdkException(unsigned int nMsg) const; // SDK 线程，只投递事件

        // ---- 图像缓存归还 ----
        void holdFrame();
        void releaseFrame(MV_FRAME_OUT frame);
        size_t framesInFlight() const;
        size_t peakInFlight() const;
        bool waitFramesIdle(std::chrono::milliseconds timeout) const;

    private:
        void *handle_ = nullptr;
        std::string user_name_;
        mutable std::mutex mtx_;
        mutable std::condition_variable cv_;
        size_t in_flight_ = 0;
        size_t peak_in_flight_ = 0;
        std::function<void(unsigned int)> exception_handler_;
    };

    // ============================================================
    // 第 3 层：取流会话
    // ============================================================
    class Grabber
    {
    public:
        using FrameHandler = std::function<void(MV_FRAME_OUT *frame)>;
        Grabber() = default;
        ~Grabber(); // detach()
        Grabber(const Grabber &) = delete;
        Grabber &operator=(const Grabber &) = delete;

        int attach(std::shared_ptr<DeviceSession> device, FrameHandler handler, unsigned int buffer_nodes);
        int startGrabbing();
        int stopGrabbing();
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
    // 第 4 层：实现 ICamera 的门面（pImpl）
    // ============================================================
    class HikCamera final : public ICamera
    {
    public:
        struct Options
        {
            unsigned int buffers = 8; // 注册给驱动的缓冲区数量 = slots + consumers + 2
        };

        explicit HikCamera(std::string serial, Options options = Options{});
        ~HikCamera() override;
        HikCamera(HikCamera &&) noexcept;
        HikCamera &operator=(HikCamera &&) noexcept;
        HikCamera(const HikCamera &) = delete;
        HikCamera &operator=(const HikCamera &) = delete;

        const CameraDescriptor &descriptor() const override;
        CameraCapabilities capabilities() const override;
        // ICamera::open 只认 DeviceInfo；海康需要 SDK 的 MV_CC_DEVICE_INFO，由 CameraManager
        // 在控制线程用 openNative()（枚举结果指针只在本次调用内有效）。
        Status open(const DeviceInfo &info, const CameraSettings &settings) override;
        Status openNative(const MV_CC_DEVICE_INFO *info, const CameraSettings &settings);
        Status applyAll(const CameraSettings &settings);
        Status applyLive(const CameraSettings &settings) override;
        Status start(FrameSink &sink) override;
        Status stop() override;
        void close() override;
        void setDisconnectHandler(DisconnectHandler handler) override;
        ClockInfo clockInfo() const override;
        CameraStats stats() const override;
        void onClockTick(uint64_t now_ns) override;
        bool isOpen() const override;
        bool isStreaming() const override;

        void *nativeHandleForProbe() const;
        const std::string &serial() const { return serial_; }
        void latchClock(); // 时钟线程：锁存降级样本
        void tickClock();  // 时钟线程：漂移 tick

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
        std::string serial_;
        CameraDescriptor descriptor_;
        Options options_;
    };

    unsigned int PixelFormatFromString(const std::string &name);
} // namespace pv::hik

#endif // PV_HIK_CAMERA_HPP
