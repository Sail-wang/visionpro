#pragma once
#ifndef PV_I_CAMERA_H
#define PV_I_CAMERA_H

// ============================================================
// 相机接口：只有 camera/<vendor>/ 实现它（目前 camera/hik）。
//
// 线程归属：
//   open/applyLive/start/stop/close  只在控制线程调用（串行）
//   setDisconnectHandler            控制线程
//   onDisconnect 回调               由 SDK 异常线程调用，实现层只投递事件，不得阻塞
//   clock()/stats()                 任意线程（内部原子 / 锁）
//   start(sink) 后，sink->publish() 在 SDK 回调线程调用，绝不阻塞
// ============================================================

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "core/common/status.h"
#include "core/discovery/device_registry.h"
#include "libs/protocol/frame_sink.h"

namespace pv::core
{
    enum class CameraState
    {
        Disabled,
        NotFound,
        Opening,
        Configured,
        Streaming,
        Degraded,
        Reconnecting,
        Faulted,
    };

    const char *toString(CameraState s);

    struct CameraDescriptor
    {
        std::string serial; // 主键
        std::string alias;  // 用户可见名（可改）
        std::string vendor; // "hik"
        std::string model;
        std::string transport;
    };

    // 可全量下发，也可只改其中几项；未设置 = 保持
    struct CameraSettings
    {
        std::optional<std::string> pixel_format; // "Mono8" | "BayerRG8" | ...
        std::optional<uint32_t> width;
        std::optional<uint32_t> height;
        std::optional<double> fps;
        std::optional<double> exposure_us;
        std::optional<double> gain_db;

        bool operator==(const CameraSettings &o) const;
        bool operator!=(const CameraSettings &o) const { return !(*this == o); }
        bool empty() const;
    };

    struct CameraCapabilities
    {
        std::vector<std::string> pixel_formats;
        std::vector<std::pair<uint32_t, uint32_t>> resolutions; // 离散档位（按 SensorMode）
        double fps_max = 0;
        bool exposure_live = false;
        bool gain_live = false;
        double exposure_min_us = 0, exposure_max_us = 0;
        double gain_min_db = 0, gain_max_db = 0;
    };

    // 相机时钟状态（10-vision-core §7.4）
    struct ClockInfo
    {
        double offset_ns = 0;        // a：当前偏移
        double skew_ppm = 0;         // b：漂移
        double residual_ns = 0;      // offset 最小值窗口的 1σ
        uint32_t window_frames = 0;
        uint64_t last_fit_unix_ns = 0;
        uint8_t anchor = 1;          // 0=watermark 1=latch_fallback 2=none
        bool valid = false;
        bool ptp_locked = false;
    };

    struct CameraStats
    {
        uint64_t frames = 0;        // 已交付
        uint64_t dropped = 0;       // 空帧 / 失败
        size_t in_flight = 0;       // 已交付未归还
        size_t peak_in_flight = 0;
        double fps = 0;             // EMA
        uint32_t width = 0, height = 0;
    };

    class ICamera
    {
    public:
        virtual ~ICamera() = default;

        using DisconnectHandler = std::function<void(const std::string &sn)>;

        virtual const CameraDescriptor &descriptor() const = 0;
        virtual CameraCapabilities capabilities() const = 0;

        // 幂等；重新 open = 重配。失败返回 Status，内部回到未打开状态
        virtual Status open(const DeviceInfo &info, const CameraSettings &settings) = 0;
        // 只含 live 可改的项（曝光 / 增益 / 帧率，取决于 capabilities）
        virtual Status applyLive(const CameraSettings &settings) = 0;
        // 注册 sink 并取流
        virtual Status start(FrameSink &sink) = 0;
        // 等在途帧归还再停
        virtual Status stop() = 0;
        // 幂等
        virtual void close() = 0;

        virtual void setDisconnectHandler(DisconnectHandler handler) = 0;

        virtual ClockInfo clockInfo() const = 0;
        virtual CameraStats stats() const = 0;
        // 时钟线程每秒调用：水印路径做漂移拟合；锁存降级路径采一个样本（no-op for drivers without a clock）
        virtual void onClockTick(uint64_t /*now_ns*/) {}
        virtual bool isOpen() const = 0;
        virtual bool isStreaming() const = 0;
    };

    using CameraPtr = std::shared_ptr<ICamera>;
} // namespace pv::core

#endif // PV_I_CAMERA_H
