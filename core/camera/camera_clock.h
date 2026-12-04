#pragma once
#ifndef PV_CAMERA_CLOCK_H
#define PV_CAMERA_CLOCK_H

// ============================================================
// CameraClock：设备 tick → Unix ns 的换算（docs/architecture/10-vision-core.md §7）。
//
//   时基：dev_ts_ns = ticks × ns_per_tick（ns_per_tick 必须是 double）
//   主路径（水印锚点）：每帧 raw = host_arrival − wm_abs（曝光结束），窗口取 min；
//                      读出 + USB + 调度只有正向抖动 → 最小值最接近真值。p95 0.12–0.17 ms。
//   漂移：每秒一个 (host_ns, offset_min) 样本，最近 600 个（10 min）最小二乘 offset(t) = a + b·t，
//         残差 > 3σ 剔除；skew_ppm = −b × 1e6。
//   降级（锁存法）：水印不可用时每 2 s / 10 s 一次 DeviceTimestampLatch，16 样本最小二乘；
//         anchor = latch_fallback，valid 残差阈值放宽到 3 ms。
//
// 线程归属：
//   onWatermarkFrame() 只在 SDK 回调线程调用（唯一写窗口的线程，无锁、O(1)）；
//   onLatchSample()/tick()/info() 在时钟线程调用；
//   toUnixNs()/valid() 任意线程（只读原子量）。
// ============================================================

#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <utility>

#include "core/camera/icamera.h"

namespace pv::core
{
    class CameraClock
    {
    public:
        explicit CameraClock(double ns_per_tick = 0.0);

        void setNsPerTick(double ns_per_tick);
        double nsPerTick() const { return ns_per_tick_.load(std::memory_order_relaxed); }
        void setPtpLocked(bool locked);

        // 设备 tick → 设备时间 ns（无偏移）
        double deviceTicksToNs(uint64_t ticks) const;

        // 主路径：每帧调用（SDK 回调线程）。
        //   dev_ts_ns               DeviceTimestamp 换算后的设备时间 ns
        //   wm_sec/wm_cycle/wm_off  SDK 解析好的水印三字段（nSecondCount/nCycleCount/nCycleOffset）
        //   host_arrival_ns         回调入口读到的 CLOCK_REALTIME
        //   has_watermark           水印是否有效；false 时只更新 last_frame_unix_ns
        void onWatermarkFrame(double dev_ts_ns, uint32_t wm_sec, uint32_t wm_cycle, uint32_t wm_offset,
                              uint64_t host_arrival_ns, bool has_watermark);

        // 降级路径：锁存样本（时钟线程）
        void onLatchSample(uint64_t host_ns, double dev_ts_ns);

        // 时钟线程每秒调用：记录漂移样本、拟合
        void tick(uint64_t host_now_ns);

        // 设备时间 → Unix ns（线性补偿后的偏移）
        double toUnixNs(double dev_ts_ns) const;

        ClockInfo info() const;
        bool valid() const;

        // 水印时戳（ns，30 s 窗口内）：sec*1e9 + cycle*125000 + off*20
        static double watermarkNs(uint32_t sec, uint32_t cycle, uint32_t offset);
        // 用主时基解 30 s 回绕
        static double watermarkAbsolute(double dev_ts_ns, double wm_ns);

        static constexpr uint32_t kWindowFrames = 64;
        static constexpr size_t kDriftSamples = 600;
        static constexpr size_t kLatchSamples = 16;
        static constexpr double kWatermarkWindowNs = 30e9;

    private:
        void fitDriftLocked();

        std::atomic<double> ns_per_tick_{0.0};
        std::atomic<bool> ptp_locked_{false};

        // ---- 以下只由 SDK 回调线程读写 ----
        std::deque<double> window_;
        std::deque<double> minq_; // 单调队列：窗口最小值 O(1)
        double sum_ = 0.0, sumsq_ = 0.0;

        // ---- 窗口结果的原子镜像 ----
        std::atomic<double> offset_ns_{0.0};
        std::atomic<double> residual_ns_{1e9};
        std::atomic<uint32_t> window_frames_{0};
        std::atomic<uint64_t> last_frame_unix_ns_{0};

        // ---- 拟合结果（tick 写，toUnixNs 读）----
        std::atomic<double> fit_a_{0.0};
        std::atomic<double> fit_b_{0.0};
        std::atomic<double> fit_ref_ns_{0.0};
        std::atomic<bool> has_fit_{false};
        std::atomic<uint64_t> last_fit_unix_ns_{0};
        std::atomic<uint8_t> anchor_{2}; // 0=watermark 1=latch 2=none

        // ---- 时钟线程私有 ----
        std::deque<std::pair<double, double>> drift_; // (host_s, offset_ns)
        std::deque<std::pair<double, double>> latch_; // (dev_s, host−dev)
        uint64_t last_tick_ns_ = 0;
        uint64_t last_latch_ns_ = 0;
        uint64_t start_ns_ = 0;
        bool last_offset_valid_ = false;
        double last_offset_min_ = 0.0;
        mutable std::mutex mtx_;
    };
} // namespace pv::core

#endif // PV_CAMERA_CLOCK_H
