#include "camera_clock.h"

#include <algorithm>
#include <cmath>

namespace pv::core
{
    CameraClock::CameraClock(double ns_per_tick) : ns_per_tick_(ns_per_tick) {}

    void CameraClock::setNsPerTick(double ns_per_tick) { ns_per_tick_.store(ns_per_tick, std::memory_order_relaxed); }

    void CameraClock::setPtpLocked(bool locked) { ptp_locked_.store(locked, std::memory_order_relaxed); }

    double CameraClock::deviceTicksToNs(uint64_t ticks) const
    {
        return static_cast<double>(ticks) * ns_per_tick_.load(std::memory_order_relaxed);
    }

    double CameraClock::watermarkNs(uint32_t sec, uint32_t cycle, uint32_t offset)
    {
        // 实测编码：sec 0..29、cycle 0..7999 (8 kHz)、offset 0..6249 (20 ns)
        return static_cast<double>(sec) * 1e9 + static_cast<double>(cycle) * 125000.0 +
               static_cast<double>(offset) * 20.0;
    }

    double CameraClock::watermarkAbsolute(double dev_ts_ns, double wm_ns)
    {
        const double w = kWatermarkWindowNs;
        const double diff = std::fmod(dev_ts_ns - wm_ns, w);
        const double wrapped = diff < 0 ? diff + w : diff;
        return dev_ts_ns - wrapped;
    }

    void CameraClock::onWatermarkFrame(double dev_ts_ns, uint32_t wm_sec, uint32_t wm_cycle, uint32_t wm_offset,
                                       uint64_t host_arrival_ns, bool has_watermark)
    {
        // 帧的采集时刻（曝光开始）映射到主机时间，用于状态里的 age
        const double t = toUnixNs(dev_ts_ns);
        if (t > 0)
            last_frame_unix_ns_.store(static_cast<uint64_t>(t), std::memory_order_relaxed);

        if (!has_watermark)
            return;

        const double wm_abs = watermarkAbsolute(dev_ts_ns, watermarkNs(wm_sec, wm_cycle, wm_offset));
        const double raw = static_cast<double>(host_arrival_ns) - wm_abs;
        if (!std::isfinite(raw) || raw <= 0 || raw > 1e19)
            return; // 水印解析异常（主机到达不可能早于设备时基，也不可能离谱到 1e19）
        // 水印时基必须与 DeviceTimestamp 同轴：wm ≈ 曝光结束 ≈ dev + 曝光（≤ 几百 ms）。
        // 若 (dev − wm) mod 30s 达到秒级，说明水印的 0..29 s 计数器与 dev 不同源（例如相机先运行了一段时间
        // 才开水印），此时解卷绕无意义，丢弃该样本（has_wm 视为 false，走锁存降级）。
        double gap = std::fmod(dev_ts_ns - wm_abs, kWatermarkWindowNs);
        if (gap < 0)
            gap += kWatermarkWindowNs;
        if (gap > 1e9)
        {
            anchor_.store(2, std::memory_order_relaxed);
            return;
        }

        anchor_.store(0, std::memory_order_relaxed);
        window_.push_back(raw);
        sum_ += raw;
        sumsq_ += raw * raw;
        while (!minq_.empty() && minq_.back() > raw)
            minq_.pop_back();
        minq_.push_back(raw);

        if (window_.size() > kWindowFrames)
        {
            const double out = window_.front();
            window_.pop_front();
            sum_ -= out;
            sumsq_ -= out * out;
            if (!minq_.empty() && minq_.front() == out)
                minq_.pop_front();
        }

        const double mn = minq_.empty() ? raw : minq_.front();
        offset_ns_.store(mn, std::memory_order_relaxed);
        window_frames_.store(static_cast<uint32_t>(window_.size()), std::memory_order_relaxed);

        // 窗口 1σ（相对最小值的抖动）
        const double n = static_cast<double>(window_.size());
        const double mean = sum_ / n;
        const double var = std::max(0.0, sumsq_ / n - mean * mean);
        residual_ns_.store(std::sqrt(var), std::memory_order_relaxed);
    }

    void CameraClock::onLatchSample(uint64_t host_ns, double dev_ts_ns)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (anchor_.load(std::memory_order_relaxed) == 0)
            return; // 水印可用时不混入锁存样本
        anchor_.store(1, std::memory_order_relaxed);
        last_frame_unix_ns_.store(host_ns, std::memory_order_relaxed);
        if (start_ns_ == 0)
            start_ns_ = host_ns;
        latch_.emplace_back(static_cast<double>(host_ns - start_ns_) * 1e-9,
                            static_cast<double>(host_ns) - dev_ts_ns);
        if (latch_.size() > kLatchSamples)
            latch_.pop_front();
        last_latch_ns_ = host_ns;

        // 最小二乘 offset(t) = a + b·t。偏移量量级 ~1e18 ns，直接 OLS 会发生灾难性抵消，
        // 必须先减去首样本偏移 o0，拟合 delta(t) = a' + b·t，再还原 a = a' + o0。
        if (latch_.size() >= 4)
        {
            const double o0 = latch_.front().second;
            double st = 0, so = 0, stt = 0, sto = 0;
            for (const auto &[t, o] : latch_)
            {
                const double d = o - o0;
                st += t;
                so += d;
                stt += t * t;
                sto += t * d;
            }
            const double n = static_cast<double>(latch_.size());
            const double den = n * stt - st * st;
            const double span_s = latch_.back().first - latch_.front().first;
            const bool enough_span = span_s >= 60.0;
            if (std::fabs(den) > 1e-9 && enough_span)
            {
                const double b = (n * sto - st * so) / den;
                const double a = (so - b * st) / n + o0;
                fit_a_.store(a, std::memory_order_relaxed);
                fit_b_.store(b, std::memory_order_relaxed);
                fit_ref_ns_.store(static_cast<double>(start_ns_), std::memory_order_relaxed);
                has_fit_.store(true, std::memory_order_relaxed);
                last_fit_unix_ns_.store(host_ns, std::memory_order_relaxed);
                offset_ns_.store(a + b * (static_cast<double>(host_ns - start_ns_) * 1e-9),
                                 std::memory_order_relaxed);
            }
            else
            {
                const double a = so / n + o0;
                fit_a_.store(a, std::memory_order_relaxed);
                fit_b_.store(0.0, std::memory_order_relaxed);
                fit_ref_ns_.store(static_cast<double>(start_ns_), std::memory_order_relaxed);
                has_fit_.store(true, std::memory_order_relaxed);
                last_fit_unix_ns_.store(host_ns, std::memory_order_relaxed);
                offset_ns_.store(a, std::memory_order_relaxed);
            }
            // 残差
            double ss = 0;
            const double fa = fit_a_.load(), fb = fit_b_.load();
            for (const auto &[t, o] : latch_)
            {
                const double e = o - (fa + fb * t);
                ss += e * e;
            }
            residual_ns_.store(std::sqrt(ss / n), std::memory_order_relaxed);
            window_frames_.store(static_cast<uint32_t>(latch_.size()), std::memory_order_relaxed);
        }
    }

    void CameraClock::tick(uint64_t host_now_ns)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        const uint8_t anchor = anchor_.load(std::memory_order_relaxed);
        if (anchor == 2)
        {
            last_tick_ns_ = host_now_ns;
            return; // 还没有任何样本
        }
        // 两种锚点都用 offset-vs-time 做漂移拟合（offset 取当前窗口/锁存给出的值）
        if (!last_offset_valid_)
        {
            last_offset_min_ = offset_ns_.load(std::memory_order_relaxed);
            last_offset_valid_ = true;
            start_ns_ = host_now_ns;
        }
        const double off = offset_ns_.load(std::memory_order_relaxed);
        drift_.emplace_back(static_cast<double>(host_now_ns - start_ns_) * 1e-9, off);
        if (drift_.size() > kDriftSamples)
            drift_.pop_front();
        if (drift_.size() >= 10 && (drift_.size() % 10 == 0 || last_tick_ns_ == 0))
            fitDriftLocked();
        last_tick_ns_ = host_now_ns;
    }

    void CameraClock::fitDriftLocked()
    {
        if (drift_.size() < 2)
            return;
        const double o0 = drift_.front().second; // 去均值：偏移量量级 ~1e18 ns

        auto fit = [&](const std::vector<uint8_t> *mask, double &a, double &b) {
            double st = 0, so = 0, stt = 0, sto = 0, n = 0;
            for (size_t i = 0; i < drift_.size(); ++i)
            {
                if (mask && !(*mask)[i])
                    continue;
                const auto &[t, o] = drift_[i];
                const double d = o - o0;
                st += t;
                so += d;
                stt += t * t;
                sto += t * d;
                n += 1;
            }
            if (n < 2)
                return false;
            const double den = n * stt - st * st;
            if (std::fabs(den) < 1e-12)
                return false;
            b = (n * sto - st * so) / den;
            a = (so - b * st) / n;
            return true;
        };
        double a = 0, b = 0;
        if (!fit(nullptr, a, b))
            return;
        // 残差 3σ 剔除（USB 偶发 3–10 ms 抖动）
        std::vector<double> resid(drift_.size());
        double ss = 0;
        for (size_t i = 0; i < drift_.size(); ++i)
        {
            resid[i] = (drift_[i].second - o0) - (a + b * drift_[i].first);
            ss += resid[i] * resid[i];
        }
        const double sigma = std::sqrt(ss / static_cast<double>(drift_.size()));
        std::vector<uint8_t> keep(drift_.size(), 1);
        size_t removed = 0;
        for (size_t i = 0; i < resid.size(); ++i)
            if (std::fabs(resid[i]) > 3 * std::max(sigma, 1.0))
            {
                keep[i] = 0;
                ++removed;
            }
        if (removed && !fit(&keep, a, b))
            return;

        fit_a_.store(a + o0, std::memory_order_relaxed);
        fit_b_.store(b, std::memory_order_relaxed);
        fit_ref_ns_.store(static_cast<double>(start_ns_), std::memory_order_relaxed);
        has_fit_.store(true, std::memory_order_relaxed);
        last_fit_unix_ns_.store(last_tick_ns_, std::memory_order_relaxed);
        residual_ns_.store(std::max(1.0, sigma), std::memory_order_relaxed);
    }

    double CameraClock::toUnixNs(double dev_ts_ns) const
    {
        const double off = offset_ns_.load(std::memory_order_relaxed);
        if (has_fit_.load(std::memory_order_relaxed))
        {
            const double ref = fit_ref_ns_.load(std::memory_order_relaxed);
            const double t = dev_ts_ns + off; // 近似：主机时刻 = 设备时刻 + 粗偏移
            return dev_ts_ns + fit_a_.load(std::memory_order_relaxed) +
                   fit_b_.load(std::memory_order_relaxed) * (t - ref) * 1e-9;
        }
        return dev_ts_ns + off;
    }

    bool CameraClock::valid() const
    {
        if (ns_per_tick_.load(std::memory_order_relaxed) <= 0)
            return false;
        if (!ptp_locked_.load(std::memory_order_relaxed))
            return false;
        const double res = residual_ns_.load(std::memory_order_relaxed);
        const uint8_t anchor = anchor_.load(std::memory_order_relaxed);
        const uint64_t last = last_frame_unix_ns_.load(std::memory_order_relaxed);
        if (last == 0)
            return false;
        const uint64_t now = 0; // 由调用方判定 age；这里只看残差与锚点
        (void)now;
        if (anchor == 0)
            return res < 1e6;
        if (anchor == 1)
            return res < 3e6;
        return false;
    }

    ClockInfo CameraClock::info() const
    {
        ClockInfo c;
        c.offset_ns = offset_ns_.load(std::memory_order_relaxed);
        // b 的单位是 ns/s（t 轴是秒）→ ppm = b / 1e9 * 1e6 = b / 1000
        c.skew_ppm = -fit_b_.load(std::memory_order_relaxed) / 1000.0;
        c.residual_ns = residual_ns_.load(std::memory_order_relaxed);
        c.window_frames = window_frames_.load(std::memory_order_relaxed);
        c.last_fit_unix_ns = last_fit_unix_ns_.load(std::memory_order_relaxed);
        c.anchor = anchor_.load(std::memory_order_relaxed);
        c.ptp_locked = ptp_locked_.load(std::memory_order_relaxed);
        c.valid = valid();
        return c;
    }
} // namespace pv::core
