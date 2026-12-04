#pragma once
#ifndef PV_TELEMETRY_H
#define PV_TELEMETRY_H

// ============================================================
// 遥测：状态快照（JSON，1–2 Hz）、事件环（最近 64 条）、健康看门狗、PTP 状态。
//
//   * 事件环是"用户看到异常 → 我们定位"的最短路径；每条 {t, level, kind, subject, detail}。
//   * 同一 key 的重复错误 1 s 内合并（rate limit），不刷屏。
//   * PTP 状态由 PtpMonitor 接口提供：Linux 读 pmc/timedatectl，Windows 待验证 → 默认 unlocked。
// ============================================================

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "core/camera/camera_manager.h"

namespace pv::core
{
    struct PtpStatus
    {
        bool locked = false;
        double offset_us = 0;   // 相对 GM 的偏差
        double age_s = 1e9;     // 最近一次有效同步距今
        std::string source = "none";
    };

    // PTP 监控接口（平台实现在 telemetry/ptp_monitor_*.cpp）
    class IPtpMonitor
    {
    public:
        virtual ~IPtpMonitor() = default;
        virtual PtpStatus read() = 0; // 健康线程每 1 s 调一次
        virtual std::string backend() const = 0;
    };

    std::unique_ptr<IPtpMonitor> makePtpMonitor();

    // 事件环
    class EventRing
    {
    public:
        explicit EventRing(size_t capacity = 64) : capacity_(capacity) {}
        void push(const std::string &level, const std::string &kind, const std::string &subject,
                  const std::string &detail, uint64_t t_unix_ns);
        // 同 key 1 s 内只记一条；返回是否真正记录
        bool pushRateLimited(const std::string &key, const std::string &level, const std::string &kind,
                             const std::string &subject, const std::string &detail, uint64_t t_unix_ns,
                             std::chrono::milliseconds window = std::chrono::milliseconds(1000));
        nlohmann::json toJson(size_t limit = 64) const;
        size_t size() const;

    private:
        struct Item
        {
            uint64_t t_ns;
            std::string level, kind, subject, detail;
        };
        const size_t capacity_;
        std::deque<Item> items_;
        std::unordered_map<std::string, uint64_t> last_by_key_;
        mutable std::mutex mtx_;
    };

    struct TelemetryInput
    {
        uint64_t revision = 0;
        std::string zenoh_state = "disconnected"; // connected | standalone | disconnected
        std::vector<DeviceInfo> devices;
        std::vector<CameraRuntimeStats> cameras; // 与 desired 顺序对应，缺 sn 时按索引
        std::vector<std::string> camera_sns;     // 与 cameras 一一对应
        std::vector<std::pair<std::string, nlohmann::json>> pipelines; // sn → pipelines json
        PtpStatus ptp;
        uint64_t start_unix_ns = 0;
        std::string host_id;
    };

    class Telemetry
    {
    public:
        Telemetry();
        void setHostId(const std::string &id) { host_id_ = id; }
        void setStarted(uint64_t t) { start_ns_ = t; }

        // 组装全量快照（任意线程，拿锁拷贝）
        nlohmann::json snapshot(const TelemetryInput &in, uint64_t now_ns) const;
        // 发布（由 app 的遥测线程按 1–2 Hz 调用）
        static void publishJson(const nlohmann::json &j, const std::function<void(const std::string &)> &sink);

        EventRing &events() { return events_; }

        // 健康判定：返回需要进事件环的告警列表
        std::vector<std::string> checkHealth(const TelemetryInput &in, uint64_t now_ns);

    private:
        EventRing events_;
        std::string host_id_;
        uint64_t start_ns_ = 0;
        // 上一次各相机状态的缓存，用于状态变化事件
        std::unordered_map<std::string, CameraState> last_state_;
    };

    nlohmann::json toJson(const PtpStatus &p);
    nlohmann::json toJson(const CameraRuntimeStats &s, const std::string &sn, const std::string &alias);
    nlohmann::json toJson(const CameraState &s);
} // namespace pv::core

#endif // PV_TELEMETRY_H
