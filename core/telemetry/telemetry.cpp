#include "telemetry.h"

#include <chrono>
#include <unordered_map>

namespace pv::core
{
    // ============================================================
    // EventRing
    // ============================================================
    void EventRing::push(const std::string &level, const std::string &kind, const std::string &subject,
                         const std::string &detail, uint64_t t_unix_ns)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        items_.push_back({t_unix_ns, level, kind, subject, detail});
        while (items_.size() > capacity_)
            items_.pop_front();
    }

    bool EventRing::pushRateLimited(const std::string &key, const std::string &level, const std::string &kind,
                                    const std::string &subject, const std::string &detail, uint64_t t_unix_ns,
                                    std::chrono::milliseconds window)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        auto it = last_by_key_.find(key);
        if (it != last_by_key_.end() && t_unix_ns - it->second < static_cast<uint64_t>(window.count()) * 1000000ULL)
            return false;
        last_by_key_[key] = t_unix_ns;
        items_.push_back({t_unix_ns, level, kind, subject, detail});
        while (items_.size() > capacity_)
            items_.pop_front();
        // 防止 key 表无限增长
        if (last_by_key_.size() > 256)
            last_by_key_.clear();
        return true;
    }

    size_t EventRing::size() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return items_.size();
    }

    nlohmann::json EventRing::toJson(size_t limit) const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        nlohmann::json arr = nlohmann::json::array();
        const size_t start = items_.size() > limit ? items_.size() - limit : 0;
        for (size_t i = start; i < items_.size(); ++i)
        {
            const auto &it = items_[i];
            arr.push_back({{"t", it.t_ns / 1000000000ULL}, {"t_ns", it.t_ns}, {"level", it.level}, {"kind", it.kind},
                           {"subject", it.subject}, {"detail", it.detail}});
        }
        return arr;
    }

    // ============================================================
    // Telemetry
    // ============================================================
    Telemetry::Telemetry() = default;

    nlohmann::json toJson(const CameraState &s) { return toString(s); }

    nlohmann::json toJson(const PtpStatus &p)
    {
        return {{"locked", p.locked}, {"offset_us", p.offset_us}, {"age_s", p.age_s}, {"source", p.source}};
    }

    nlohmann::json toJson(const CameraRuntimeStats &s, const std::string &sn, const std::string &alias)
    {
        nlohmann::json j;
        j["sn"] = sn;
        j["alias"] = alias;
        j["state"] = toString(s.state);
        if (!s.last_error.empty())
            j["last_error"] = s.last_error;
        j["open_failures"] = s.open_failures;
        j["generation"] = s.generation;
        j["fps"] = s.camera.fps;
        j["frames"] = s.camera.frames;
        j["dropped"] = s.camera.dropped;
        j["in_flight"] = s.camera.in_flight;
        j["peak_in_flight"] = s.camera.peak_in_flight;
        j["width"] = s.camera.width;
        j["height"] = s.camera.height;
        nlohmann::json c;
        c["valid"] = s.clock.valid;
        c["anchor"] = s.clock.anchor; // 0=watermark 1=latch 2=none
        c["offset_ns"] = s.clock.offset_ns;
        c["residual_ns"] = s.clock.residual_ns;
        c["skew_ppm"] = s.clock.skew_ppm;
        c["window_frames"] = s.clock.window_frames;
        j["clock"] = c;
        nlohmann::json h;
        h["published"] = s.hub.published;
        h["overwritten"] = s.hub.overwritten;
        h["in_flight"] = s.hub.in_flight;
        h["peak_in_flight"] = s.hub.peak_in_flight;
        j["hub"] = h;
        return j;
    }

    nlohmann::json Telemetry::snapshot(const TelemetryInput &in, uint64_t now_ns) const
    {
        nlohmann::json j;
        j["revision"] = in.revision;
        j["uptime_s"] = in.start_unix_ns ? (now_ns - in.start_unix_ns) / 1000000000ULL : 0;
        j["zenoh"] = in.zenoh_state;
        j["host_id"] = host_id_;
        j["ptp"] = toJson(in.ptp);
        j["now_ns"] = now_ns;

        nlohmann::json devices = nlohmann::json::array();
        for (const auto &d : in.devices)
            devices.push_back({{"sn", d.serial}, {"present", d.present}, {"vendor", d.vendor}, {"model", d.model},
                               {"alias", d.user_defined_name}, {"transport", d.transport}});
        j["devices"] = devices;

        nlohmann::json cameras = nlohmann::json::array();
        for (size_t i = 0; i < in.cameras.size(); ++i)
        {
            const std::string sn = i < in.camera_sns.size() ? in.camera_sns[i] : std::string();
            std::string alias = sn;
            for (const auto &d : in.devices)
                if (d.serial == sn && !d.user_defined_name.empty())
                    alias = d.user_defined_name;
            nlohmann::json cj = toJson(in.cameras[i], sn, alias);
            nlohmann::json pj = nlohmann::json::array();
            for (const auto &[psn, p] : in.pipelines)
                if (psn == sn)
                    pj = p; // p 已是该相机的管线数组（一个 sn 一条）
            cj["pipelines"] = pj;
            cameras.push_back(std::move(cj));
        }
        j["cameras"] = cameras;
        j["events"] = events_.toJson(32);
        return j;
    }

    void Telemetry::publishJson(const nlohmann::json &j, const std::function<void(const std::string &)> &sink)
    {
        if (sink)
            sink(j.dump());
    }

    std::vector<std::string> Telemetry::checkHealth(const TelemetryInput &in, uint64_t now_ns)
    {
        std::vector<std::string> alerts;
        for (size_t i = 0; i < in.cameras.size(); ++i)
        {
            const std::string sn = i < in.camera_sns.size() ? in.camera_sns[i] : std::string();
            const auto &s = in.cameras[i];
            auto it = last_state_.find(sn);
            if (it == last_state_.end() || it->second != s.state)
            {
                events_.push("info", "camera_state", sn, toString(s.state), now_ns);
                if (s.state == CameraState::Faulted || s.state == CameraState::Degraded)
                    alerts.push_back("camera " + sn + " -> " + toString(s.state) + (s.last_error.empty() ? "" : ": " + s.last_error));
                last_state_[sn] = s.state;
            }
            if (s.state == CameraState::Streaming && s.camera.fps > 0 && s.camera.width > 0)
            {
                // fps 低于配置 50% 持续 → 告警（配置值由 desired 提供，这里粗略用 hub 发布速率）
                if (s.hub.published > 0 && s.camera.in_flight > s.hub.peak_in_flight + 4)
                    alerts.push_back("camera " + sn + " in_flight high: " + std::to_string(s.camera.in_flight));
            }
        }
        if (!in.ptp.locked)
            alerts.push_back("ptp unlocked");
        return alerts;
    }
} // namespace pv::core
