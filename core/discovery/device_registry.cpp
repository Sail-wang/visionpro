#include "device_registry.h"

namespace pv::core
{
    std::vector<DiscoveryEvent> DeviceRegistry::update(const std::vector<DeviceInfo> &present, uint64_t now_ns)
    {
        std::vector<DiscoveryEvent> events;
        std::unique_lock<std::shared_mutex> lk(mtx_);

        // 1) 本次出现的设备：新增 / 重新出现 / 仍在（仍在的不产生事件）
        std::unordered_set<std::string> seen_this_time;
        seen_this_time.reserve(present.size() * 2);
        for (const auto &p : present)
        {
            if (p.serial.empty())
                continue;
            seen_this_time.insert(p.serial);
            auto it = by_serial_.find(p.serial);
            if (it == by_serial_.end())
            {
                DeviceInfo d = p;
                d.present = true;
                d.ever_seen = true;
                d.first_seen_ns = now_ns;
                d.last_seen_ns = now_ns;
                by_serial_[p.serial] = d;
                events.push_back({DiscoveryKind::Added, d});
            }
            else
            {
                DeviceInfo &d = it->second;
                const bool was_present = d.present;
                d.present = true;
                d.ever_seen = true;
                if (!p.model.empty()) d.model = p.model;
                if (!p.user_defined_name.empty()) d.user_defined_name = p.user_defined_name;
                if (!p.transport.empty()) d.transport = p.transport;
                if (!p.address.empty()) d.address = p.address;
                if (!p.vendor.empty()) d.vendor = p.vendor;
                d.last_seen_ns = now_ns;
                if (!was_present)
                    events.push_back({DiscoveryKind::Reconnected, d});
            }
        }

        // 2) 上次在、这次不在 → Removed（不从表里删除，保留 last_seen）
        for (auto &[sn, info] : by_serial_)
        {
            if (info.present && seen_this_time.find(sn) == seen_this_time.end())
            {
                info.present = false;
                events.push_back({DiscoveryKind::Removed, info});
            }
        }
        return events;
    }

    std::optional<DeviceInfo> DeviceRegistry::find(const std::string &sn) const
    {
        std::shared_lock<std::shared_mutex> lk(mtx_);
        auto it = by_serial_.find(sn);
        if (it == by_serial_.end())
            return std::nullopt;
        return it->second;
    }

    std::vector<DeviceInfo> DeviceRegistry::all() const
    {
        std::shared_lock<std::shared_mutex> lk(mtx_);
        std::vector<DeviceInfo> out;
        out.reserve(by_serial_.size());
        for (const auto &[sn, info] : by_serial_)
            out.push_back(info);
        return out;
    }

    std::vector<DeviceInfo> DeviceRegistry::presentOnly() const
    {
        std::vector<DeviceInfo> out;
        for (auto &d : all())
            if (d.present)
                out.push_back(std::move(d));
        return out;
    }

    size_t DeviceRegistry::size() const
    {
        std::shared_lock<std::shared_mutex> lk(mtx_);
        return by_serial_.size();
    }

    size_t DeviceRegistry::presentCount() const
    {
        std::shared_lock<std::shared_mutex> lk(mtx_);
        size_t n = 0;
        for (const auto &[sn, info] : by_serial_)
            if (info.present)
                ++n;
        return n;
    }

    void DeviceRegistry::markRemoved(const std::string &sn, uint64_t now_ns)
    {
        std::unique_lock<std::shared_mutex> lk(mtx_);
        auto it = by_serial_.find(sn);
        if (it != by_serial_.end())
        {
            it->second.present = false;
            it->second.last_seen_ns = now_ns;
        }
    }
} // namespace pv::core
