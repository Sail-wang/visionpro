#include "server/zenoh_bridge.h"

#include <algorithm>
#include <thread>

#include "libs/platform/platform.h"
#include "libs/wire/wire.h"

namespace pv::server
{
    using json = nlohmann::json;

    Status ZenohBridge::open(const Options &opt)
    {
        zenoh_io::SessionConfig cfg;
        cfg.mode = opt.mode;
        cfg.listen = opt.listen;
        cfg.connect = opt.connect;
        cfg.name = opt.name;
        const Status st = zenoh_.open(cfg);
        if (!st.ok())
            return st;

        core_state_sub_ = std::make_unique<zenoh_io::Subscriber>();
        core_state_sub_->declare(
            zenoh_, "pv/state/core",
            [this](const std::string &, const uint8_t *d, size_t n) {
                try
                {
                    json j = json::parse(d, d + n);
                    std::lock_guard<std::mutex> lk(mtx_);
                    core_state_ = std::move(j);
                    core_state_ns_ = static_cast<int64_t>(platform::unixNowNs());
                    // 同步 devices：state 里的 devices 列表是最权威的
                    if (core_state_.contains("devices") && core_state_["devices"].is_array())
                        for (const auto &dv : core_state_["devices"])
                        {
                            std::string sn = dv.contains("sn") ? dv["sn"].get<std::string>() : dv.value("serial", "");
                            if (!sn.empty())
                                devices_[sn] = dv;
                        }
                }
                catch (...)
                {
                }
            },
            [] {});
        slam_state_sub_ = std::make_unique<zenoh_io::Subscriber>();
        slam_state_sub_->declare(
            zenoh_, "pv/slam/state",
            [this](const std::string &, const uint8_t *d, size_t n) {
                try
                {
                    json j = json::parse(d, d + n);
                    std::lock_guard<std::mutex> lk(mtx_);
                    slam_state_ = std::move(j);
                    slam_state_ns_ = static_cast<int64_t>(platform::unixNowNs());
                }
                catch (...)
                {
                }
            },
            [] {});
        slam_pose_sub_ = std::make_unique<zenoh_io::Subscriber>();
        slam_pose_sub_->declare(
            zenoh_, "pv/slam/out/pose_json",
            [this](const std::string &, const uint8_t *d, size_t n) {
                try
                {
                    json j = json::parse(d, d + n);
                    std::lock_guard<std::mutex> lk(mtx_);
                    slam_pose_ = std::move(j);
                }
                catch (...)
                {
                }
            },
            [] {});
        desired_queryable_ = std::make_unique<zenoh_io::Queryable>();
        desired_queryable_->declare(
            zenoh_, "pv/server/config/desired",
            [this](const zenoh_io::QueryRequest &req, zenoh_io::QueryReply &reply) {
                json j = desired_provider_ ? desired_provider_() : json::object();
                reply.replyJson(req.key, j.dump());
            },
            [] {});
        discovery_sub_ = std::make_unique<zenoh_io::Subscriber>();
        discovery_sub_->declare(
            zenoh_, "pv/discovery",
            [this](const std::string &, const uint8_t *d, size_t n) {
                try
                {
                    json j = json::parse(d, d + n);
                    std::lock_guard<std::mutex> lk(mtx_);
                    const std::string sn = j.value("sn", "");
                    const std::string ev = j.value("event", "");
                    if (!sn.empty())
                    {
                        if (ev == "removed")
                            devices_.erase(sn);
                        else
                            devices_[sn] = j;
                    }
                    pushEvent(j);
                }
                catch (...)
                {
                }
            },
            [] {});
        return Status::Ok();
    }

    void ZenohBridge::close()
    {
        core_state_sub_.reset();
        slam_state_sub_.reset();
        slam_pose_sub_.reset();
        discovery_sub_.reset();
        desired_queryable_.reset();
        preview_subs_.clear();
        zenoh_.close();
    }

    void ZenohBridge::setDesiredProvider(std::function<json()> f)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        desired_provider_ = std::move(f);
    }

    void ZenohBridge::pushEvent(const json &ev)
    {
        json e = ev;
        if (!e.contains("time_ns"))
            e["time_ns"] = static_cast<int64_t>(platform::unixNowNs());
        events_.push_back(std::move(e));
        if (events_.size() > 200)
            events_.erase(events_.begin(), events_.begin() + (events_.size() - 200));
    }

    json ZenohBridge::query(const std::string &key, const std::string &op, const json &args, std::string *err,
                            std::chrono::milliseconds timeout)
    {
        std::vector<zenoh_io::QueryReplyItem> items;
        const json req = {{"op", op}, {"args", args}};
        const std::string text = req.dump();
        const std::vector<uint8_t> payload(text.begin(), text.end());
        // 与 core / slam 的 queryable 约定一致：payload = {"op","args"}
        if (!zenoh_io::query(zenoh_, key, "", items, timeout, err, &payload))
            return json::object();
        if (items.empty())
        {
            if (err) *err = "no reply";
            return json::object();
        }
        try
        {
            return json::parse(items[0].payload.begin(), items[0].payload.end());
        }
        catch (const std::exception &e)
        {
            if (err) *err = std::string("bad reply: ") + e.what();
            return json::object();
        }
    }

    json ZenohBridge::queryCore(const std::string &op, const json &args, std::string *err, std::chrono::milliseconds t)
    {
        return query("pv/ctrl/core", op, args, err, t);
    }
    json ZenohBridge::querySlam(const std::string &op, const json &args, std::string *err, std::chrono::milliseconds t)
    {
        return query("pv/ctrl/slam", op, args, err, t);
    }

    json ZenohBridge::slamMap(std::string *err)
    {
        std::vector<zenoh_io::QueryReplyItem> items;
        if (!zenoh_io::query(zenoh_, "pv/slam/map", "", items, std::chrono::milliseconds(2000), err))
            return json::object();
        if (items.empty())
            return json::object();
        try
        {
            return json::parse(items[0].payload.begin(), items[0].payload.end());
        }
        catch (...)
        {
            return json::object();
        }
    }

    json ZenohBridge::coreState() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return core_state_;
    }
    json ZenohBridge::slamState() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return slam_state_;
    }
    json ZenohBridge::slamPose() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return slam_pose_;
    }
    int64_t ZenohBridge::coreStateAgeNs() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return core_state_ns_ ? static_cast<int64_t>(platform::unixNowNs()) - core_state_ns_ : -1;
    }
    int64_t ZenohBridge::slamStateAgeNs() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return slam_state_ns_ ? static_cast<int64_t>(platform::unixNowNs()) - slam_state_ns_ : -1;
    }

    std::vector<json> ZenohBridge::devices() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        std::vector<json> v;
        for (const auto &[_, d] : devices_)
            v.push_back(d);
        return v;
    }
    std::vector<json> ZenohBridge::events() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return events_;
    }
    std::string ZenohBridge::peerInfo() const
    {
        return zenoh_.info() + " peers=" + std::to_string(zenoh_.peerCount());
    }

    Status ZenohBridge::setDesired(const json &desired, std::string *err)
    {
        // core 可能还在启动（控制线程未就绪）：短暂重试
        json r;
        for (int attempt = 0; attempt < 3; ++attempt)
        {
            std::string e;
            r = queryCore("set_desired", desired, &e);
            if (r.value("ok", false)) { if (err) err->clear(); return Status::Ok(); }
            if (err) *err = e.empty() ? r.value("error", std::string("set_desired failed")) : e;
            if (err->find("not ready") == std::string::npos && err->find("unreachable") == std::string::npos)
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        if (r.value("ok", false))
            return Status::Ok();
        if (err && err->empty())
            *err = r.value("error", std::string("set_desired failed"));
        return makeError(502, err ? *err : "set_desired failed");
    }

    void ZenohBridge::ensurePreviewSub(const std::string &sn)
    {
        auto it = preview_subs_.find(sn);
        if (it != preview_subs_.end())
        {
            ++it->second.refs;
            return;
        }
        PreviewSub ps;
        ps.refs = 1;
        ps.sub = std::make_unique<zenoh_io::Subscriber>();
        ps.sub->declare(
            zenoh_, "pv/cameras/" + sn + "/preview",
            [this, sn](const std::string &, const uint8_t *d, size_t n) {
                wire::H264Segment seg{};
                std::vector<std::vector<uint8_t>> nalus;
                if (!wire::decodeH264(d, n, seg, nalus, nullptr))
                    return;
                std::lock_guard<std::mutex> lk(mtx_);
                PreviewFrame &f = latest_preview_[sn];
                f.sn = sn;
                f.stamp_ns = seg.stamp_ns;
                f.seq = seg.header.seq;
                f.keyframe = (seg.header.flags & 1u) != 0;
                f.bytes.assign(d, d + n); // 原样透传整段（含 PvHeader），前端 / 探针可解
            },
            [] {});
        preview_subs_[sn] = std::move(ps);
    }

    void ZenohBridge::dropPreviewSub(const std::string &sn)
    {
        auto it = preview_subs_.find(sn);
        if (it == preview_subs_.end())
            return;
        if (--it->second.refs <= 0)
        {
            preview_subs_.erase(it);
            std::lock_guard<std::mutex> lk(mtx_);
            latest_preview_.erase(sn);
        }
    }

    void ZenohBridge::addPreviewSubscriber(const std::string &sn)
    {
        ensurePreviewSub(sn);
    }
    void ZenohBridge::removePreviewSubscriber(const std::string &sn)
    {
        dropPreviewSub(sn);
    }
    int ZenohBridge::previewSubscriberCount(const std::string &sn) const
    {
        auto it = preview_subs_.find(sn);
        return it == preview_subs_.end() ? 0 : it->second.refs;
    }

    bool ZenohBridge::takePreview(const std::string &sn, PreviewFrame &out)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        auto it = latest_preview_.find(sn);
        if (it == latest_preview_.end())
            return false;
        out = it->second;
        latest_preview_.erase(it);
        return true;
    }

    void ZenohBridge::injectCoreState(const std::string &text, int64_t now_ns)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        core_state_ = json::parse(text, nullptr, false);
        core_state_ns_ = now_ns;
    }
    void ZenohBridge::injectSlamState(const std::string &text, int64_t now_ns)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        slam_state_ = json::parse(text, nullptr, false);
        slam_state_ns_ = now_ns;
    }
    void ZenohBridge::injectDiscovery(const std::string &text)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        json j = json::parse(text, nullptr, false);
        if (j.is_object())
        {
            const std::string sn = j.value("sn", "");
            if (!sn.empty())
                devices_[sn] = j;
            pushEvent(j);
        }
    }
} // namespace pv::server
