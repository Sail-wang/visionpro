#pragma once
#ifndef PV_SERVER_ZENOH_BRIDGE_H
#define PV_SERVER_ZENOH_BRIDGE_H

// ============================================================
// ZenohBridge（40-server.md §2 zenoh_client）：server 与 core / slam 的唯一通道。
//   * router 模式（server 自己当路由器，core/slam/其他机器都连它）
//   * 订阅 pv/state/core、pv/slam/state、pv/discovery、pv/slam/out/pose_json → StateCache
//   * query pv/ctrl/core、pv/ctrl/slam、pv/slam/map
//   * PreviewBridge：某 sn 有 ≥1 个 WS 订阅者时才订阅 pv/cameras/{sn}/preview，
//     最新一段缓存在 latest_preview_（WS 线程取走，丢段不排队）
// ============================================================

#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "core/common/status.h"
#include "libs/zenoh_io/zenoh_io.h"

namespace pv::server
{
    struct PreviewFrame
    {
        std::string sn;
        std::vector<uint8_t> bytes; // PvHeader(kind=H264) + NAL
        int64_t stamp_ns = 0;
        bool keyframe = false;
        uint64_t seq = 0;
    };

    class ZenohBridge
    {
    public:
        struct Options
        {
            std::string mode = "router";
            std::string listen = "tcp/0.0.0.0:7447";
            std::vector<std::string> connect;
            std::string name = "photonvision-server";
        };

        Status open(const Options &opt);
        void close();
        bool isOpen() const { return zenoh_.isOpen(); }
        zenoh_io::Session &session() { return zenoh_; }

        // ---- 控制面（阻塞，超时） ----
        // 返回 JSON 回复；失败 err 置消息
        nlohmann::json queryCore(const std::string &op, const nlohmann::json &args, std::string *err,
                                 std::chrono::milliseconds timeout = std::chrono::milliseconds(2000));
        nlohmann::json querySlam(const std::string &op, const nlohmann::json &args, std::string *err,
                                 std::chrono::milliseconds timeout = std::chrono::milliseconds(2000));
        nlohmann::json slamMap(std::string *err);

        // ---- 状态缓存（JSON 原样透传给前端） ----
        nlohmann::json coreState() const;
        nlohmann::json slamState() const;
        nlohmann::json slamPose() const;
        int64_t coreStateAgeNs() const;
        int64_t slamStateAgeNs() const;
        std::vector<nlohmann::json> devices() const; // 来自 pv/discovery 事件累积 + state.core.devices
        std::vector<nlohmann::json> events() const;  // 事件环（最近 200）
        std::string peerInfo() const;

        // ---- 下发期望状态 ----
        Status setDesired(const nlohmann::json &desired, std::string *err);

        // ---- 预览桥 ----
        void addPreviewSubscriber(const std::string &sn);
        void removePreviewSubscriber(const std::string &sn);
        int previewSubscriberCount(const std::string &sn) const;
        // 读取某 sn 的最新段；seq 比 seen_new 则返回 true 并更新 seen（多会话各自独立消费）
        bool peekPreview(const std::string &sn, PreviewFrame &out, uint64_t &seen_seq);

        // 期望状态查询端：core / slam 启动时 query pv/server/config/desired 反拉
        void setDesiredProvider(std::function<nlohmann::json()> f);

        // 测试注入
        void injectCoreState(const std::string &json_text, int64_t now_ns);
        void injectSlamState(const std::string &json_text, int64_t now_ns);
        void injectDiscovery(const std::string &json_text);

    private:
        void ensurePreviewSub(const std::string &sn);
        void dropPreviewSub(const std::string &sn);
        void pushEvent(const nlohmann::json &ev);
        nlohmann::json query(const std::string &key, const std::string &op, const nlohmann::json &args, std::string *err,
                             std::chrono::milliseconds timeout);

        zenoh_io::Session zenoh_;
        std::unique_ptr<zenoh_io::Subscriber> core_state_sub_;
        std::unique_ptr<zenoh_io::Subscriber> slam_state_sub_;
        std::unique_ptr<zenoh_io::Subscriber> slam_pose_sub_;
        std::unique_ptr<zenoh_io::Subscriber> discovery_sub_;
        std::unique_ptr<zenoh_io::Queryable> desired_queryable_;
        std::function<nlohmann::json()> desired_provider_; // 由 main 注入：返回当前配置 JSON
        struct PreviewSub
        {
            std::unique_ptr<zenoh_io::Subscriber> sub;
            int refs = 0;
        };
        std::map<std::string, PreviewSub> preview_subs_;

        mutable std::mutex mtx_;
        nlohmann::json core_state_ = nlohmann::json::object(), slam_state_ = nlohmann::json::object(),
                       slam_pose_ = nlohmann::json::object();
        int64_t core_state_ns_ = 0, slam_state_ns_ = 0;
        std::map<std::string, nlohmann::json> devices_; // sn → {sn, vendor, model, transport, configured?}
        std::vector<nlohmann::json> events_;
        std::map<std::string, PreviewFrame> latest_preview_;
        std::map<std::string, std::pair<std::vector<uint8_t>, std::vector<uint8_t>>> preview_params_; // sn → {SPS, PPS}
    };
} // namespace pv::server

#endif // PV_SERVER_ZENOH_BRIDGE_H
