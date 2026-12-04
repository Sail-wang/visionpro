#pragma once
#ifndef PV_SLAM_APP_H
#define PV_SLAM_APP_H

// ============================================================
// photonvision-slam：订阅 tags / imu / odom → 队列 → 估计器 → 位姿发布。
//
// 线程：zenoh 回调（解码 + 入队）/ 求解线程（pop → propagate/update → 发布）/ 控制 queryable（直接在回调处理）
// 启动：解析命令行 → 读配置（JSON 或 YAML）→ 加载 tag map → 打开 Zenoh → 声明订阅 / 发布者 / queryable → 主循环
// ============================================================

#include <atomic>
#include <memory>
#include <thread>

#include <nlohmann/json.hpp>

#include "libs/zenoh_io/zenoh_io.h"
#include "slam/bounded_queue.h"
#include "slam/ekf_localizer.h"
#include "slam/measurement.h"
#include "slam/tag_map.h"

namespace pv::slam
{
    struct SlamConfig
    {
        std::string estimator = "ekf";       // ekf | factor_graph（v1 只实现 ekf）
        std::string tag_map_path;            // YAML；空 = 不加载（unknown tag 全部丢弃）
        std::string map_file;                // 地图持久化路径
        std::string zenoh_config;            // 空 = 默认
        std::string host_id;
        int pose_rate_hz = 50;               // 位姿发布频率（按时间戳节流）
        EkfConfig ekf;
        // sn → 外参 T_base_cam（base←camera_optical），缺省单位阵
        std::map<std::string, Eigen::Isometry3d> extrinsics;
        std::map<std::string, std::string> extrinsics_mode; // fixed | refine（v1 都按固定处理）
        uint64_t revision = 0;

        static Status fromJson(const nlohmann::json &j, SlamConfig &out);
        nlohmann::json toJson() const;
    };

    class SlamApp
    {
    public:
        struct Options
        {
            std::string config_path;
            std::string zenoh_config;
            std::string mode = "peer";      // peer | client | router
            std::string listen;             // 本机监听端点（单机冒烟：tcp/127.0.0.1:17448）
            std::string connect;            // 要连的端点
            int seconds = 0; // >0：运行指定秒数后退出（冒烟）
            bool standalone = false;
            std::string replay_dir; // v1 预留
        };

        explicit SlamApp(Options opt);
        ~SlamApp();

        Status init();
        int run();
        void requestStop() { stop_.store(true); }

        // 测试 / 回放直接喂测量（绕过 Zenoh）
        void inject(Measurement &&m);
        const EkfState &state() const { return ekf_.state(); }

    private:
        void solverLoop();
        void publishPose(int64_t stamp_ns);
        void publishState();
        nlohmann::json handleCommand(const std::string &op, const nlohmann::json &args, bool &ok);
        Status loadConfig();
        Status saveMap() const;
        Status loadMap();
        const Eigen::Isometry3d &extrinsicFor(const std::string &sn) const;

        Options opt_;
        SlamConfig cfg_;
        TagMap map_;
        zenoh_io::Session zenoh_;
        std::unique_ptr<zenoh_io::Subscriber> tags_sub_;
        std::unique_ptr<zenoh_io::Subscriber> imu_sub_;
        std::unique_ptr<zenoh_io::Subscriber> odom_sub_;
        std::unique_ptr<zenoh_io::Publisher> pose_pub_;
        std::unique_ptr<zenoh_io::Publisher> pose_json_pub_;
        std::unique_ptr<zenoh_io::Publisher> state_pub_;
        std::unique_ptr<zenoh_io::Queryable> ctrl_;
        std::unique_ptr<zenoh_io::Queryable> map_query_;

        BoundedQueue<Measurement> queue_{4096, DropPolicy::DropOldest};
        EkfLocalizer ekf_;
        std::thread solver_;
        std::atomic<bool> stop_{false};
        std::atomic<bool> running_{false};
        int64_t last_pose_ns_ = 0;
        int64_t last_state_ns_ = 0;
        int64_t start_ns_ = 0;
        uint64_t pose_seq_ = 0;
        // 遥测
        std::atomic<uint64_t> n_tags_{0}, n_imu_{0}, n_odom_{0}, n_parse_fail_{0}, n_gated_{0}, n_unknown_{0};
        std::string last_error_;
    };
} // namespace pv::slam

#endif // PV_SLAM_APP_H
