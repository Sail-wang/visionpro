#pragma once
#ifndef PV_CORE_CONFIG_H
#define PV_CORE_CONFIG_H

// ============================================================
// core 侧配置：读取 server 写的 YAML（只读；core 永不写配置）。
// 字段与 40-server.md §3.2 一致。
// ============================================================

#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "core/camera/camera_manager.h"
#include "core/common/status.h"

namespace pv::core
{
    struct PipelineDesired
    {
        std::string type;  // "preview" | "apriltag" | "calibration"
        std::string name;  // 同相机内唯一
        nlohmann::json config = nlohmann::json::object();
    };

    struct CameraConfig
    {
        CameraDesired camera; // serial/alias/vendor/enabled/settings/hub_slots/buffers
        std::vector<PipelineDesired> pipelines;
        nlohmann::json intrinsics = nlohmann::json::object(); // 可选：标定结果回填
        nlohmann::json extrinsics = nlohmann::json::object(); // 设计算值，SLAM 用
    };

    struct DesiredState
    {
        uint64_t revision = 0;
        std::string version = "1";
        std::vector<CameraConfig> cameras;
        nlohmann::json zenoh = nlohmann::json::object();
        nlohmann::json slam = nlohmann::json::object();
    };

    // YAML 文件 → DesiredState。校验失败返回 Status 并保持 out 不变。
    Status loadDesiredFromYaml(const std::string &path, DesiredState &out, std::string *err_detail = nullptr);
    // JSON（pv/server/config/desired 的 query 应答）→ DesiredState
    Status parseDesiredJson(const nlohmann::json &j, DesiredState &out);
    // DesiredState → JSON（状态快照里给前端）
    nlohmann::json desiredToJson(const DesiredState &d);

    // 校验：serial/alias 唯一、每相机管线 ≤3 且 name 唯一、preview 最多一个、未知 type 报错
    Status validateDesired(const DesiredState &d, std::string *err_detail = nullptr);

    // 命令行选项
    struct CoreOptions
    {
        std::string config_path;        // --config：server 的 YAML（只读）
        std::string cache_dir = "config/cache"; // last_desired 缓存目录
        std::string zenoh_config;       // --zenoh-config：zenoh 配置文件
        std::string listen;             // --listen tcp/0.0.0.0:7447（peer/router 模式）
        std::string connect;            // --connect tcp/<server>:7447（client 模式）
        std::string mode = "peer";      // peer | client | router
        bool standalone = false;        // --standalone：不连后端，只取流
        bool no_scouting = false;
        unsigned hub_slots = 4;
        unsigned buffers = 8;
        double seconds = 0;             // --seconds：运行指定秒数后退出（冒烟）
        std::vector<std::string> sns;   // --sn：只开指定相机（standalone 冒烟）
        bool with_preview = false;      // --preview：standalone 冒烟时挂 preview 管线
        bool with_tags = false;         // --tags：冒烟时挂 apriltag 管线
        bool with_calib = false;        // --calib：冒烟时挂 calibration 管线
    };

    CoreOptions parseCoreOptions(int argc, char **argv);
} // namespace pv::core

#endif // PV_CORE_CONFIG_H
