#pragma once
#ifndef PV_SLAM_TAG_MAP_H
#define PV_SLAM_TAG_MAP_H

// ============================================================
// TagMap（30-slam.md §7）：已知场地图中每个 tag 的位姿（map 系）。YAML 加载，支持热重载。
//   yaml:
//     version: 1
//     coordinate_system: field
//     tags:
//       - { id: 3, family: tag36h11, size_m: 0.1651, x: 3.51, y: 1.63, z: 0.46, roll: 0, pitch: 0, yaw: 3.14159 }
// ============================================================

#include <map>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include "core/common/status.h"

namespace pv::slam
{
    struct TagPose
    {
        int id = -1;
        std::string family;
        double size_m = 0.1651;
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity(); // tag 在 map 系
    };

    class TagMap
    {
    public:
        Status loadYaml(const std::string &path);
        Status loadString(const std::string &yaml_text);
        const TagPose *find(int id, const std::string &family = {}) const;
        std::vector<TagPose> all() const;
        size_t size() const { return tags_.size(); }
        const std::string &coordinateSystem() const { return coordinate_system_; }
        nlohmann::json toJson() const;

    private:
        std::map<int, TagPose> tags_;
        std::string coordinate_system_ = "field";
    };
} // namespace pv::slam

#endif // PV_SLAM_TAG_MAP_H
