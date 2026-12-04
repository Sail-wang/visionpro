#include "slam/tag_map.h"

#include <cmath>
#include <fstream>
#include <sstream>

#include <yaml-cpp/yaml.h>

namespace pv::slam
{
    namespace
    {
        // roll-pitch-yaw（ZYX：先 yaw 再 pitch 再 roll）→ 旋转矩阵
        Eigen::Matrix3d rpyToMatrix(double roll, double pitch, double yaw)
        {
            const double cr = std::cos(roll), sr = std::sin(roll);
            const double cp = std::cos(pitch), sp = std::sin(pitch);
            const double cy = std::cos(yaw), sy = std::sin(yaw);
            Eigen::Matrix3d R;
            R << cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
                 sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
                 -sp,     cp * sr,                cp * cr;
            return R;
        }
    } // namespace

    Status TagMap::loadString(const std::string &yaml_text)
    {
        try
        {
            const YAML::Node root = YAML::Load(yaml_text);
            if (!root.IsMap() || !root["tags"])
                return makeError(1, "tag map: missing 'tags'");
            coordinate_system_ = root["coordinate_system"].as<std::string>("field");
            std::map<int, TagPose> tags;
            for (const auto &n : root["tags"])
            {
                TagPose t;
                t.id = n["id"].as<int>();
                t.family = n["family"].as<std::string>("tag36h11");
                t.size_m = n["size_m"].as<double>(0.1651);
                Eigen::Vector3d p(n["x"].as<double>(0), n["y"].as<double>(0), n["z"].as<double>(0));
                const Eigen::Matrix3d R = rpyToMatrix(n["roll"].as<double>(0), n["pitch"].as<double>(0), n["yaw"].as<double>(0));
                t.pose = Eigen::Isometry3d::Identity();
                t.pose.linear() = R;
                t.pose.translation() = p;
                tags[t.id] = t;
            }
            tags_ = std::move(tags);
            return Status::Ok();
        }
        catch (const std::exception &e)
        {
            return makeError(1, std::string("tag map: ") + e.what());
        }
    }

    Status TagMap::loadYaml(const std::string &path)
    {
        std::ifstream f(path);
        if (!f)
            return makeError(1, "tag map: cannot open " + path);
        std::stringstream ss;
        ss << f.rdbuf();
        return loadString(ss.str());
    }

    const TagPose *TagMap::find(int id, const std::string &family) const
    {
        auto it = tags_.find(id);
        if (it == tags_.end())
            return nullptr;
        if (!family.empty() && it->second.family != family)
            return nullptr;
        return &it->second;
    }

    std::vector<TagPose> TagMap::all() const
    {
        std::vector<TagPose> v;
        v.reserve(tags_.size());
        for (const auto &[_, t] : tags_)
            v.push_back(t);
        return v;
    }

    nlohmann::json TagMap::toJson() const
    {
        nlohmann::json j;
        j["coordinate_system"] = coordinate_system_;
        j["tags"] = nlohmann::json::array();
        for (const auto &[id, t] : tags_)
        {
            nlohmann::json e;
            e["id"] = id;
            e["family"] = t.family;
            e["size_m"] = t.size_m;
            e["x"] = t.pose.translation().x();
            e["y"] = t.pose.translation().y();
            e["z"] = t.pose.translation().z();
            const auto &q = Eigen::Quaterniond(t.pose.rotation());
            e["qx"] = q.x();
            e["qy"] = q.y();
            e["qz"] = q.z();
            e["qw"] = q.w();
            j["tags"].push_back(e);
        }
        return j;
    }
} // namespace pv::slam
