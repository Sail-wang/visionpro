#include "slam/slam_app.h"

#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>

#include <csignal>
#include <filesystem>

#include "libs/platform/platform.h"
#include "libs/wire/wire.h"

namespace
{
    std::atomic<bool> g_shutdown{false};
}

namespace pv::slam
{
    using json = nlohmann::json;

    namespace
    {
        double dval(const json &j, const char *k, double dflt)
        {
            return j.contains(k) && j[k].is_number() ? j[k].get<double>() : dflt;
        }
        Eigen::Isometry3d isoFromJson(const json &j)
        {
            Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
            if (j.contains("xyz"))
                T.translation() = Eigen::Vector3d(j["xyz"][0].get<double>(), j["xyz"][1].get<double>(), j["xyz"][2].get<double>());
            else if (j.contains("x"))
                T.translation() = Eigen::Vector3d(dval(j, "x", 0), dval(j, "y", 0), dval(j, "z", 0));
            if (j.contains("quat"))
                T.linear() = Eigen::Quaterniond(j["quat"][3].get<double>(), j["quat"][0].get<double>(), j["quat"][1].get<double>(), j["quat"][2].get<double>()).normalized().toRotationMatrix();
            else if (j.contains("qw"))
                T.linear() = Eigen::Quaterniond(dval(j, "qw", 1), dval(j, "qx", 0), dval(j, "qy", 0), dval(j, "qz", 0)).normalized().toRotationMatrix();
            return T;
        }
        json isoToJson(const Eigen::Isometry3d &T)
        {
            const Eigen::Quaterniond q(T.linear());
            return json{{"x", T.translation().x()}, {"y", T.translation().y()}, {"z", T.translation().z()},
                        {"qx", q.x()}, {"qy", q.y()}, {"qz", q.z()}, {"qw", q.w()}};
        }
    } // namespace

    // ---------------- SlamConfig ----------------
    Status SlamConfig::fromJson(const json &j, SlamConfig &out)
    {
        try
        {
            out.estimator = j.value("estimator", out.estimator);
            out.tag_map_path = j.value("tag_map", out.tag_map_path);
            out.map_file = j.value("map_file", out.map_file);
            out.zenoh_config = j.value("zenoh_config", out.zenoh_config);
            out.pose_rate_hz = j.value("pose_rate_hz", out.pose_rate_hz);
            out.revision = j.value("revision", out.revision);
            if (j.contains("ekf"))
            {
                const json &e = j["ekf"];
                out.ekf.sigma_tag_pos = e.value("sigma_tag_pos", out.ekf.sigma_tag_pos);
                out.ekf.sigma_tag_rot = e.value("sigma_tag_rot", out.ekf.sigma_tag_rot);
                out.ekf.mahalanobis_gate = e.value("mahalanobis_gate", out.ekf.mahalanobis_gate);
            }
            if (j.contains("extrinsics"))
            {
                for (auto it = j["extrinsics"].begin(); it != j["extrinsics"].end(); ++it)
                {
                    out.extrinsics[it.key()] = isoFromJson(it.value());
                    out.extrinsics_mode[it.key()] = it.value().value("mode", "fixed");
                }
            }
            if (out.estimator != "ekf" && out.estimator != "factor_graph")
                return makeError(1, "unknown estimator " + out.estimator);
            return Status::Ok();
        }
        catch (const std::exception &e)
        {
            return makeError(1, std::string("config: ") + e.what());
        }
    }

    json SlamConfig::toJson() const
    {
        json j;
        j["estimator"] = estimator;
        j["tag_map"] = tag_map_path;
        j["pose_rate_hz"] = pose_rate_hz;
        j["revision"] = revision;
        json ex = json::object();
        for (const auto &[sn, T] : extrinsics)
            ex[sn] = isoToJson(T);
        j["extrinsics"] = ex;
        return j;
    }

    // ---------------- SlamApp ----------------
    SlamApp::SlamApp(Options opt) : opt_(std::move(opt)) {}
    SlamApp::~SlamApp()
    {
        stop_.store(true);
        if (solver_.joinable())
            solver_.join();
    }

    Status SlamApp::loadConfig()
    {
        if (opt_.config_path.empty())
            return Status::Ok();
        std::ifstream f(opt_.config_path);
        if (!f)
            return makeError(1, "cannot open config " + opt_.config_path);
        std::stringstream ss;
        ss << f.rdbuf();
        const std::string text = ss.str();
        json j;
        // 允许 JSON 或 YAML（配置里有注释时是 YAML）：先按 JSON，失败再按 YAML 转成 JSON
        bool parsed = false;
        try
        {
            j = json::parse(text);
            parsed = true;
        }
        catch (...)
        {
        }
        if (!parsed)
        {
            // 最小 YAML→JSON：只支持本配置用到的扁平 key / 两层嵌套；复杂配置请直接用 JSON
            std::string line;
            std::stringstream in(text);
            std::string cur;
            while (std::getline(in, line))
            {
                const auto h = line.find('#');
                if (h != std::string::npos) line = line.substr(0, h);
                if (line.empty() || line[0] == ' ') continue;
                const auto c = line.find(':');
                if (c == std::string::npos) continue;
                const std::string k = line.substr(0, c);
                std::string v = line.substr(c + 1);
                while (!v.empty() && (v.back() == ' ' || v.back() == '\r')) v.pop_back();
                while (!v.empty() && v[0] == ' ') v.erase(v.begin());
                if (v.empty()) { cur = k; j[k] = json::object(); continue; }
                try { j[k] = std::stod(v); } catch (...) { j[k] = v; }
            }
        }
        const Status st = SlamConfig::fromJson(j, cfg_);
        if (!st.ok())
            return st;
        if (!cfg_.tag_map_path.empty())
        {
            const Status sm = map_.loadYaml(cfg_.tag_map_path);
            if (!sm.ok())
                return sm;
        }
        if (!cfg_.map_file.empty())
        {
            const Status sm = map_.loadYaml(cfg_.map_file);
            if (!sm.ok() && cfg_.tag_map_path.empty())
                std::cerr << "[slam] map load: " << sm.message << " (start with empty map)" << std::endl;
        }
        return Status::Ok();
    }

    const Eigen::Isometry3d &SlamApp::extrinsicFor(const std::string &sn) const
    {
        static const Eigen::Isometry3d kIdentity = Eigen::Isometry3d::Identity();
        auto it = cfg_.extrinsics.find(sn);
        return it == cfg_.extrinsics.end() ? kIdentity : it->second;
    }

    Status SlamApp::init()
    {
        const Status sc = loadConfig();
        if (!sc.ok())
            return sc;
        if (opt_.standalone)
            return Status::Ok();
        zenoh_io::SessionConfig zc;
        zc.name = "photonvision-slam";
        zc.mode = opt_.mode;
        zc.listen = opt_.listen;
        if (!opt_.connect.empty())
            zc.connect = {opt_.connect};
        const Status sz = zenoh_.open(zc);
        if (!sz.ok())
            return sz;

        pose_pub_ = std::make_unique<zenoh_io::Publisher>();
        pose_json_pub_ = std::make_unique<zenoh_io::Publisher>();
        state_pub_ = std::make_unique<zenoh_io::Publisher>();
        pose_pub_->declare(zenoh_, "pv/slam/out/pose", zenoh_io::Qos::DataBlock);
        pose_json_pub_->declare(zenoh_, "pv/slam/out/pose_json", zenoh_io::Qos::DataDrop);
        state_pub_->declare(zenoh_, "pv/slam/state", zenoh_io::Qos::DataDrop);

        // tags：pv/cameras/{sn}/tags，key 里取 sn
        tags_sub_ = std::make_unique<zenoh_io::Subscriber>();
        tags_sub_->declare(
            zenoh_, "pv/cameras/*/tags",
            [this](const std::string &key, const uint8_t *data, size_t size) {
                wire::TagObservationArray hdr{};
                std::vector<wire::TagObservation> tags;
                if (!wire::decodeTags(data, size, hdr, tags, nullptr))
                {
                    ++n_parse_fail_;
                    return;
                }
                // key: pv/cameras/<sn>/tags
                std::string sn;
                const auto a = key.find('/');
                const auto b = key.find('/', a + 1);
                const auto c = key.find('/', b + 1);
                if (b != std::string::npos && c != std::string::npos)
                    sn = key.substr(b + 1, c - b - 1);
                if (sn.empty())
                    sn = hdr.serial;
                ++n_tags_;
                queue_.push(makeTagArray(sn, hdr, std::move(tags), static_cast<int64_t>(platform::unixNowNs())));
            },
            [] {});
        imu_sub_ = std::make_unique<zenoh_io::Subscriber>();
        imu_sub_->declare(
            zenoh_, "pv/slam/in/imu",
            [this](const std::string &, const uint8_t *data, size_t size) {
                wire::Imu imu{};
                if (!wire::decodeFixed(data, size, imu, nullptr))
                {
                    ++n_parse_fail_;
                    return;
                }
                ++n_imu_;
                ImuSample s;
                s.stamp_ns = imu.stamp_ns;
                for (int i = 0; i < 3; ++i)
                {
                    s.ang_vel[i] = imu.ang_vel[i];
                    s.lin_acc[i] = imu.lin_acc[i];
                }
                queue_.push(Measurement{MeasurementKind::Imu, static_cast<int64_t>(platform::unixNowNs()), std::move(s)});
            },
            [] {});
        odom_sub_ = std::make_unique<zenoh_io::Subscriber>();
        odom_sub_->declare(
            zenoh_, "pv/slam/in/odom",
            [this](const std::string &, const uint8_t *data, size_t size) {
                wire::Odometry o{};
                if (!wire::decodeFixed(data, size, o, nullptr))
                {
                    ++n_parse_fail_;
                    return;
                }
                ++n_odom_;
                OdomSample s;
                s.stamp_ns = o.stamp_ns;
                std::copy(o.pose, o.pose + 7, s.pose);
                std::copy(o.twist, o.twist + 6, s.twist);
                queue_.push(Measurement{MeasurementKind::Odom, static_cast<int64_t>(platform::unixNowNs()), std::move(s)});
            },
            [] {});

        ctrl_ = std::make_unique<zenoh_io::Queryable>();
        ctrl_->declare(
            zenoh_, "pv/ctrl/slam",
            [this](const zenoh_io::QueryRequest &req, zenoh_io::QueryReply &reply) {
                std::string op = req.parameters.empty() ? req.key : req.parameters;
                json args = json::object();
                try
                {
                    if (!req.payload.empty())
                    {
                        json j = json::parse(req.payload.begin(), req.payload.end());
                        op = j.value("op", op);
                        if (j.contains("args")) args = j["args"];
                        else if (j.is_object()) args = j;
                    }
                    else if (req.parameters.rfind("op=", 0) == 0)
                        op = req.parameters.substr(3);
                }
                catch (...)
                {
                }
                bool ok = false;
                const json out = handleCommand(op, args, ok);
                reply.replyJson(req.key, out.dump());
            },
            [] {});
        map_query_ = std::make_unique<zenoh_io::Queryable>();
        map_query_->declare(
            zenoh_, "pv/slam/map",
            [this](const zenoh_io::QueryRequest &req, zenoh_io::QueryReply &reply) { reply.replyJson(req.key, map_.toJson().dump()); },
            [] {});
        return Status::Ok();
    }

    json SlamApp::handleCommand(const std::string &op, const json &args, bool &ok)
    {
        json out = {{"ok", true}, {"revision", cfg_.revision}};
        ok = true;
        if (op == "get_state" || op == "status")
        {
            const auto &s = ekf_.state();
            out["pose"] = isoToJson(s.T_wb);
            out["initialized"] = s.initialized;
            out["tags"] = n_tags_.load();
            out["imu"] = n_imu_.load();
            out["odom"] = n_odom_.load();
            out["gated"] = n_gated_.load();
            out["unknown_tag"] = n_unknown_.load();
            out["queue_depth"] = queue_.depth();
            out["queue_dropped"] = queue_.dropped();
            return out;
        }
        if (op == "reset")
        {
            Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
            if (args.contains("pose"))
                p = isoFromJson(args["pose"]);
            ekf_.reset(p);
            return out;
        }
        if (op == "set_config")
        {
            SlamConfig nc = cfg_;
            json j = args.contains("config") ? args["config"] : args;
            const Status st = SlamConfig::fromJson(j, nc);
            if (!st.ok())
            {
                ok = false;
                out["ok"] = false;
                out["error"] = st.message;
                return out;
            }
            if (!nc.tag_map_path.empty() && nc.tag_map_path != cfg_.tag_map_path)
            {
                const Status sm = map_.loadYaml(nc.tag_map_path);
                if (!sm.ok())
                {
                    ok = false;
                    out["ok"] = false;
                    out["error"] = sm.message;
                    return out;
                }
            }
            cfg_ = std::move(nc);
            return out;
        }
        if (op == "get_map")
        {
            out["map"] = map_.toJson();
            return out;
        }
        if (op == "save_map")
        {
            const Status st = saveMap();
            if (!st.ok())
            {
                ok = false;
                out["ok"] = false;
                out["error"] = st.message;
            }
            return out;
        }
        if (op == "load_map")
        {
            const Status st = loadMap();
            if (!st.ok())
            {
                ok = false;
                out["ok"] = false;
                out["error"] = st.message;
            }
            return out;
        }
        if (op == "relocalize")
        {
            ekf_.reset();
            return out;
        }
        ok = false;
        out["ok"] = false;
        out["error"] = "unknown op " + op;
        return out;
    }

    Status SlamApp::saveMap() const
    {
        if (cfg_.map_file.empty())
            return makeError(1, "map_file not configured");
        // 原子写：temp + rename
        const std::string tmp = cfg_.map_file + ".tmp";
        std::ofstream f(tmp);
        if (!f)
            return makeError(1, "cannot write " + tmp);
        f << map_.toJson().dump(2) << std::endl;
        f.close();
        std::error_code ec;
        std::filesystem::rename(tmp, cfg_.map_file, ec);
        return ec ? makeError(1, "rename failed: " + ec.message()) : Status::Ok();
    }

    Status SlamApp::loadMap()
    {
        if (cfg_.map_file.empty())
            return makeError(1, "map_file not configured");
        TagMap m;
        std::ifstream f(cfg_.map_file);
        if (!f)
            return makeError(1, "cannot open " + cfg_.map_file);
        std::stringstream ss;
        ss << f.rdbuf();
        // 地图持久化为 JSON；TagMap 只认 YAML，用 JSON 的 YAML 兼容性（JSON 是 YAML 子集）
        return m.loadString(ss.str());
    }

    void SlamApp::inject(Measurement &&m)
    {
        queue_.push(std::move(m));
    }

    void SlamApp::solverLoop()
    {
        platform::setThreadName("pv-slam:solver");
        running_.store(true);
        Measurement m;
        while (!stop_.load())
        {
            if (!queue_.pop(m, std::chrono::milliseconds(50)))
                continue;
            switch (m.kind)
            {
            case MeasurementKind::Imu:
                ekf_.propagateImu(std::get<ImuSample>(m.data));
                break;
            case MeasurementKind::Odom:
                ekf_.updateOdom(std::get<OdomSample>(m.data));
                break;
            case MeasurementKind::TagArray:
            {
                const auto &t = std::get<TagArrayObs>(m.data);
                const TagUpdateResult r = ekf_.updateTags(t, map_, extrinsicFor(t.serial));
                n_gated_ += static_cast<uint64_t>(r.gated);
                n_unknown_ += static_cast<uint64_t>(r.unknown_tag);
                break;
            }
            }
            // 位姿按节流发布：tag 数组到达时发布一次（频率由相机决定，再限到 pose_rate_hz）
            if (m.kind == MeasurementKind::TagArray)
                publishPose(std::get<TagArrayObs>(m.data).stamp_ns);
            else if (m.kind == MeasurementKind::Imu)
                publishPose(std::get<ImuSample>(m.data).stamp_ns);
            const int64_t now = static_cast<int64_t>(platform::unixNowNs());
            if (now - last_state_ns_ > 500000000)
            {
                last_state_ns_ = now;
                publishState();
            }
        }
        running_.store(false);
    }

    void SlamApp::publishPose(int64_t stamp_ns)
    {
        if (!pose_pub_ || !pose_pub_->valid())
            return;
        const int64_t now = static_cast<int64_t>(platform::unixNowNs());
        if (cfg_.pose_rate_hz > 0 && last_pose_ns_ > 0 && now - last_pose_ns_ < 1000000000 / cfg_.pose_rate_hz)
            return;
        last_pose_ns_ = now;
        wire::PoseWithCovarianceStamped p{};
        p.stamp_ns = stamp_ns;
        std::snprintf(p.frame_id, sizeof(p.frame_id), "map");
        const auto &s = ekf_.state();
        const Eigen::Vector3d t = s.T_wb.translation();
        const Eigen::Quaterniond q(s.T_wb.linear());
        p.pose[0] = t.x(); p.pose[1] = t.y(); p.pose[2] = t.z();
        p.pose[3] = q.x(); p.pose[4] = q.y(); p.pose[5] = q.z(); p.pose[6] = q.w();
        const auto C = ekf_.poseCovariance();
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 6; ++c)
                p.covariance[r * 6 + c] = C(r, c);
        p.header.seq = pose_seq_++;
        const std::vector<uint8_t> bytes = wire::encodeFixed(p);
        pose_pub_->put(bytes);
        if (pose_json_pub_ && pose_json_pub_->valid())
        {
            json j;
            j["stamp_ns"] = stamp_ns;
            j["frame_id"] = "map";
            j["pose"] = isoToJson(s.T_wb);
            j["pos_std"] = {std::sqrt(C(0, 0)), std::sqrt(C(1, 1)), std::sqrt(C(2, 2))};
            j["rot_std"] = {std::sqrt(C(3, 3)), std::sqrt(C(4, 4)), std::sqrt(C(5, 5))};
            pose_json_pub_->putString(j.dump());
        }
    }

    void SlamApp::publishState()
    {
        if (!state_pub_ || !state_pub_->valid())
            return;
        json j;
        j["running"] = true;
        j["estimator"] = cfg_.estimator;
        j["mode"] = ekf_.state().initialized ? "tag_only" : "uninitialized";
        j["tags"] = n_tags_.load();
        j["imu"] = n_imu_.load();
        j["odom"] = n_odom_.load();
        j["gated"] = n_gated_.load();
        j["unknown_tag"] = n_unknown_.load();
        j["parse_fail"] = n_parse_fail_.load();
        j["queue_depth"] = queue_.depth();
        j["queue_dropped"] = queue_.dropped();
        j["map_tags"] = map_.size();
        j["revision"] = cfg_.revision;
        state_pub_->putString(j.dump());
    }

    int SlamApp::run()
    {
        start_ns_ = static_cast<int64_t>(platform::unixNowNs());
        solver_ = std::thread([this] { solverLoop(); });
        while (!stop_.load() && !g_shutdown.load())
        {
            if (opt_.seconds > 0 && static_cast<int64_t>(platform::unixNowNs()) - start_ns_ > static_cast<int64_t>(opt_.seconds) * 1000000000LL)
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        stop_.store(true);
        if (solver_.joinable())
            solver_.join();
        return 0;
    }
} // namespace pv::slam
