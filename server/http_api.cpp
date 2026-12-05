#include "server/http_api.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

#include "libs/platform/platform.h"
#include "libs/platform/yaml_json.h"

namespace fs = std::filesystem;

namespace pv::server
{
    using json = nlohmann::json;

    namespace
    {
        json errJson(const std::string &msg) { return {{"ok", false}, {"error", msg}}; }
        std::string readFileIfExists(const fs::path &p, bool &ok)
        {
            ok = false;
            std::ifstream f(p, std::ios::binary);
            if (!f) return {};
            std::stringstream ss;
            ss << f.rdbuf();
            ok = true;
            return ss.str();
        }
        const char *mimeFor(const std::string &ext)
        {
            if (ext == ".html") return "text/html; charset=utf-8";
            if (ext == ".js") return "application/javascript; charset=utf-8";
            if (ext == ".css") return "text/css; charset=utf-8";
            if (ext == ".json") return "application/json";
            if (ext == ".svg") return "image/svg+xml";
            if (ext == ".png") return "image/png";
            if (ext == ".ico") return "image/x-icon";
            return "application/octet-stream";
        }
    } // namespace

    HttpApi::HttpApi(Options opt, ConfigStore &cfg, ZenohBridge &zenoh, ProcessSupervisor &sup)
        : opt_(std::move(opt)), cfg_(cfg), zenoh_(zenoh), sup_(sup)
    {
    }

    HttpApi::~HttpApi()
    {
        stop();
    }

    Status HttpApi::start()
    {
        svr_ = std::make_unique<httplib::Server>();
        svr_->set_payload_max_length(4 * 1024 * 1024);
        registerRoutes();
        thread_ = std::thread([this] {
            if (!svr_->listen(opt_.host, opt_.port))
                std::cerr << "[server] http listen failed on " << opt_.host << ":" << opt_.port << std::endl;
        });
        // 等最多 2 s 确认端口已开
        for (int i = 0; i < 40 && !svr_->is_running(); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (!svr_->is_running())
            return makeError(1, "cannot bind " + opt_.host + ":" + std::to_string(opt_.port));
        bcast_ = std::thread([this] { broadcastThread(); });
        return Status::Ok();
    }

    void HttpApi::stop()
    {
        if (stop_.exchange(true))
            return;
        if (svr_)
            svr_->stop();
        if (thread_.joinable())
            thread_.join();
        if (bcast_.joinable())
            bcast_.join();
    }

    void HttpApi::pushEvent(const json &ev)
    {
        std::lock_guard<std::mutex> lk(ws_mtx_);
        events_.push_back(ev);
        if (events_.size() > 500)
            events_.erase(events_.begin(), events_.begin() + (events_.size() - 500));
    }

    json HttpApi::forwardCore(const std::string &op, const json &args, int &http_code)
    {
        std::string err;
        const json r = zenoh_.queryCore(op, args, &err);
        http_code = 200;
        if (!err.empty() || r.is_null() || (r.is_object() && r.empty()))
        {
            http_code = 502;
            return errJson(err.empty() ? "core unreachable" : err);
        }
        return r;
    }
    json HttpApi::forwardSlam(const std::string &op, const json &args, int &http_code)
    {
        std::string err;
        const json r = zenoh_.querySlam(op, args, &err);
        http_code = 200;
        if (!err.empty() || r.is_null() || (r.is_object() && r.empty()))
        {
            http_code = 502;
            return errJson(err.empty() ? "slam unreachable" : err);
        }
        return r;
    }

    void HttpApi::registerRoutes()
    {
        auto &s = *svr_;
        // ---------- health ----------
        s.Get("/api/v1/health", [this](const httplib::Request &, httplib::Response &res) {
            json j;
            j["ok"] = true;
            j["zenoh"] = zenoh_.isOpen();
            j["zenoh_info"] = zenoh_.peerInfo();
            j["core_state_age_ns"] = zenoh_.coreStateAgeNs();
            j["slam_state_age_ns"] = zenoh_.slamStateAgeNs();
            j["processes"] = sup_.statusJson();
            j["config"] = cfg_.stats().loaded;
            j["config_revision"] = cfg_.revision();
            res.set_content(j.dump(), "application/json");
        });
        // ---------- devices / cameras ----------
        s.Get("/api/v1/devices", [this](const httplib::Request &, httplib::Response &res) {
            json j = {{"devices", zenoh_.devices()}};
            res.set_content(j.dump(), "application/json");
        });
        s.Get("/api/v1/cameras", [this](const httplib::Request &, httplib::Response &res) {
            const json st = zenoh_.coreState();
            const json configured = cfg_.json();
            json out = json::array();
            const json cameras = st.contains("cameras") ? st["cameras"] : json::array();
            for (const auto &c : configured["cameras"])
            {
                json e = c;
                e["state"] = nullptr;
                for (const auto &cs : cameras)
                    {
                        const std::string csn = cs.contains("sn") ? cs["sn"].get<std::string>() : cs.value("serial", "");
                        if (csn == c.value("serial", ""))
                            e["state"] = cs;
                    }
                out.push_back(e);
            }
            res.set_content(json{{"cameras", out}, {"revision", cfg_.revision()}}.dump(), "application/json");
        });
        s.Get(R"(/api/v1/cameras/([^/]+)/state)", [this](const httplib::Request &req, httplib::Response &res) {
            const std::string sn = req.matches[1];
            const json st = zenoh_.coreState();
            for (const auto &cs : st.value("cameras", json::array()))
            {
                const std::string csn = cs.contains("sn") ? cs["sn"].get<std::string>() : cs.value("serial", "");
                if (csn == sn)
                {
                    res.set_content(cs.dump(), "application/json");
                    return;
                }
            }
            res.status = 404;
            res.set_content(errJson("camera not in state").dump(), "application/json");
        });
        // ---------- config ----------
        s.Get("/api/v1/config", [this](const httplib::Request &, httplib::Response &res) {
            const json j = cfg_.json();
            res.set_header("ETag", std::to_string(cfg_.revision()));
            res.set_content(j.dump(), "application/json");
        });
        s.Get("/api/v1/config.yaml", [this](const httplib::Request &, httplib::Response &res) {
            res.set_content(cfg_.yaml(), "text/yaml; charset=utf-8");
        });
        s.Get("/api/v1/config/history", [this](const httplib::Request &, httplib::Response &res) {
            res.set_content(json{{"revisions", cfg_.history()}}.dump(), "application/json");
        });
        s.Put("/api/v1/config", [this](const httplib::Request &req, httplib::Response &res) {
            const std::string im = req.get_header_value("If-Match");
            if (im.empty())
            {
                res.status = 428;
                res.set_content(errJson("If-Match header required").dump(), "application/json");
                return;
            }
            uint64_t expected = 0;
            try
            {
                expected = std::stoull(im);
            }
            catch (...)
            {
                res.status = 400;
                res.set_content(errJson("bad If-Match").dump(), "application/json");
                return;
            }
            json body;
            try
            {
                const std::string ct = req.get_header_value("Content-Type");
                if (ct.rfind("text/yaml", 0) == 0 || ct.rfind("application/yaml", 0) == 0)
                    body = platform::yamlToJson(req.body);
                else
                    body = json::parse(req.body);
            }
            catch (const std::exception &e)
            {
                res.status = 400;
                res.set_content(errJson(std::string("bad json: ") + e.what()).dump(), "application/json");
                return;
            }
            std::string err;
            const Status st = cfg_.replace(body, expected, &err);
            if (st.code == 409)
            {
                res.status = 409;
                res.set_content(errJson(err).dump(), "application/json");
                return;
            }
            if (st.code == 422)
            {
                res.status = 422;
                res.set_content(json{{"ok", false}, {"error", err}, {"revision", cfg_.revision()}}.dump(), "application/json");
                return;
            }
            if (!st.ok())
            {
                res.status = 503;
                res.set_content(errJson(st.message).dump(), "application/json");
                return;
            }
            // 下发期望状态：整个配置（含 revision）就是 desired
            std::string derr;
            const Status sd = zenoh_.setDesired(cfg_.json(), &derr);
            pushEvent({{"kind", "config"}, {"revision", cfg_.revision()}, {"ok", sd.ok()}, {"error", derr},
                       {"source", req.remote_addr}, {"time_ns", static_cast<int64_t>(platform::unixNowNs())}});
            res.set_header("ETag", std::to_string(cfg_.revision()));
            res.set_content(json{{"ok", sd.ok()}, {"revision", cfg_.revision()}, {"applied", sd.ok()}, {"error", derr}}.dump(),
                            "application/json");
        });
        // ---------- actions ----------
        s.Post(R"(/api/v1/cameras/([^/]+)/actions/reset)", [this](const httplib::Request &req, httplib::Response &res) {
            int code = 200;
            const json r = forwardCore("reset_camera", {{"sn", req.matches[1]}}, code);
            res.status = code;
            res.set_content(r.dump(), "application/json");
        });
        s.Post("/api/v1/devices/rescan", [this](const httplib::Request &, httplib::Response &res) {
            int code = 200;
            const json r = forwardCore("rescan", json::object(), code);
            res.status = code;
            res.set_content(r.dump(), "application/json");
        });
        // ---------- calibration ----------
        s.Post("/api/v1/calibration/intrinsics", [this](const httplib::Request &req, httplib::Response &res) {
            json body;
            try
            {
                const std::string ct = req.get_header_value("Content-Type");
                if (ct.rfind("text/yaml", 0) == 0 || ct.rfind("application/yaml", 0) == 0)
                    body = platform::yamlToJson(req.body);
                else
                    body = json::parse(req.body);
            }
            catch (const std::exception &e)
            {
                res.status = 400;
                res.set_content(errJson(e.what()).dump(), "application/json");
                return;
            }
            const std::string sn = body.value("sn", "");
            if (sn.empty())
            {
                res.status = 400;
                res.set_content(errJson("missing sn").dump(), "application/json");
                return;
            }
            // board 参数写进 desired 的 calibration 管线配置（若未挂载则追加）
            json cfg = cfg_.json();
            bool found = false;
            for (auto &c : cfg["cameras"])
                if (c.value("serial", "") == sn)
                {
                    if (!c.contains("pipelines")) c["pipelines"] = json::array();
                    for (auto &p : c["pipelines"])
                        if (p.value("type", "") == "calibration")
                        {
                            if (body.contains("board")) p["config"] = body["board"];
                            found = true;
                        }
                    if (!found)
                    {
                        json pd = {{"type", "calibration"}, {"name", "calib"}, {"config", body.value("board", json::object())}};
                        c["pipelines"].push_back(pd);
                        found = true;
                    }
                }
            if (!found)
            {
                res.status = 404;
                res.set_content(errJson("camera not configured: " + sn).dump(), "application/json");
                return;
            }
            std::string err;
            const Status st = cfg_.replace(cfg, cfg_.revision(), &err);
            if (!st.ok())
            {
                res.status = st.code == 422 ? 422 : 503;
                res.set_content(errJson(err).dump(), "application/json");
                return;
            }
            zenoh_.setDesired(cfg_.json(), &err);
            int code = 200;
            const json r = forwardCore("calib_start", {{"sn", sn}, {"pipeline", "calib"}}, code);
            res.status = code;
            json out = r;
            out["revision"] = cfg_.revision();
            res.set_content(out.dump(), "application/json");
        });
        s.Get("/api/v1/calibration/status", [this](const httplib::Request &req, httplib::Response &res) {
            int code = 200;
            const json r = forwardCore("calib_status", {{"sn", req.get_param_value("sn")}, {"pipeline", "calib"}}, code);
            res.status = code;
            res.set_content(r.dump(), "application/json");
        });
        s.Post("/api/v1/calibration/cancel", [this](const httplib::Request &req, httplib::Response &res) {
            json body = json::object();
            try
            {
                if (!req.body.empty()) body = json::parse(req.body);
            }
            catch (...)
            {
            }
            int code = 200;
            const json r = forwardCore("calib_cancel", {{"sn", body.value("sn", req.get_param_value("sn"))}, {"pipeline", "calib"}}, code);
            res.status = code;
            res.set_content(r.dump(), "application/json");
        });
        // ---------- slam ----------
        s.Get("/api/v1/slam/state", [this](const httplib::Request &, httplib::Response &res) {
            res.set_content(json{{"state", zenoh_.slamState()}, {"pose", zenoh_.slamPose()}, {"age_ns", zenoh_.slamStateAgeNs()}}.dump(),
                            "application/json");
        });
        s.Post("/api/v1/slam/actions/reset", [this](const httplib::Request &req, httplib::Response &res) {
            int code = 200;
            json args = json::object();
            try
            {
                if (!req.body.empty()) args = json::parse(req.body);
            }
            catch (...)
            {
            }
            const json r = forwardSlam("reset", args, code);
            res.status = code;
            res.set_content(r.dump(), "application/json");
        });
        s.Post("/api/v1/slam/actions/relocalize", [this](const httplib::Request &, httplib::Response &res) {
            int code = 200;
            const json r = forwardSlam("relocalize", json::object(), code);
            res.status = code;
            res.set_content(r.dump(), "application/json");
        });
        s.Get("/api/v1/slam/map", [this](const httplib::Request &, httplib::Response &res) {
            std::string err;
            const json m = zenoh_.slamMap(&err);
            res.set_content(json{{"map", m}, {"error", err}}.dump(), "application/json");
        });
        // ---------- events ----------
        s.Get("/api/v1/events", [this](const httplib::Request &, httplib::Response &res) {
            std::lock_guard<std::mutex> lk(ws_mtx_);
            res.set_content(json{{"events", events_}}.dump(), "application/json");
        });
        // ---------- processes ----------
        s.Post(R"(/api/v1/processes/([^/]+)/(start|stop|restart))", [this](const httplib::Request &req, httplib::Response &res) {
            const std::string name = req.matches[1], act = req.matches[2];
            if (act == "start") sup_.start(name);
            else if (act == "stop") sup_.stop(name);
            else sup_.restart(name);
            res.set_content(sup_.statusJson().dump(), "application/json");
        });
        // ---------- WebSocket ----------
        s.WebSocket("/ws", [this](const httplib::Request &req, httplib::ws::WebSocket &ws) { wsLoop(ws); });
        // ---------- static ----------
        std::string root = opt_.web_root;
        if (root.empty())
            root = (fs::current_path() / "web").string();
        if (fs::exists(root))
            // 静态资源必须重新校验：否则升级后浏览器会继续跑旧 app.js（旧二进制布局直接解析失败）
            s.set_mount_point("/", root, httplib::Headers{{"Cache-Control", "no-cache"}});
        else
            s.Get("/", [](const httplib::Request &, httplib::Response &res) {
                res.set_content("<html><body><h3>photonvision+ server</h3><p>web/ not found; API under /api/v1/</p></body></html>",
                                "text/html; charset=utf-8");
            });
        s.set_exception_handler([](const auto &req, auto &res, std::exception_ptr ep) {
            std::string msg = "exception";
            try
            {
                if (ep) std::rethrow_exception(ep);
            }
            catch (const std::exception &e)
            {
                msg = e.what();
            }
            res.status = 500;
            res.set_content(errJson(msg).dump(), "application/json");
        });
    }

    void HttpApi::wsLoop(httplib::ws::WebSocket &ws)
    {
        WsSession sess;
        sess.ws = &ws;
        {
            std::lock_guard<std::mutex> lk(ws_mtx_);
            sessions_[&ws] = sess;
        }
        ws.send(json{{"type", "hello"}, {"api", "v1"}, {"revision", cfg_.revision()}}.dump());
        std::string msg;
        while (!stop_.load())
        {
            const httplib::ws::ReadResult r = ws.read(msg);
            if (r == httplib::ws::ReadResult::Fail)
                break;
            if (r == httplib::ws::ReadResult::Text)
            {
                try
                {
                    const json j = json::parse(msg);
                    const std::string type = j.value("type", "");
                    std::lock_guard<std::mutex> lk(ws_mtx_);
                    auto it = sessions_.find(&ws);
                    if (it == sessions_.end()) break;
                    if (type == "subscribe")
                    {
                        for (const auto &p : j.value("previews", json::array()))
                        {
                            const std::string sn = p.get<std::string>();
                            if (it->second.previews.insert(sn).second)
                                zenoh_.addPreviewSubscriber(sn);
                        }
                        for (const auto &t : j.value("topics", json::array()))
                            it->second.topics.insert(t.get<std::string>());
                    }
                    else if (type == "unsubscribe")
                    {
                        for (const auto &p : j.value("previews", json::array()))
                        {
                            const std::string sn = p.get<std::string>();
                            if (it->second.previews.erase(sn))
                                zenoh_.removePreviewSubscriber(sn);
                        }
                        for (const auto &t : j.value("topics", json::array()))
                            it->second.topics.erase(t.get<std::string>());
                    }
                    else if (type == "ping")
                        ws.send(json{{"type", "pong"}}.dump());
                }
                catch (...)
                {
                }
            }
        }
        std::set<std::string> previews;
        {
            std::lock_guard<std::mutex> lk(ws_mtx_);
            auto it = sessions_.find(&ws);
            if (it != sessions_.end())
            {
                previews = it->second.previews;
                sessions_.erase(it);
            }
        }
        for (const auto &sn : previews)
            zenoh_.removePreviewSubscriber(sn);
    }

    void HttpApi::broadcastThread()
    {
        int64_t last_state_ns = 0;
        while (!stop_.load())
        {
            // 5 ms 轮询：预览段一到就转发。原先 100 ms 只在每个 tick 取"最新一段"，
            // 30/60 fps 的流会被抽成 ≤10 fps，且丢掉中间的 P 帧 → H.264 参考链断裂，
            // 画面出现"动态鬼影"直到下一个 IDR。
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            if (stop_.load())
                break;
            const int64_t now = static_cast<int64_t>(platform::unixNowNs());
            std::map<void *, WsSession> snap;
            {
                std::lock_guard<std::mutex> lk(ws_mtx_);
                snap = sessions_;
            }
            if (snap.empty())
                continue;
            // state 5 Hz
            if (now - last_state_ns > 200000000)
            {
                last_state_ns = now;
                const std::string state = json{{"type", "state"}, {"core", zenoh_.coreState()}, {"slam", zenoh_.slamState()}}.dump();
                const std::string pose = json{{"type", "pose"}, {"pose", zenoh_.slamPose()}}.dump();
                for (const auto &[k, s] : snap)
                    if (s.ws && s.ws->is_open())
                    {
                        if (s.topics.empty() || s.topics.count("state")) s.ws->send(state);
                        if (s.topics.count("pose")) s.ws->send(pose);
                    }
            }
            // previews：按游标顺序送，保证每个 delta 的参考帧都发过
            for (const auto &[k, s] : snap)
            {
                if (!s.ws || !s.ws->is_open() || s.previews.empty()) continue;
                std::map<std::string, uint64_t> advanced;
                for (const auto &sn : s.previews)
                {
                    const auto it = s.seen_seq.find(sn);
                    uint64_t cursor = it == s.seen_seq.end() ? ZenohBridge::kNoSeq : it->second;
                    std::vector<PreviewFrame> frames;
                    if (!zenoh_.readPreview(sn, cursor, frames, 8))
                        continue;
                    for (const auto &f : frames)
                    {
                        std::string bin;
                        bin.push_back(static_cast<char>(sn.size()));
                        bin += sn;
                        uint64_t st = static_cast<uint64_t>(f.stamp_ns);
                        bin.append(reinterpret_cast<const char *>(&st), 8);
                        uint32_t flags = (f.keyframe ? 1u : 0u);
                        bin.append(reinterpret_cast<const char *>(&flags), 4);
                        bin.push_back(static_cast<char>(f.jpeg ? 1 : 0)); // 0=H264Segment, 1=JpegFrame
                        bin.append(reinterpret_cast<const char *>(f.bytes.data()), f.bytes.size());
                        if (!s.ws->send(bin.data(), bin.size()))
                            break; // 连接已断，下一轮 wsLoop 会清掉会话
                    }
                    advanced[sn] = cursor;
                }
                if (!advanced.empty())
                {
                    std::lock_guard<std::mutex> lk(ws_mtx_);
                    auto it = sessions_.find(k);
                    if (it != sessions_.end())
                        for (const auto &[sn, cur] : advanced)
                            it->second.seen_seq[sn] = cur;
                }
            }
        }
    }
} // namespace pv::server
