#include "core_app.h"

#include <algorithm>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <sstream>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <unistd.h>
#endif

#include "core/pipelines/apriltag/apriltag_pipeline.h"
#include "core/pipelines/calibration/calibration_pipeline.h"
#include "core/pipelines/preview/preview_pipeline.h"
#include "libs/platform/device_watcher.h"
#include "libs/platform/platform.h"

namespace pv::core
{
    namespace
    {
        std::atomic<bool> g_shutdown{false};
        void onSignal(int) { g_shutdown.store(true); }

        std::string hostId()
        {
            char buf[256] = {};
#ifdef _WIN32
            DWORD n = sizeof(buf);
            GetComputerNameA(buf, &n);
            return std::string(buf, n);
#else
            gethostname(buf, sizeof(buf));
            return std::string(buf);
#endif
        }
    } // namespace

    CoreApp::CoreApp(CoreOptions options) : opt_(std::move(options)) { start_ns_ = platform::unixNowNs(); }
    CoreApp::~CoreApp() = default;

    // ============================================================
    // Zenoh
    // ============================================================
    Status CoreApp::openZenoh()
    {
        if (opt_.standalone)
        {
            zenoh_state_ = "standalone";
            standalone_ = true;
            return Status::Ok();
        }
        zenoh_io::SessionConfig cfg;
        cfg.mode = opt_.mode;
        cfg.listen = opt_.listen;
        if (!opt_.connect.empty())
            cfg.connect = {opt_.connect};
        cfg.multicast_scouting = !opt_.no_scouting;
        cfg.name = "photonvision-core";

        Status st;
        for (int attempt = 1; attempt <= 3; ++attempt)
        {
            st = zenoh_.open(cfg);
            if (st.ok())
                break;
            std::cerr << "[core] zenoh open attempt " << attempt << " failed: " << st.message << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(300 * attempt));
        }
        if (!st.ok())
        {
            zenoh_state_ = "standalone";
            std::cerr << "[core] zenoh unavailable, running standalone" << std::endl;
            standalone_ = true;
            return Status::Ok();
        }
        zenoh_state_ = "connected";

        state_pub_ = std::make_unique<zenoh_io::Publisher>();
        discovery_pub_ = std::make_unique<zenoh_io::Publisher>();
        state_pub_->declare(zenoh_, "pv/state/core", zenoh_io::Qos::DataDrop);
        discovery_pub_->declare(zenoh_, "pv/discovery", zenoh_io::Qos::DataDrop);

        // 控制面：query pv/ctrl/core → 投递到控制线程并等待结果（超时 2 s）
        ctrl_queryable_ = std::make_unique<zenoh_io::Queryable>();
        ctrl_queryable_->declare(
            zenoh_, "pv/ctrl/core",
            [this](const zenoh_io::QueryRequest &req, zenoh_io::QueryReply &reply) {
                // control_ 在 openZenoh() 之后才创建：这里必须每次现取，不能在声明时捕获裸指针
                ControlThread *ctl = control_.get();
                nlohmann::json args = nlohmann::json::object();
                std::string op = req.parameters.empty() ? req.key : req.parameters;
                try
                {
                    if (!req.payload.empty())
                    {
                        auto j = nlohmann::json::parse(req.payload.begin(), req.payload.end());
                        op = j.value<std::string>("op", op);
                        if (j.contains("args"))
                            args = j["args"];
                        else if (j.is_object())
                            args = j;
                    }
                    else if (req.parameters.find("op=") == 0)
                    {
                        op = req.parameters.substr(3);
                    }
                }
                catch (...)
                {
                }
                if (!ctl)
                {
                    reply.replyError("control thread not ready");
                    return;
                }
                std::promise<CommandResult> pr;
                auto fut = pr.get_future();
                ctl->post(Command{op, args, [&pr](CommandResult r) { pr.set_value(std::move(r)); }});
                if (fut.wait_for(std::chrono::seconds(2)) != std::future_status::ready)
                {
                    reply.replyError("control busy");
                    return;
                }
                CommandResult r = fut.get();
                nlohmann::json out = {{"ok", r.ok}, {"revision", r.revision}};
                if (!r.error.empty())
                    out["error"] = r.error;
                if (!r.extra.is_null())
                    out.merge_patch(r.extra);
                reply.replyJson(req.key, out.dump());
            });
        return Status::Ok();
    }

    // ============================================================
    // 相机
    // ============================================================
    std::vector<DeviceInfo> CoreApp::enumerate()
    {
        if (!driver_.available() || !driver_.enumerate)
            return {};
        return driver_.enumerate(driver_.runtime, platform::unixNowNs());
    }

    Status CoreApp::openCameras()
    {
        Status st;
        driver_ = loadDriverBackend("hik", &st);
        if (!driver_.available())
        {
            std::cerr << "[core] camera driver unavailable: " << st.message << " (will run without cameras)" << std::endl;
            driver_ = DriverBackend{};
        }
        CameraManagerConfig cfg;
        cameras_ = std::make_unique<CameraManager>(registry_, nullptr, cfg);
        if (driver_.available())
        {
            cameras_ = std::make_unique<CameraManager>(registry_, driver_.factory, cfg);
            cameras_->setNativeOpener(driver_.native_opener);
        }
        // 首次枚举（失败不致命）
        const std::vector<DeviceInfo> present = enumerate();
        const auto events = registry_.update(present, platform::unixNowNs());
        publishDiscovery(events);
        return Status::Ok();
    }

    void CoreApp::cacheDesired(const DesiredState &d) const
    {
        try
        {
            std::filesystem::create_directories(opt_.cache_dir);
            const std::string tmp = opt_.cache_dir + "/last_desired.tmp";
            const std::string dst = opt_.cache_dir + "/last_desired.json";
            std::ofstream(tmp) << desiredToJson(d).dump(2);
            std::filesystem::rename(tmp, dst);
        }
        catch (...)
        {
        }
    }

    bool CoreApp::loadCachedDesired(DesiredState &d) const
    {
        try
        {
            std::ifstream in(opt_.cache_dir + "/last_desired.json");
            if (!in)
                return false;
            nlohmann::json j;
            in >> j;
            return parseDesiredJson(j, d).ok();
        }
        catch (...)
        {
            return false;
        }
    }

    Status CoreApp::pullDesired()
    {
        if (standalone_)
        {
            // standalone：没有后端；用本地缓存或配置文件
            if (loadCachedDesired(desired_))
                return Status::Ok();
            if (!opt_.config_path.empty())
                return loadDesiredFromYaml(opt_.config_path, desired_);
            // 都没有：从命令行 --sn 构造最小 desired
            DesiredState d;
            for (const auto &sn : opt_.sns)
            {
                CameraConfig c;
                c.camera.serial = sn;
                c.camera.alias = sn;
                CameraSettings s;
                s.pixel_format = "Mono8";
                s.width = 1440;
                s.height = 1080;
                s.fps = 120;
                s.exposure_us = 4000;
                c.camera.settings = s;
                if (opt_.with_preview)
                {
                    PipelineDesired pd;
                    pd.type = "preview";
                    pd.name = "preview";
                    c.pipelines.push_back(std::move(pd));
                }
                if (opt_.with_tags)
                {
                    PipelineDesired pd;
                    pd.type = "apriltag";
                    pd.name = "tags";
                    c.pipelines.push_back(std::move(pd));
                }
                if (opt_.with_calib)
                {
                    PipelineDesired pd;
                    pd.type = "calibration";
                    pd.name = "calib";
                    c.pipelines.push_back(std::move(pd));
                }
                d.cameras.push_back(std::move(c));
            }
            desired_ = std::move(d);
            return Status::Ok();
        }
        std::vector<zenoh_io::QueryReplyItem> items;
        std::string err;
        if (zenoh_io::query(zenoh_, "pv/server/config/desired", "", items, std::chrono::seconds(2), &err) &&
            !items.empty())
        {
            try
            {
                const nlohmann::json j = nlohmann::json::parse(items[0].payload.begin(), items[0].payload.end());
                const Status sp = parseDesiredJson(j, desired_);
                if (sp.ok())
                {
                    cacheDesired(desired_);
                    return Status::Ok();
                }
                err = sp.message;
            }
            catch (const std::exception &e)
            {
                err = e.what();
            }
        }
        std::cerr << "[core] desired pull failed (" << err << "), using cache" << std::endl;
        if (loadCachedDesired(desired_))
            return Status::Ok();
        if (!opt_.config_path.empty())
            if (loadDesiredFromYaml(opt_.config_path, desired_).ok())
                return Status::Ok();
        // 都没有：用 --sn 构造最小 desired（冒烟 / 首次启动无后端）
        if (!opt_.sns.empty())
        {
            DesiredState d;
            for (const auto &sn : opt_.sns)
            {
                CameraConfig c;
                c.camera.serial = sn;
                c.camera.alias = sn;
                CameraSettings s;
                s.pixel_format = "Mono8";
                s.width = 1440;
                s.height = 1080;
                s.fps = 120;
                s.exposure_us = 4000;
                c.camera.settings = s;
                if (opt_.with_preview)
                {
                    PipelineDesired pd;
                    pd.type = "preview";
                    pd.name = "preview";
                    c.pipelines.push_back(std::move(pd));
                }
                if (opt_.with_tags)
                {
                    PipelineDesired pd;
                    pd.type = "apriltag";
                    pd.name = "tags";
                    c.pipelines.push_back(std::move(pd));
                }
                if (opt_.with_calib)
                {
                    PipelineDesired pd;
                    pd.type = "calibration";
                    pd.name = "calib";
                    c.pipelines.push_back(std::move(pd));
                }
                d.cameras.push_back(std::move(c));
            }
            desired_ = std::move(d);
            return Status::Ok();
        }
        return Status::error(1, "no desired state available");
    }

    // ============================================================
    // 控制线程
    // ============================================================
    void CoreApp::applyDesired(const DesiredState &d)
    {
        std::vector<CameraDesired> cams;
        for (const auto &c : d.cameras)
        {
            CameraDesired cd = c.camera;
            cd.hub_slots = opt_.hub_slots;
            cd.buffers = opt_.buffers;
            for (const auto &p : c.pipelines)
            {
                PipelineDesiredRuntime pd;
                pd.type = p.type;
                pd.name = p.name;
                pd.config = p.config;
                cd.pipelines.push_back(std::move(pd));
            }
            cams.push_back(std::move(cd));
        }
        if (!standalone_ && !opt_.sns.empty())
        {
            // 冒烟模式：只开 --sn 指定的相机
            std::vector<CameraDesired> filtered;
            for (auto &c : cams)
                if (std::find(opt_.sns.begin(), opt_.sns.end(), c.serial) != opt_.sns.end())
                    filtered.push_back(std::move(c));
            cams = std::move(filtered);
        }
        cameras_->setPipelineContextFactory([this](const std::string &sn, const std::string &alias) {
            return makePipelineContext(sn, alias);
        });
        cameras_->setShutdownFlag(&shutdown_flag_);
        cameras_->setDesired(std::move(cams));
    }

    zenoh_io::Publisher &CoreApp::publisherFor(const std::string &key, PublishQos qos)
    {
        auto it = topic_pubs_.find(key);
        if (it != topic_pubs_.end())
            return *it->second;
        auto pub = std::make_unique<zenoh_io::Publisher>();
        zenoh_io::Qos zq = qos == PublishQos::RealTimeDrop ? zenoh_io::Qos::RealTimeDrop
                       : qos == PublishQos::DataBlock ? zenoh_io::Qos::DataBlock
                                                      : zenoh_io::Qos::DataDrop;
        if (pub->declare(zenoh_, key, zq).ok())
            logLine("info", "declared publisher " + key);
        auto *raw = pub.get();
        topic_pubs_[key] = std::move(pub);
        return *raw;
    }

    void CoreApp::logLine(const std::string &level, const std::string &msg)
    {
        const uint64_t now = platform::unixNowNs();
        telemetry_.events().push(level, "pipeline", "", msg, now);
        std::cerr << "[" << level << "] " << msg << std::endl;
    }

    PipelineContext CoreApp::makePipelineContext(const std::string &sn, const std::string &alias)
    {
        PipelineContext ctx;
        ctx.serial = sn;
        ctx.alias = alias;
        ctx.shutdown = &shutdown_flag_;
        if (!standalone_)
        {
            ctx.publish = [this](const std::string &key, const uint8_t *data, size_t size, PublishQos qos) {
                auto &pub = publisherFor(key, qos);
                return pub.put(data, size);
            };
            ctx.publishJson = [this](const std::string &key, const nlohmann::json &j) {
                auto &pub = publisherFor(key, PublishQos::DataDrop);
                return pub.putString(j.dump());
            };
            ctx.subscriberCount = [this](const std::string &key) -> int {
                auto it = topic_pubs_.find(key);
                if (it == topic_pubs_.end())
                    return -1;
                return it->second->hasSubscriberTracking() ? it->second->subscriberCount() : -1;
            };
        }
        else
        {
            // standalone：无 Zenoh；preview 需要订阅者才挂载，这里视为始终有 1 个订阅者（冒烟）
            ctx.subscriberCount = [](const std::string &) -> int { return 1; };
            ctx.publish = [](const std::string &, const uint8_t *, size_t, PublishQos) { return true; };
        }
        ctx.log = [this](const std::string &level, const std::string &msg) { logLine(level, msg); };
        return ctx;
    }

    CommandResult CoreApp::onCommand(const std::string &op, const nlohmann::json &args)
    {
        if (op == "#tick")
        {
            onTick();
            return CommandResult::Ok(desired_.revision);
        }
        if (op == "#tick_error")
            return CommandResult::Ok(desired_.revision);
        if (op == "set_desired")
        {
            const uint64_t rev = args.value<uint64_t>("revision", 0ULL);
            if (rev && rev < desired_.revision)
                return CommandResult::Fail("revision older than current", desired_.revision);
            DesiredState d;
            if (args.contains("desired"))
            {
                Status st = parseDesiredJson(args["desired"], d);
                if (!st.ok())
                    return CommandResult::Fail(st.message, desired_.revision);
            }
            else
            {
                Status st = parseDesiredJson(args, d);
                if (!st.ok())
                    return CommandResult::Fail(st.message, desired_.revision);
            }
            desired_ = std::move(d);
            cacheDesired(desired_);
            applyDesired(desired_);
            publishState(true);
            return CommandResult::Ok(desired_.revision);
        }
        if (op == "reload")
        {
            Status st = pullDesired();
            if (!st.ok())
                return CommandResult::Fail(st.message, desired_.revision);
            applyDesired(desired_);
            publishState(true);
            return CommandResult::Ok(desired_.revision);
        }
        if (op == "reset_camera")
        {
            const std::string sn = args.value<std::string>("sn", "");
            if (sn.empty())
                return CommandResult::Fail("missing sn", desired_.revision);
            cameras_->resetCamera(sn);
            return CommandResult::Ok(desired_.revision);
        }
        if (op == "rescan")
        {
            const std::vector<DeviceInfo> present = enumerate();
            const auto events = registry_.update(present, platform::unixNowNs());
            publishDiscovery(events);
            cameras_->notifyDiscovery();
            onTick();
            publishState(true);
            return CommandResult::Ok(desired_.revision);
        }
        // ---- 标定控制（20-pipelines.md §4）：管线名默认 "calib"，可通过 args.pipeline 指定 ----
        if (op == "calib_start" || op == "calib_cancel" || op == "calib_status")
        {
            const std::string sn = args.value<std::string>("sn", "");
            const std::string pname = args.value<std::string>("pipeline", "calib");
            if (sn.empty())
                return CommandResult::Fail("missing sn", desired_.revision);
            auto inst = cameras_->pipelineInstance(sn, pname);
            auto calib = std::dynamic_pointer_cast<CalibrationPipeline>(inst);
            if (!calib)
                return CommandResult::Fail("calibration pipeline not running for " + sn, desired_.revision);
            // 标定画面走 preview：把当前 preview 实例（若有）交给标定管线做叠加层
            if (auto pv = std::dynamic_pointer_cast<PreviewPipeline>(cameras_->pipelineInstance(sn, "preview")))
            {
                int w = 0, h = 0;
                pv->dstSize(w, h);
                calib->setPreview(pv, w, h);
            }
            if (op == "calib_start")
            {
                const Status st = calib->start();
                if (!st.ok())
                    return CommandResult::Fail(st.message, desired_.revision);
            }
            else if (op == "calib_cancel")
                calib->cancel();
            CommandResult r = CommandResult::Ok(desired_.revision);
            nlohmann::json j;
            const CalibStatus s = calib->status();
            j["state"] = toString(s.state);
            j["frames"] = s.frames;
            j["min_frames"] = s.min_frames;
            j["max_frames"] = s.max_frames;
            j["pose_bins"] = s.pose_bins;
            j["pos_bins"] = s.pos_bins;
            j["rms_px"] = s.rms_px;
            if (!s.message.empty())
                j["message"] = s.message;
            if (!s.camera_info.is_null())
                j["camera_info"] = s.camera_info;
            r.extra = std::move(j);
            return r;
        }
        return CommandResult::Fail("unknown op: " + op, desired_.revision);
    }

    void CoreApp::onTick()
    {
        const uint64_t now = platform::unixNowNs();
        cameras_->tick(now);
        publishState(false);
    }

    void CoreApp::publishState(bool force)
    {
        const uint64_t now = platform::unixNowNs();
        if (!force && now - last_state_ns_.load() < 500000000ULL) // 2 Hz 上限
            return;
        last_state_ns_.store(now);

        TelemetryInput in;
        fillTelemetryInput(in, now);

        const auto alerts = telemetry_.checkHealth(in, now);
        for (const auto &a : alerts)
            telemetry_.events().pushRateLimited(a, "warn", "health", "core", a, now);

        for (size_t i = 0; i < in.cameras.size(); ++i)
        {
            const auto &c = in.cameras[i];
            nlohmann::json arr = nlohmann::json::array();
            for (const auto &p : c.pipelines)
                arr.push_back({{"name", p.name}, {"type", p.type}, {"state", toString(p.state)},
                               {"fps", p.stats.fps}, {"latency_ms", p.stats.latency_ms}, {"frames", p.stats.frames},
                               {"errors", p.stats.errors}, {"skipped", p.stats.skipped}, {"bytes_out", p.stats.bytes_out},
                               {"backend", p.stats.backend}, {"want_unload", p.want_unload}});
            in.pipelines.emplace_back(i < in.camera_sns.size() ? in.camera_sns[i] : std::string(), arr);
        }
        const nlohmann::json j = telemetry_.snapshot(in, now);
        if (state_pub_)
            state_pub_->putString(j.dump());
    }

    void CoreApp::fillTelemetryInput(TelemetryInput &in, uint64_t now_ns) const
    {
        in.revision = desired_.revision;
        in.zenoh_state = zenoh_state_;
        in.devices = registry_.all();
        in.cameras = cameras_ ? cameras_->snapshot() : std::vector<CameraRuntimeStats>{};
        for (const auto &c : desired_.cameras)
            in.camera_sns.push_back(c.camera.serial);
        if (ptp_)
            in.ptp = ptp_->read();
        in.start_unix_ns = start_ns_;
        in.host_id = host_id_;
        in.pipelines.clear();
        for (size_t i = 0; i < in.cameras.size(); ++i)
        {
            const auto &c = in.cameras[i];
            nlohmann::json arr = nlohmann::json::array();
            for (const auto &p : c.pipelines)
                arr.push_back({{"name", p.name}, {"type", p.type}, {"state", toString(p.state)},
                               {"fps", p.stats.fps}, {"latency_ms", p.stats.latency_ms}, {"frames", p.stats.frames},
                               {"errors", p.stats.errors}, {"skipped", p.stats.skipped}, {"bytes_out", p.stats.bytes_out},
                               {"backend", p.stats.backend}, {"want_unload", p.want_unload}});
            in.pipelines.emplace_back(i < in.camera_sns.size() ? in.camera_sns[i] : std::string(), arr);
        }
        (void)now_ns;
    }

    void CoreApp::publishDiscovery(const std::vector<DiscoveryEvent> &events)
    {
        if (!discovery_pub_)
            return;
        for (const auto &e : events)
        {
            nlohmann::json j;
            j["event"] = e.kind == DiscoveryKind::Added ? "added" : (e.kind == DiscoveryKind::Removed ? "removed" : "reconnected");
            j["sn"] = e.info.serial;
            j["vendor"] = e.info.vendor;
            j["model"] = e.info.model;
            j["transport"] = e.info.transport;
            j["name_alias"] = e.info.user_defined_name;
            j["host_id"] = host_id_;
            discovery_pub_->putString(j.dump());
        }
    }

    // ============================================================
    // 主循环
    // ============================================================
    int CoreApp::run()
    {
        host_id_ = hostId();
        telemetry_.setHostId(host_id_);
        telemetry_.setStarted(start_ns_);
        ptp_ = makePtpMonitor();

        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);

        registerPreviewPipeline(); // 内建管线显式注册（静态库不会被裁掉）；必须在 applyDesired 之前
        registerAprilTagPipeline();
        registerCalibrationPipeline();

        if (openZenoh().ok() && openCameras().ok())
        {
            const Status pd = pullDesired();
            if (!pd.ok())
                std::cerr << "[core] " << pd.message << std::endl;
            applyDesired(desired_);
        }

        control_ = std::make_unique<ControlThread>(
            [this](const std::string &op, const nlohmann::json &args) { return onCommand(op, args); });
        control_->setTickInterval(std::chrono::milliseconds(200));
        control_->start();

        // 发现监听：平台事件 → 只投递"触发枚举"
        watcher_ = platform::makeDeviceWatcher("auto", std::chrono::milliseconds(500));
        if (watcher_)
        {
            ControlThread *ctl = control_.get();
            watcher_->start([this, ctl](platform::DeviceEvent ev) {
                if (ev == platform::DeviceEvent::Query)
                    ctl->requestTick();
                else
                    ctl->post(Command{"rescan", nlohmann::json::object(), nullptr});
            });
        }

        // 时钟线程：每秒对全部相机推进时钟（CameraClock §7：锁存错开、漂移拟合）
        clock_thread_ = std::thread([this] {
            platform::setThreadName("pv-core:clock");
            while (running_.load() && !g_shutdown.load())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                if (cameras_)
                    cameras_->clockTick(platform::unixNowNs());
            }
        });

        running_.store(true);
        std::cout << "[core] running: zenoh=" << zenoh_state_ << " cameras=" << desired_.cameras.size()
                  << " driver=" << (driver_.available() ? driver_.vendor : "none") << " ptp=" << ptp_->backend()
                  << std::endl;

        const auto t0 = std::chrono::steady_clock::now();
        while (running_.load() && !g_shutdown.load())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            if (opt_.seconds > 0 &&
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() >= opt_.seconds)
                break;
        }

        // 冒烟诊断：退出前打印一次最终状态（standalone 下没有 Zenoh 可订阅）
        if (opt_.seconds > 0 || standalone_)
        {
            TelemetryInput in;
            fillTelemetryInput(in, platform::unixNowNs());
            std::cout << "[core] final state: " << telemetry_.snapshot(in, platform::unixNowNs()).dump() << std::endl;
        }
        std::cout << "[core] shutting down" << std::endl;
        running_.store(false);
        if (clock_thread_.joinable())
            clock_thread_.join();
        if (watcher_)
            watcher_->stop();
        if (control_)
            control_->stop(); // 停控制（不再改状态）
        if (ctrl_queryable_)
            ctrl_queryable_->undeclare();
        if (cameras_)
            cameras_->shutdown(); // 停取流（等在途帧归还）→ 关设备
        state_pub_.reset();
        discovery_pub_.reset();
        zenoh_.close();
        driver_.runtime.reset();
        return 0;
    }
} // namespace pv::core
