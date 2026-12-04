// photonvision-server：服务后端入口（HTTP/WS API、配置、编排、预览转发）
#include <chrono>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <thread>

#include "libs/platform/platform.h"
#include "server/config_store.h"
#include "server/http_api.h"
#include "server/process_supervisor.h"
#include "server/zenoh_bridge.h"

namespace
{
    std::atomic<bool> g_shutdown{false};
    void onSignal(int) { g_shutdown.store(true); }
} // namespace

int main(int argc, char **argv)
{
    pv::platform::TimerResolution timer;
    std::string host = "0.0.0.0";
    int port = 8080;
    std::string config_path = "config/photonvision.yaml";
    std::string web_root;
    std::string zenoh_listen = "tcp/0.0.0.0:7447";
    std::string zenoh_connect;
    std::string exe_dir;
    bool spawn = true;
    int seconds = 0;
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : std::string(); };
        if (a == "--listen") host = next();
        else if (a == "--port") port = std::atoi(next().c_str());
        else if (a == "--config") config_path = next();
        else if (a == "--web-root") web_root = next();
        else if (a == "--zenoh-listen") zenoh_listen = next();
        else if (a == "--zenoh-connect") zenoh_connect = next();
        else if (a == "--exe-dir") exe_dir = next();
        else if (a == "--no-spawn") spawn = false;
        else if (a == "--seconds") seconds = std::atoi(next().c_str());
        else std::cerr << "[server] unknown arg " << a << std::endl;
    }
    
    try
    {
        pv::server::ConfigStore cfg(config_path, (std::filesystem::path(config_path).parent_path() / "history").string());
        const pv::Status sc = cfg.load();
        if (!sc.ok())
            std::cerr << "[server] config: " << sc.message << " (read-only mode)" << std::endl;

        pv::server::ZenohBridge zenoh;
        pv::server::ZenohBridge::Options zo;
        zo.mode = zenoh_connect.empty() ? "router" : "client";
        zo.listen = zenoh_connect.empty() ? zenoh_listen : "";
        if (!zenoh_connect.empty()) zo.connect = {zenoh_connect};
        const pv::Status sz = zenoh.open(zo);
        if (!sz.ok())
            std::cerr << "[server] zenoh: " << sz.message << " (HTTP only)" << std::endl;

        // core / slam 启动时反拉期望状态（决策 #11）：queryable 返回当前配置
        zenoh.setDesiredProvider([&cfg] { return cfg.json(); });

        // 编排：按配置启动 core / slam
        const nlohmann::json doc = cfg.json();
        pv::server::ProcessSupervisor::Options po;
        po.spawn = spawn;
        po.exe_dir = exe_dir;
        po.config_path = config_path;
        po.zenoh_connect = zenoh_connect;
        pv::server::ProcessSupervisor sup(po);
        sup.addProcess("core", "photonvision_core", "--config \"" + config_path + "\"", true);
        sup.addProcess("slam", "photonvision_slam", "--config \"" + config_path + "\"", doc.value("slam", nlohmann::json::object()).value("enabled", false));
        sup.startAll();

        pv::server::HttpApi::Options ho;
        ho.host = host;
        ho.port = port;
        ho.web_root = web_root;
        pv::server::HttpApi http(ho, cfg, zenoh, sup);
        const pv::Status sh = http.start();
        if (!sh.ok())
        {
            std::cerr << "[server] http: " << sh.message << std::endl;
            return 1;
        }
        std::cout << "[server] listening on http://" << host << ":" << port << "  zenoh=" << (zenoh.isOpen() ? "ok" : "off")
                  << "  config=" << config_path << " rev=" << cfg.revision() << std::endl;
        if (zenoh.isOpen())
        {
            // 自检：期望状态 queryable 可达（core / slam 启动时反拉的就是它）
            std::vector<pv::zenoh_io::QueryReplyItem> items;
            std::string qerr;
            const bool ok = pv::zenoh_io::query(zenoh.session(), "pv/server/config/desired", "", items, std::chrono::seconds(2), &qerr);
            std::cout << "[server] desired queryable self-check: " << (ok && !items.empty() ? "ok" : "FAILED " + qerr);
            if (!items.empty())
                std::cout << " payload=" << std::string(items[0].payload.begin(), items[0].payload.end()).substr(0, 160);
            std::cout << std::endl;
        }
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);
        const int64_t start = static_cast<int64_t>(pv::platform::unixNowNs());
        while (!g_shutdown.load())
        {
            if (seconds > 0 && static_cast<int64_t>(pv::platform::unixNowNs()) - start > static_cast<int64_t>(seconds) * 1000000000LL)
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        // 启动后对账由 core 自己完成：core 启动时 query pv/server/config/desired 拉取；这里不再额外下发
        http.stop();
        sup.stopAll();
        zenoh.close();
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << "[server] fatal: " << e.what() << std::endl;
        return 1;
    }
}
