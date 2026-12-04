#pragma once
#ifndef PV_SERVER_HTTP_API_H
#define PV_SERVER_HTTP_API_H

// ============================================================
// HttpApi（40-server.md §5–§7）：cpp-httplib，前缀 /api/v1，WS /ws，静态 web/。
//   * 配置：GET/PUT（If-Match=revision → 409），校验失败 422 + 字段级错误
//   * 控制面：全部通过 ZenohBridge query 转发（reset / rescan / calib / slam）
//   * WS：文本帧 state/pose/event/preview_info，二进制帧预览 [1B sn_len][sn][8B stamp][4B flags][NAL...]
//   * 预览桥：WS 订阅某 sn → bridge.addPreviewSubscriber（core 据此挂载 Preview 管线）
// ============================================================

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>

#include <httplib.h>

#include "server/config_store.h"
#include "server/process_supervisor.h"
#include "server/zenoh_bridge.h"

namespace pv::server
{
    class HttpApi
    {
    public:
        struct Options
        {
            std::string host = "0.0.0.0";
            int port = 8080;
            std::string web_root; // 空 = <exe_dir>/web
        };

        HttpApi(Options opt, ConfigStore &cfg, ZenohBridge &zenoh, ProcessSupervisor &sup);
        ~HttpApi();

        Status start(); // 非阻塞：后台线程 listen
        void stop();

    private:
        void registerRoutes();
        void wsLoop(httplib::ws::WebSocket &ws);
        void broadcastThread();
        void pushEvent(const nlohmann::json &ev);
        nlohmann::json forwardCore(const std::string &op, const nlohmann::json &args, int &http_code);
        nlohmann::json forwardSlam(const std::string &op, const nlohmann::json &args, int &http_code);

        Options opt_;
        ConfigStore &cfg_;
        ZenohBridge &zenoh_;
        ProcessSupervisor &sup_;
        std::unique_ptr<httplib::Server> svr_;
        std::thread thread_;
        std::atomic<bool> stop_{false};

        // WS 会话：每连接订阅的 previews / topics
        struct WsSession
        {
            httplib::ws::WebSocket *ws = nullptr;
            std::set<std::string> previews;
            std::set<std::string> topics;
            std::map<std::string, uint64_t> seen_seq; // sn -> last sent segment seq
        };
        std::mutex ws_mtx_;
        std::map<void *, WsSession> sessions_;
        std::thread bcast_;
        std::vector<nlohmann::json> events_;
    };
} // namespace pv::server

#endif // PV_SERVER_HTTP_API_H
