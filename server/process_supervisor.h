#pragma once
#ifndef PV_SERVER_PROCESS_SUPERVISOR_H
#define PV_SERVER_PROCESS_SUPERVISOR_H

// ============================================================
// ProcessSupervisor（40-server.md §4.2）：按需启动 / 监督 core 与 slam 子进程。
//   * --no-spawn：不启动子进程，只连接（开发 / 手动运行进程时用）
//   * 退出码非 0 → 1→2→4→8→30 s 退避重启；30 分钟 5 次 → 停止重试
//   * Windows：Job Object（KILL_ON_JOB_CLOSE），server 退出时子进程随之结束
//   * 子进程 stdout/stderr → logs/<name>.log
// ============================================================

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "core/common/status.h"

namespace pv::server
{
    struct SupervisedProcess
    {
        std::string name;
        std::string exe;
        std::string args;
        std::atomic<bool> enabled{true};
        // 运行态
        std::atomic<bool> running{false};
        std::atomic<int> exit_code{0};
        std::atomic<uint64_t> restarts{0};
        std::chrono::steady_clock::time_point started_at{};
        std::chrono::steady_clock::time_point last_exit_at{};
        int backoff_s = 1;
        std::vector<std::chrono::steady_clock::time_point> recent_restarts;
        void *handle = nullptr; // platform
        void *job = nullptr;
        int pid = 0;
    };

    class ProcessSupervisor
    {
    public:
        struct Options
        {
            bool spawn = true;
            std::string exe_dir;     // core / slam 可执行文件所在目录（空 = 与 server 同目录）
            std::string log_dir = "logs";
            std::string config_path; // 传给子进程 --config
            std::string zenoh_connect; // 传给子进程 --connect
        };

        explicit ProcessSupervisor(Options opt);
        ~ProcessSupervisor();

        // 注册并（若 enabled）启动
        void addProcess(const std::string &name, const std::string &exe, const std::string &args, bool enabled);
        Status startAll();
        void stopAll();
        void start(const std::string &name);
        void stop(const std::string &name);
        void restart(const std::string &name);

        nlohmann::json statusJson() const;
        bool anyRunning() const;

    private:
        void monitorLoop();
        bool spawnOne(SupervisedProcess &p);
        void killOne(SupervisedProcess &p);
        void reapOne(SupervisedProcess &p);
        std::string exePath(const std::string &exe) const;

        Options opt_;
        std::map<std::string, std::shared_ptr<SupervisedProcess>> procs_;
        mutable std::mutex mtx_;
        std::thread monitor_;
        std::atomic<bool> stop_{false};
    };
} // namespace pv::server

#endif // PV_SERVER_PROCESS_SUPERVISOR_H
