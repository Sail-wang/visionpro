#pragma once
#ifndef PV_CONTROL_THREAD_H
#define PV_CONTROL_THREAD_H

// ============================================================
// 控制线程：唯一修改相机/管线状态的地方；唯一调用 EnumDevices 的线程。
//
// 所有外部事件（Zenoh 查询、SDK 异常回调、热插拔监听）只把命令投进有界队列；
// ControlThread 串行执行。命令处理返回 {ok, revision, error}。
//
// 命令集合（10-vision-core §8，都幂等）：
//   set_desired  完整期望状态 + revision（落后则拒绝，触发重新拉取）
//   reload       重新 query pv/server/config/desired
//   reset_camera sn：Faulted → Opening，重置退避
//   rescan       立即枚举一次
//   calib_start / calib_stop  交给标定管线（管线落地后实现）
// ============================================================

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "core/common/status.h"

namespace pv::core
{
    struct CommandResult
    {
        bool ok = true;
        uint64_t revision = 0;
        std::string error;
        nlohmann::json extra = nlohmann::json::object();

        static CommandResult Ok(uint64_t rev) { return {true, rev, "", nlohmann::json::object()}; }
        static CommandResult Fail(const std::string &e, uint64_t rev = 0) { return {false, rev, e, nlohmann::json::object()}; }
    };

    // 一次待处理的命令 + 完成回调（Zenoh 回调等它的 future）
    struct Command
    {
        std::string op;          // "set_desired" | "reload" | ...
        nlohmann::json args = nlohmann::json::object();
        std::function<void(CommandResult)> done; // 可为空（fire-and-forget）
    };

    class ControlThread
    {
    public:
        using Handler = std::function<CommandResult(const std::string &op, const nlohmann::json &args)>;
        ControlThread(Handler handler, size_t queue_capacity = 64);
        ~ControlThread();
        ControlThread(const ControlThread &) = delete;
        ControlThread &operator=(const ControlThread &) = delete;

        // 任意线程：投递命令。队列满返回 false（调用方应回答 busy）
        bool post(Command cmd);
        // 任意线程：请求尽快 tick（发现事件、断线事件）
        void requestTick();
        // 控制线程：周期 tick 的间隔
        void setTickInterval(std::chrono::milliseconds interval) { tick_interval_ = interval; }

        void start();
        void stop();

        size_t pending() const;
        uint64_t processed() const { return processed_.load(); }

    private:
        void run();
        bool pop(Command &out);

        Handler handler_;
        const size_t capacity_;
        std::chrono::milliseconds tick_interval_{200};

        std::deque<Command> queue_;
        mutable std::mutex mtx_;
        std::condition_variable cv_;
        std::atomic<bool> running_{false};
        std::atomic<bool> tick_requested_{false};
        std::atomic<uint64_t> processed_{0};
        std::thread thread_;
    };
} // namespace pv::core

#endif // PV_CONTROL_THREAD_H
