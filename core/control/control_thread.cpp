#include "control_thread.h"

#include <stdexcept>

#include "libs/platform/platform.h"


namespace pv::core
{
    ControlThread::ControlThread(Handler handler, size_t queue_capacity)
        : handler_(std::move(handler)), capacity_(queue_capacity)
    {
    }

    ControlThread::~ControlThread() { stop(); }

    bool ControlThread::post(Command cmd)
    {
        {
            std::lock_guard<std::mutex> lk(mtx_);
            if (queue_.size() >= capacity_)
                return false;
            queue_.push_back(std::move(cmd));
        }
        cv_.notify_one();
        return true;
    }

    void ControlThread::requestTick()
    {
        tick_requested_.store(true, std::memory_order_release);
        cv_.notify_one();
    }

    size_t ControlThread::pending() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return queue_.size();
    }

    void ControlThread::start()
    {
        if (running_.exchange(true))
            return;
        thread_ = std::thread([this] { run(); });
    }

    void ControlThread::stop()
    {
        if (!running_.exchange(false))
            return;
        cv_.notify_all();
        if (thread_.joinable())
            thread_.join();
    }

    bool ControlThread::pop(Command &out)
    {
        std::unique_lock<std::mutex> lk(mtx_);
        if (queue_.empty())
            return false;
        out = std::move(queue_.front());
        queue_.pop_front();
        return true;
    }

    void ControlThread::run()
    {
        platform::setThreadName("pv-core:control");
        auto next_tick = std::chrono::steady_clock::now() + tick_interval_;
        while (running_.load())
        {
            Command cmd;
            if (pop(cmd))
            {
                CommandResult result;
                try
                {
                    result = handler_ ? handler_(cmd.op, cmd.args) : CommandResult::Fail("no handler");
                }
                catch (const std::exception &e)
                {
                    result = CommandResult::Fail(std::string("exception: ") + e.what());
                }
                if (cmd.done)
                    cmd.done(result);
                processed_.fetch_add(1);
                continue;
            }

            const bool tick_now = tick_requested_.exchange(false) ||
                                  std::chrono::steady_clock::now() >= next_tick;
            if (tick_now)
            {
                next_tick = std::chrono::steady_clock::now() + tick_interval_;
                try
                {
                    if (handler_)
                        handler_("#tick", nlohmann::json::object());
                }
                catch (const std::exception &e)
                {
                    if (handler_)
                        handler_("#tick_error", nlohmann::json{{"what", e.what()}});
                }
            }
            else
            {
                std::unique_lock<std::mutex> lk(mtx_);
                cv_.wait_for(lk, std::chrono::milliseconds(20));
            }
        }
    }
} // namespace pv::core
