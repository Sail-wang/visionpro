#include "pipeline.h"

#include <algorithm>
#include <cstdio>

#include "libs/platform/platform.h"

namespace pv::core
{
    const char *toString(PipelineState s)
    {
        switch (s)
        {
        case PipelineState::Unloaded: return "Unloaded";
        case PipelineState::Configured: return "Configured";
        case PipelineState::Running: return "Running";
        case PipelineState::Faulted: return "Faulted";
        }
        return "?";
    }

    // ============================================================
    // Registry
    // ============================================================
    PipelineRegistry &PipelineRegistry::instance()
    {
        static PipelineRegistry r;
        return r;
    }
    void PipelineRegistry::add(std::string type, PipelineFactory f)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        for (auto &[t, fn] : factories_)
            if (t == type)
            {
                fn = std::move(f);
                return;
            }
        factories_.emplace_back(std::move(type), std::move(f));
    }
    std::unique_ptr<IPipeline> PipelineRegistry::create(const std::string &type) const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        for (const auto &[t, fn] : factories_)
            if (t == type)
                return fn();
        return nullptr;
    }
    std::vector<std::string> PipelineRegistry::types() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        std::vector<std::string> out;
        for (const auto &[t, fn] : factories_)
            out.push_back(t);
        return out;
    }

    // ============================================================
    // Runner
    // ============================================================
    PipelineRunner::PipelineRunner() = default;
    PipelineRunner::~PipelineRunner() { stop(); }
    PipelineRunner::PipelineRunner(PipelineRunner &&o) noexcept
        : hub_(o.hub_), pipeline_(std::move(o.pipeline_)), name_(std::move(o.name_)), shutdown_(o.shutdown_),
          state_(o.state_.load()), want_unload_(o.want_unload_.load())
    {
        o.hub_ = nullptr;
        o.shutdown_ = nullptr;
        o.state_.store(PipelineState::Unloaded);
    }
    PipelineRunner &PipelineRunner::operator=(PipelineRunner &&o) noexcept
    {
        if (this != &o)
        {
            stop();
            hub_ = o.hub_;
            pipeline_ = std::move(o.pipeline_);
            name_ = std::move(o.name_);
            shutdown_ = o.shutdown_;
            state_.store(o.state_.load());
            o.hub_ = nullptr;
            o.shutdown_ = nullptr;
            o.state_.store(PipelineState::Unloaded);
        }
        return *this;
    }

    Status PipelineRunner::start(FrameHub &hub, std::shared_ptr<IPipeline> pipeline, const std::string &thread_name,
                                 std::atomic<bool> *shutdown)
    {
        stop();
        if (!pipeline)
            return Status::error(1, "null pipeline");
        hub_ = &hub;
        pipeline_ = std::move(pipeline);
        name_ = thread_name;
        shutdown_ = shutdown;
        state_.store(PipelineState::Running);
        thread_ = std::thread([this] { run(); });
        return Status::Ok();
    }

    void PipelineRunner::stop()
    {
        if (thread_.joinable())
        {
            // Cursor::take 有 100 ms 超时，线程会看到 state_ 变化后退出
            state_.store(PipelineState::Configured);
            thread_.join();
        }
        if (pipeline_)
            pipeline_->flush();
        pipeline_.reset();
        hub_ = nullptr;
        state_.store(PipelineState::Unloaded);
    }

    void PipelineRunner::run()
    {
        platform::setThreadName(name_);
        FrameHub::Cursor cursor(*hub_, FrameHub::Cursor::Mode::LatestOnly);
        // fps / 延迟 EMA
        const auto t0 = std::chrono::steady_clock::now();
        uint64_t frames = 0, errors = 0;
        double latency_ema = 0;
        (void)frames; (void)errors; (void)latency_ema;
        while (state_.load() == PipelineState::Running)
        {
            if (shutdown_ && shutdown_->load())
                break;
            FramePtr f = cursor.take(std::chrono::milliseconds(100));
            if (!f)
                continue;
            const auto t1 = std::chrono::steady_clock::now();
            try
            {
                pipeline_->onFrame(*f);
                consecutive_errors_.store(0);
            }
            catch (const std::exception &)
            {
                ++errors;
                if (consecutive_errors_.fetch_add(1) + 1 >= 100)
                {
                    state_.store(PipelineState::Faulted);
                    break;
                }
            }
            catch (...)
            {
                ++errors;
                if (consecutive_errors_.fetch_add(1) + 1 >= 100)
                {
                    state_.store(PipelineState::Faulted);
                    break;
                }
            }
            f.reset(); // 及时归还像素，不等下一轮
            ++frames;
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
            latency_ema = latency_ema == 0 ? ms : latency_ema * 0.9 + ms * 0.1;
            // 把统计写回管线（管线自己维护 fps/latency/bytes）
            if (frames % 30 == 0)
            {
                // 管线 stats() 由实现自己维护；这里只保证 errors 计数在 Faulted 时可见
            }
        }
        state_.store(state_.load() == PipelineState::Faulted ? PipelineState::Faulted : PipelineState::Configured);
    }

    PipelineStats PipelineRunner::stats() const
    {
        PipelineStats s;
        if (pipeline_)
            s = pipeline_->stats();
        return s;
    }
} // namespace pv::core
