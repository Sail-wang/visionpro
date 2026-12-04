#include "camera_manager.h"

#include <algorithm>

namespace pv::core
{
    CameraManager::CameraManager(DeviceRegistry &registry, DriverFactory factory, CameraManagerConfig cfg)
        : registry_(registry), factory_(std::move(factory)), cfg_(cfg)
    {
    }

    CameraManager::~CameraManager() { shutdown(); }

    void CameraManager::transition(Runtime &rt, CameraState s, const std::string &err)
    {
        if (rt.state != s)
            rt.state = s;
        if (!err.empty())
            rt.last_error = err;
    }

    void CameraManager::stopPipelines(Runtime &rt)
    {
        for (auto &slot : rt.pipelines)
            if (slot.runner)
                slot.runner->stop();
        for (auto &slot : rt.pipelines)
            slot.pipeline.reset();
        rt.pipelines.clear();
    }

    void CameraManager::stopAndClose(Runtime &rt)
    {
        stopPipelines(rt); // 先停管线（释放它们手里的帧）
        if (rt.camera)
        {
            rt.camera->stop();
            if (rt.hub)
                rt.hub->clear();
            rt.camera->close();
        }
        rt.camera.reset();
        rt.hub.reset();
    }

    // 按 desired 同步管线：新增的 configure+start；消失的 stop；Preview 懒加载卸载后保留 desired 但 Unloaded
    void CameraManager::syncPipelines(Runtime &rt)
    {
        if (!rt.hub || rt.state != CameraState::Streaming)
        {
            stopPipelines(rt);
            return;
        }
        if (!pipeline_ctx_factory_)
            return;
        const std::string sn = rt.desired.serial;
        const std::string alias = rt.desired.alias;
        const std::string thread_prefix = "pv-core:" + (alias.empty() ? sn : alias) + "/";

        // 1) 移除不再 desired 的
        for (auto it = rt.pipelines.begin(); it != rt.pipelines.end();)
        {
            const bool still = std::any_of(rt.desired.pipelines.begin(), rt.desired.pipelines.end(),
                                           [&](const PipelineDesiredRuntime &d) { return d.name == it->desired.name; });
            if (!still)
            {
                if (it->runner)
                    it->runner->stop();
                it = rt.pipelines.erase(it);
            }
            else
                ++it;
        }
        // 2) Preview 懒加载：runner 请求卸载 → stop（保留 slot，状态 Unloaded），订阅者回来再 start
        for (auto &slot : rt.pipelines)
            if (slot.runner && slot.runner->wantUnload())
            {
                slot.runner->stop();
                slot.runner.reset();
                slot.pipeline.reset();
            }
        // 3) 新增 / 重建
        for (const auto &d : rt.desired.pipelines)
        {
            auto it = std::find_if(rt.pipelines.begin(), rt.pipelines.end(),
                                   [&](const Runtime::PipelineSlot &s) { return s.desired.name == d.name; });
            if (it != rt.pipelines.end())
            {
                // 配置变了 → 重建
                if (it->desired.type != d.type || it->desired.config != d.config)
                {
                    if (it->runner)
                        it->runner->stop();
                    *it = Runtime::PipelineSlot{};
                    it->desired = d;
                }
                else if (it->runner)
                    continue; // 已在跑
                else
                    it->desired = d; // Unloaded（懒加载卸载后）：尝试重新 start
            }
            else
            {
                Runtime::PipelineSlot slot;
                slot.desired = d;
                rt.pipelines.push_back(std::move(slot));
                it = std::prev(rt.pipelines.end());
            }
            if (it->pipeline)
                continue;
            it->pipeline = PipelineRegistry::instance().create(d.type);
            if (!it->pipeline)
                continue;
            PipelineSettings ps;
            ps.type = d.type;
            ps.name = d.name;
            ps.config = d.config;
            PipelineContext ctx = pipeline_ctx_factory_(sn, alias);
            if (!it->pipeline->configure(ps, ctx).ok())
            {
                it->pipeline.reset();
                continue;
            }
            it->runner = std::make_unique<PipelineRunner>();
            it->runner->start(*rt.hub, it->pipeline, thread_prefix + d.name, shutdown_flag_);
        }
    }

    std::shared_ptr<IPipeline> CameraManager::pipelineInstance(const std::string &sn, const std::string &name) const
    {
        auto it = runtimes_.find(sn);
        if (it == runtimes_.end())
            return nullptr;
        for (const auto &slot : it->second->pipelines)
            if (slot.desired.name == name)
                return slot.pipeline;
        return nullptr;
    }

    Status CameraManager::openCamera(Runtime &rt, const DeviceInfo &info, uint64_t now_ns)
    {
        if (!rt.camera)
        {
            rt.camera = factory_(rt.desired.vendor, rt.desired.serial);
            if (!rt.camera)
                return Status::error(1, "no driver for vendor " + rt.desired.vendor);
            // SDK 异常线程 → 只入队（notifyDisconnect 线程安全），由控制线程 tick 处理
            std::string sn = rt.desired.serial;
            rt.camera->setDisconnectHandler([this, sn](const std::string &) { notifyDisconnect(sn); });
        }
        if (!rt.hub)
            rt.hub = std::make_unique<FrameHub>(rt.desired.hub_slots);

        rt.last_open_ns = now_ns;
        Status st = rt.camera->open(info, rt.desired.settings);
        if (!st.ok() && native_opener_)
            st = native_opener_(*rt.camera, rt.desired.serial, rt.desired.settings);
        return st;
    }

    void CameraManager::reconcile(Runtime &rt, uint64_t now_ns, const std::vector<DeviceInfo> &present)
    {
        const std::string &sn = rt.desired.serial;
        if (!rt.desired.enabled)
        {
            stopAndClose(rt);
            transition(rt, CameraState::Disabled);
            return;
        }

        auto it = std::find_if(present.begin(), present.end(), [&](const DeviceInfo &d) { return d.serial == sn; });
        if (it == present.end())
        {
            if (rt.state == CameraState::Streaming || rt.state == CameraState::Configured)
            {
                stopAndClose(rt);
                transition(rt, CameraState::NotFound, "device disappeared");
            }
            else if (rt.state != CameraState::Faulted)
                transition(rt, CameraState::NotFound);
            return;
        }

        if (!rt.camera)
        {
            // 冷却：同一 SN 两次 open 间隔 ≥ open_cooldown
            if (rt.last_open_ns && now_ns - rt.last_open_ns < static_cast<uint64_t>(cfg_.open_cooldown.count()) * 1000000ULL)
                return;
            transition(rt, CameraState::Opening);
            Status st = openCamera(rt, *it, now_ns);
            if (!st.ok())
            {
                ++rt.open_failures;
                stopAndClose(rt);
                if (rt.open_failures >= cfg_.max_open_failures)
                    transition(rt, CameraState::Faulted, st.message);
                else
                    transition(rt, CameraState::Degraded, st.message);
                return;
            }
            rt.open_failures = 0;
            ++rt.generation;
            transition(rt, CameraState::Configured);
        }

        if (rt.state == CameraState::Configured && !rt.camera->isStreaming())
        {
            Status st = rt.camera->start(*rt.hub);
            if (st.ok())
                transition(rt, CameraState::Streaming);
            else
            {
                ++rt.open_failures;
                transition(rt, CameraState::Degraded, st.message);
            }
        }
        if (rt.state == CameraState::Streaming)
            syncPipelines(rt);
    }

    std::vector<std::string> CameraManager::setDesired(std::vector<CameraDesired> desired)
    {
        std::vector<std::string> rejected;
        std::vector<std::string> keep;
        for (auto &d : desired)
            keep.push_back(d.serial);

        // 不在 desired 里的 → 停止并销毁
        for (auto it = runtimes_.begin(); it != runtimes_.end();)
        {
            if (std::find(keep.begin(), keep.end(), it->first) == keep.end())
            {
                stopAndClose(*it->second); // 销毁前必须 stop + close（在途帧归还）
                it = runtimes_.erase(it);
            }
            else
                ++it;
        }

        const uint64_t now = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                                        std::chrono::system_clock::now().time_since_epoch())
                                                        .count());
        const std::vector<DeviceInfo> present = registry_.presentOnly();

        for (auto &d : desired)
        {
            auto &rt = runtimes_[d.serial];
            if (!rt)
                rt = std::make_unique<Runtime>();
            const bool settings_changed = rt->camera && rt->desired.settings != d.settings;
            const bool enabled_changed = rt->desired.enabled != d.enabled;
            rt->desired = d;
            if (settings_changed)
            {
                // 非 live 字段变更：stop → close → open（generation++）；live 字段交给 applyLive
                CameraSettings diff;
                if (rt->desired.settings.pixel_format || rt->desired.settings.width || rt->desired.settings.height)
                {
                    stopAndClose(*rt);
                    rt->state = CameraState::NotFound; // 让 reconcile 重新 open
                }
                else
                {
                    rt->camera->applyLive(d.settings);
                }
            }
            if (enabled_changed && !d.enabled)
                stopAndClose(*rt);
            reconcile(*rt, now, present);
            if (rt->state == CameraState::Degraded || rt->state == CameraState::Faulted)
                rejected.push_back(d.serial);
        }
        desired_ = std::move(desired);
        return rejected;
    }

    void CameraManager::notifyDisconnect(const std::string &sn) { disconnect_queue_.push_back(sn); }

    void CameraManager::notifyDiscovery() { discovery_dirty_ = true; }

    void CameraManager::resetCamera(const std::string &sn)
    {
        auto it = runtimes_.find(sn);
        if (it == runtimes_.end())
            return;
        it->second->open_failures = 0;
        it->second->backoff = std::chrono::milliseconds(0);
        it->second->next_reconnect_ns = 0;
        if (it->second->state == CameraState::Faulted)
            it->second->state = CameraState::NotFound;
        discovery_dirty_ = true;
    }

    void CameraManager::tick(uint64_t now_ns)
    {
        // 1) 断线事件 → Reconnecting
        for (const auto &sn : disconnect_queue_)
        {
            auto it = runtimes_.find(sn);
            if (it == runtimes_.end())
                continue;
            Runtime &rt = *it->second;
            if (rt.state == CameraState::Streaming || rt.state == CameraState::Configured)
            {
                stopAndClose(rt);
                rt.open_failures = 0;
                rt.backoff = cfg_.reconnect_initial;
                rt.next_reconnect_ns = now_ns + static_cast<uint64_t>(rt.backoff.count()) * 1000000ULL;
                transition(rt, CameraState::Reconnecting, "device disconnected");
                discovery_dirty_ = true;
            }
        }
        disconnect_queue_.clear();

        if (!discovery_dirty_)
            return;
        discovery_dirty_ = false;

        // 2) 对账（含重连子状态：重新枚举已在 caller 侧完成，这里只消费 present 列表）
        const std::vector<DeviceInfo> present = registry_.presentOnly();
        for (auto &[sn, rt] : runtimes_)
        {
            if (rt->state == CameraState::Reconnecting)
            {
                if (now_ns < rt->next_reconnect_ns)
                    continue;
                auto it = std::find_if(present.begin(), present.end(), [&](const DeviceInfo &d) { return d.serial == sn; });
                if (it == present.end())
                    continue; // 等下一次枚举
                Status st = openCamera(*rt, *it, now_ns);
                if (st.ok())
                {
                    rt->open_failures = 0;
                    ++rt->generation;
                    transition(*rt, CameraState::Configured);
                    if (rt->desired.enabled)
                    {
                        if (rt->camera->start(*rt->hub).ok())
                            transition(*rt, CameraState::Streaming);
                    }
                }
                else
                {
                    ++rt->open_failures;
                    stopAndClose(*rt);
                    if (rt->open_failures >= cfg_.max_open_failures)
                        transition(*rt, CameraState::Faulted, st.message);
                    else
                    {
                        rt->backoff = std::min(rt->backoff * 2, cfg_.reconnect_max);
                        if (rt->backoff == std::chrono::milliseconds(0))
                            rt->backoff = cfg_.reconnect_initial;
                        rt->next_reconnect_ns = now_ns + static_cast<uint64_t>(rt->backoff.count()) * 1000000ULL;
                    }
                }
            }
            else if (rt->state == CameraState::NotFound || rt->state == CameraState::Degraded || rt->state == CameraState::Configured)
            {
                reconcile(*rt, now_ns, present);
            }
            else if (rt->state == CameraState::Streaming)
            {
                syncPipelines(*rt); // 懒加载卸载后重新挂载 / 配置变化
            }
            // Faulted：等用户 reset；Disabled：不动
        }
    }

    void CameraManager::clockTick(uint64_t now_ns)
    {
        for (auto &[sn, rt] : runtimes_)
            if (rt->camera && rt->camera->isOpen())
                rt->camera->onClockTick(now_ns);
    }

    void CameraManager::shutdown()
    {
        for (auto &[sn, rt] : runtimes_)
            stopAndClose(*rt);
        runtimes_.clear();
    }

    std::vector<CameraRuntimeStats> CameraManager::snapshot() const
    {
        std::vector<CameraRuntimeStats> out;
        out.reserve(runtimes_.size());
        for (const auto &[sn, rt] : runtimes_)
        {
            CameraRuntimeStats s;
            s.state = rt->state;
            s.last_error = rt->last_error;
            s.open_failures = rt->open_failures;
            s.generation = rt->generation;
            if (rt->camera)
            {
                s.camera = rt->camera->stats();
                s.clock = rt->camera->clockInfo();
            }
            if (rt->hub)
                s.hub = rt->hub->stats();
            for (const auto &slot : rt->pipelines)
            {
                PipelineRuntimeStats ps;
                ps.name = slot.desired.name;
                ps.type = slot.desired.type;
                ps.state = slot.runner ? slot.runner->state() : PipelineState::Unloaded;
                ps.want_unload = slot.runner && slot.runner->wantUnload();
                if (slot.pipeline)
                    ps.stats = slot.pipeline->stats();
                s.pipelines.push_back(std::move(ps));
            }
            out.push_back(std::move(s));
        }
        return out;
    }

    CameraState CameraManager::stateOf(const std::string &sn) const
    {
        auto it = runtimes_.find(sn);
        return it == runtimes_.end() ? CameraState::NotFound : it->second->state;
    }

    bool CameraManager::has(const std::string &sn) const { return runtimes_.count(sn) != 0; }
} // namespace pv::core
