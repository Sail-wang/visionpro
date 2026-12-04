#pragma once
#ifndef PV_CAMERA_MANAGER_H
#define PV_CAMERA_MANAGER_H

// ============================================================
// CameraManager：期望状态 → 相机运行时（状态机 + 幂等对账 + 重连）。
//
// 所有状态变更只在控制线程执行；SDK 异常回调、热插拔监听都只投递事件。
//
// 状态机（10-vision-core §5.1）：
//   Disabled ─enable─► NotFound ─present─► Opening ─ok─► Configured ─start─► Streaming
//   断线 → Reconnecting（每 tick 重新枚举按 SN 找到后 open）；失败 5 次 → Faulted
//   打开失败 → Degraded（可重试）
//
// 驱动无关：ICamera 由 DriverFactory 按 vendor 创建；枚举由 caller 通过 presentDevices() 注入
// （控制线程把 DeviceList::toDeviceInfos() 的结果交给这里），海康的 openNative 由
// NativeOpener 回调桥接（SDK 指针不进本模块）。
// ============================================================

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "core/camera/icamera.h"
#include "core/common/status.h"
#include "core/discovery/device_registry.h"
#include "core/pipeline/pipeline.h"
#include "libs/protocol/frame_hub.h"

namespace pv::core
{
    // 一台相机的期望状态（来自 server 下发的配置，已校验）
    // 一条管线的期望状态（desired 里的 pipelines[i]）
    struct PipelineDesiredRuntime
    {
        std::string type;
        std::string name;
        nlohmann::json config = nlohmann::json::object();
    };
    struct CameraDesired
    {
        std::string serial;
        std::string alias;
        std::string vendor = "hik";
        bool enabled = true;
        CameraSettings settings;
        unsigned hub_slots = 4;
        unsigned buffers = 8;
        std::vector<PipelineDesiredRuntime> pipelines; // 管线列表（按 type/name/config）
    };

    struct PipelineRuntimeStats
    {
        std::string name;
        std::string type;
        PipelineState state = PipelineState::Unloaded;
        PipelineStats stats;
        bool want_unload = false;
    };

    struct CameraRuntimeStats
    {
        CameraState state = CameraState::Disabled;
        std::string last_error;
        int open_failures = 0;
        uint64_t generation = 0; // 每次 stop→close→open→start 递增
        CameraStats camera;
        ClockInfo clock;
        HubStats hub;
        std::vector<PipelineRuntimeStats> pipelines;
    };


    // 创建相机实例（按 vendor）
    using DriverFactory = std::function<CameraPtr(const std::string &vendor, const std::string &serial)>;
    // 为某台相机创建 PipelineContext（CoreApp 注入发布 / 日志 / 订阅者计数能力）
    using PipelineContextFactory = std::function<PipelineContext(const std::string &sn, const std::string &alias)>;
    // 海康专用：用枚举得到的 SDK 指针打开（控制线程调用；指针只在调用内有效）
    using NativeOpener = std::function<Status(ICamera &cam, const std::string &sn, const CameraSettings &)>;

    struct CameraManagerConfig
    {
        int max_open_failures = 5; // 连续失败 → Faulted
        std::chrono::milliseconds reconnect_initial{200};
        std::chrono::milliseconds reconnect_max{2000};
        std::chrono::milliseconds open_cooldown{500}; // 同一 SN 两次 open 的最小间隔
        std::chrono::milliseconds in_flight_warn{1000}; // in_flight 超预算持续 → 事件
    };

    class CameraManager
    {
    public:
        CameraManager(DeviceRegistry &registry, DriverFactory factory, CameraManagerConfig cfg = {});
        ~CameraManager();

        CameraManager(const CameraManager &) = delete;
        CameraManager &operator=(const CameraManager &) = delete;

        // ---- 控制线程 ----

        // 全量设置期望状态并立即对账（幂等）。返回被拒绝的相机（open 失败等）列表
        std::vector<std::string> setDesired(std::vector<CameraDesired> desired);
        const std::vector<CameraDesired> &desired() const { return desired_; }

        // 设置海康原生打开器（可选；没有则 hik 相机 open 会失败并进 Degraded）
        void setNativeOpener(NativeOpener opener) { native_opener_ = std::move(opener); }
        // 注入 PipelineContext 工厂（没有则管线不启动）
        void setPipelineContextFactory(PipelineContextFactory f) { pipeline_ctx_factory_ = std::move(f); }
        // 全局停止标志（传给每个 Runner）
        void setShutdownFlag(std::atomic<bool> *flag) { shutdown_flag_ = flag; }
        // 取某相机某条管线的实例（标定 overlay 注入用；找不到返回 nullptr）
        std::shared_ptr<IPipeline> pipelineInstance(const std::string &sn, const std::string &name) const;

        // 事件：断线（来自 SDK 异常回调，任意线程）→ 只入队，下次 tick 处理
        void notifyDisconnect(const std::string &sn);
        // 事件：发现变化（控制线程在 registry.update() 之后调用）→ 触发对账
        void notifyDiscovery();

        // 周期 tick（控制线程，建议 200 ms）：处理断线队列、重连子状态、看门狗、遥测
        void tick(uint64_t now_ns);

        // 时钟线程每秒调用：对每台打开的相机推进时钟（漂移拟合 / 锁存降级）
        void clockTick(uint64_t now_ns);

        // 用户命令：Faulted → Opening，重置退避
        void resetCamera(const std::string &sn);

        // 停止所有相机（退出前调用；严格顺序：停管线由 caller 先做）
        void shutdown();

        // ---- 任意线程（快照）----
        std::vector<CameraRuntimeStats> snapshot() const;
        CameraState stateOf(const std::string &sn) const;
        bool has(const std::string &sn) const;

    private:
        struct Runtime
        {
            CameraDesired desired;
            CameraPtr camera;
            std::unique_ptr<FrameHub> hub;
            struct PipelineSlot
            {
                PipelineDesiredRuntime desired;
                std::shared_ptr<IPipeline> pipeline;
                std::unique_ptr<PipelineRunner> runner;
            };
            std::vector<PipelineSlot> pipelines;
            CameraState state = CameraState::NotFound;
            std::string last_error;
            int open_failures = 0;
            uint64_t generation = 0;
            uint64_t last_open_ns = 0;
            uint64_t next_reconnect_ns = 0;
            std::chrono::milliseconds backoff{0};
            bool disconnect_flag = false;
        };

        void reconcile(Runtime &rt, uint64_t now_ns, const std::vector<DeviceInfo> &present);
        Status openCamera(Runtime &rt, const DeviceInfo &info, uint64_t now_ns);
        void stopAndClose(Runtime &rt);
        void transition(Runtime &rt, CameraState s, const std::string &err = {});
        void syncPipelines(Runtime &rt);
        void stopPipelines(Runtime &rt);

        DeviceRegistry &registry_;
        DriverFactory factory_;
        NativeOpener native_opener_;
        PipelineContextFactory pipeline_ctx_factory_;
        std::atomic<bool> *shutdown_flag_ = nullptr;
        CameraManagerConfig cfg_;
        std::vector<CameraDesired> desired_;
        std::unordered_map<std::string, std::unique_ptr<Runtime>> runtimes_;
        std::vector<std::string> disconnect_queue_;
        bool discovery_dirty_ = true;
        mutable std::shared_mutex mtx_; // 保护 runtimes_ 的 snapshot 读
    };
} // namespace pv::core

#endif // PV_CAMERA_MANAGER_H
