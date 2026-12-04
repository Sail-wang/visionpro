#pragma once
#ifndef PV_CORE_APP_H
#define PV_CORE_APP_H

// ============================================================
// 视觉核心进程：启动编排、控制线程、发现监听、遥测、健康、Zenoh 桥接。
//
// 启动顺序（10-vision-core §2）：
//   1. 解析命令行
//   2. 打开 Zenoh（失败 3 次 → standalone 模式：不连后端，只取流）
//   3. 打开 MVS 运行时；首次枚举（失败不致命）
//   4. 拉取期望状态：query pv/server/config/desired（超时 2 s）→ 失败读本地缓存
//   5. 对账
//   6. 起控制线程、发现监听、遥测线程、健康线程 → 主循环
// 退出严格反向：停控制 → 停管线 → 停取流（等在途帧归还）→ 关设备 → 关 session。
// ============================================================

#include <atomic>
#include <memory>
#include <thread>

#include "core/app/config.h"
#include "core/camera/camera_loader.h"
#include "core/camera/camera_manager.h"
#include "core/control/control_thread.h"
#include "core/discovery/device_registry.h"
#include "core/telemetry/telemetry.h"
#include "libs/platform/device_watcher.h"
#include "libs/zenoh_io/zenoh_io.h"

namespace pv::core
{
    class CoreApp
    {
    public:
        explicit CoreApp(CoreOptions options);
        ~CoreApp();

        int run(); // 阻塞直到信号 / --seconds 到期；返回退出码

    private:
        Status openZenoh();
        Status openCameras();
        Status pullDesired();
        void cacheDesired(const DesiredState &d) const;
        bool loadCachedDesired(DesiredState &d) const;

        // 枚举（只在控制线程调用）
        std::vector<DeviceInfo> enumerate();
        void applyDesired(const DesiredState &d);
        CommandResult onCommand(const std::string &op, const nlohmann::json &args);
        PipelineContext makePipelineContext(const std::string &sn, const std::string &alias);
        zenoh_io::Publisher &publisherFor(const std::string &key, PublishQos qos);
        void logLine(const std::string &level, const std::string &msg);
        void fillTelemetryInput(TelemetryInput &in, uint64_t now_ns) const;
        void onTick();
        void publishState(bool force = false);
        void publishDiscovery(const std::vector<DiscoveryEvent> &events);

        CoreOptions opt_;
        DesiredState desired_;
        DeviceRegistry registry_;
        std::unique_ptr<CameraManager> cameras_;
        DriverBackend driver_; // 可为空（无 SDK / 非海康）
        zenoh_io::Session zenoh_;
        std::unique_ptr<zenoh_io::Publisher> state_pub_;
        std::unique_ptr<zenoh_io::Publisher> discovery_pub_;
        std::unique_ptr<zenoh_io::Queryable> ctrl_queryable_;
        std::unique_ptr<zenoh_io::Subscriber> desired_sub_;
        std::unordered_map<std::string, std::unique_ptr<zenoh_io::Publisher>> topic_pubs_; // 管线发布者缓存
        std::atomic<bool> shutdown_flag_{false};
        std::unique_ptr<platform::IDeviceWatcher> watcher_;
        std::unique_ptr<ControlThread> control_;
        std::thread clock_thread_;
        Telemetry telemetry_;
        std::unique_ptr<IPtpMonitor> ptp_;
        std::string host_id_;
        std::string zenoh_state_ = "disconnected";
        std::atomic<bool> running_{false};
        std::atomic<uint64_t> last_state_ns_{0};
        uint64_t start_ns_ = 0;
        bool standalone_ = false;
    };
} // namespace pv::core

#endif // PV_CORE_APP_H
