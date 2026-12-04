#pragma once
#ifndef PV_DEVICE_WATCHER_H
#define PV_DEVICE_WATCHER_H

// 热插拔监听：IDeviceWatcher 接口 + 平台实现 + 轮询回退。
// 监听线程只做一件事：回调 onEvent()；调用方应只投递"触发枚举"事件，不在回调里做重活。

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>

namespace pv::platform
{
    enum class DeviceEvent
    {
        Arrived,
        Removed,
        Query,
    };

    class IDeviceWatcher
    {
    public:
        using Callback = std::function<void(DeviceEvent)>;
        virtual ~IDeviceWatcher() = default;
        virtual bool start(Callback cb) = 0;
        virtual void stop() = 0;
        virtual std::string backend() const = 0;
    };

    // Windows: CM_Register_Notification（cfgmgr32），过滤 USB 设备接口；失败返回 nullptr
    std::unique_ptr<IDeviceWatcher> makeWindowsUsbWatcher();

    // Linux: udev netlink；未启用 libudev 时返回 nullptr
    std::unique_ptr<IDeviceWatcher> makeLinuxUdevWatcher();

    // 轮询：每 interval_ms 投递一次 Query；始终可用
    std::unique_ptr<IDeviceWatcher> makePollingWatcher(std::chrono::milliseconds interval);

    // 按可用性选择：平台监听 → 轮询回退。platform = "auto" | "poll"
    std::unique_ptr<IDeviceWatcher> makeDeviceWatcher(const std::string &platform = "auto",
                                                      std::chrono::milliseconds interval = std::chrono::milliseconds(500));

    // 仅轮询实现，供测试
    class PollingWatcher final : public IDeviceWatcher
    {
    public:
        explicit PollingWatcher(std::chrono::milliseconds interval) : interval_(interval) {}
        bool start(Callback cb) override;
        void stop() override;
        std::string backend() const override { return "polling"; }

    private:
        std::chrono::milliseconds interval_;
        std::thread thread_;
        std::atomic<bool> running_{false};
    };
} // namespace pv::platform

#endif // PV_DEVICE_WATCHER_H
