#include "device_watcher.h"

namespace pv::platform
{
    bool PollingWatcher::start(Callback cb)
    {
        if (running_.exchange(true))
            return true;
        thread_ = std::thread([this, cb] {
            while (running_.load())
            {
                for (int waited = 0; waited < interval_.count() && running_.load(); waited += 50)
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                if (running_.load())
                    cb(DeviceEvent::Query);
            }
        });
        return true;
    }

    void PollingWatcher::stop()
    {
        if (!running_.exchange(false))
            return;
        if (thread_.joinable())
            thread_.join();
    }

    std::unique_ptr<IDeviceWatcher> makePollingWatcher(std::chrono::milliseconds interval)
    {
        return std::make_unique<PollingWatcher>(interval);
    }

    std::unique_ptr<IDeviceWatcher> makeDeviceWatcher(const std::string &platform,
                                                      std::chrono::milliseconds interval)
    {
        if (platform == "poll")
            return makePollingWatcher(interval);
        if (auto w = makeWindowsUsbWatcher())
            return w;
        if (auto w = makeLinuxUdevWatcher())
            return w;
        return makePollingWatcher(interval);
    }
} // namespace pv::platform
