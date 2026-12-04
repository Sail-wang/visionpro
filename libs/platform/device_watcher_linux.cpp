// Linux 热插拔：libudev netlink（需要 PV_WITH_UDEV）。未启用时返回 nullptr，调用方回退轮询。
#include "device_watcher.h"

#if !defined(_WIN32) && defined(PV_WITH_UDEV)
#include <libudev.h>
#include <atomic>
#include <thread>

namespace pv::platform
{
    namespace
    {
        class UdevWatcher final : public IDeviceWatcher
        {
        public:
            ~UdevWatcher() override { stop(); }
            bool start(Callback cb) override;
            void stop() override;
            std::string backend() const override { return "udev"; }

        private:
            struct udev *udev_ = nullptr;
            struct udev_monitor *mon_ = nullptr;
            int fd_ = -1;
            std::thread thread_;
            std::atomic<bool> running_{false};
            Callback callback_;
        };

        bool UdevWatcher::start(Callback cb)
        {
            if (running_.exchange(true))
                return true;
            callback_ = std::move(cb);
            udev_ = udev_new();
            if (!udev_)
            {
                running_.store(false);
                return false;
            }
            mon_ = udev_monitor_new_from_netlink(udev_, "udev");
            if (!mon_ || udev_monitor_filter_add_match_subsystem_devtype(mon_, "usb", nullptr) < 0 ||
                udev_monitor_enable_receiving(mon_) < 0)
            {
                stop();
                return false;
            }
            fd_ = udev_monitor_get_fd(mon_);
            thread_ = std::thread([this] {
                while (running_.load())
                {
                    fd_set set;
                    FD_ZERO(&set);
                    FD_SET(fd_, &set);
                    timeval tv{0, 200000};
                    const int r = select(fd_ + 1, &set, nullptr, nullptr, &tv);
                    if (r <= 0 || !running_.load())
                        continue;
                    struct udev_device *dev = udev_monitor_receive_device(mon_);
                    if (!dev)
                        continue;
                    const char *action = udev_device_get_action(dev);
                    if (action && callback_)
                    {
                        if (strcmp(action, "add") == 0)
                            callback_(DeviceEvent::Arrived);
                        else if (strcmp(action, "remove") == 0)
                            callback_(DeviceEvent::Removed);
                    }
                    udev_device_unref(dev);
                }
            });
            return true;
        }

        void UdevWatcher::stop()
        {
            if (!running_.exchange(false))
                return;
            if (thread_.joinable())
                thread_.join();
            if (mon_)
            {
                udev_monitor_unref(mon_);
                mon_ = nullptr;
            }
            if (udev_)
            {
                udev_unref(udev_);
                udev_ = nullptr;
            }
        }
    } // namespace

    std::unique_ptr<IDeviceWatcher> makeLinuxUdevWatcher() { return std::make_unique<UdevWatcher>(); }
} // namespace pv::platform

#elif !defined(_WIN32)

namespace pv::platform
{
    std::unique_ptr<IDeviceWatcher> makeLinuxUdevWatcher() { return nullptr; }
} // namespace pv::platform

#else

namespace pv::platform
{
    std::unique_ptr<IDeviceWatcher> makeLinuxUdevWatcher() { return nullptr; }
} // namespace pv::platform

#endif
