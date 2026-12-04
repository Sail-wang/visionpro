// Windows 热插拔：CM_Register_Notification，过滤 USB 设备接口 GUID，不需要窗口消息。
#include "device_watcher.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <cfgmgr32.h>
#include <initguid.h>
#include <usbioctl.h>
#include <dbt.h>

#include <atomic>

namespace pv::platform
{
    namespace
    {
        // USB 设备接口类 GUID_DEVINTERFACE_USB_DEVICE
        // {A5DCBF10-6530-11D2-901F-00C04FB951ED}
        constexpr GUID kUsbDeviceGuid = {0xa5dcbf10, 0x6530, 0x11d2, {0x90, 0x1f, 0x00, 0xc0, 0x4f, 0xb9, 0x51, 0xed}};

        class WindowsUsbWatcher final : public IDeviceWatcher
        {
        public:
            ~WindowsUsbWatcher() override { stop(); }
            bool start(Callback cb) override;
            void stop() override;
            std::string backend() const override { return "cm_notification"; }

        private:
            static DWORD WINAPI notificationCallback(HCMNOTIFICATION notify, PVOID context, CM_NOTIFY_ACTION action,
                                                     PCM_NOTIFY_EVENT_DATA data, DWORD size);

            HCMNOTIFICATION notify_ = nullptr;
            CM_NOTIFY_FILTER filter_{};
            std::atomic<bool> running_{false};
            Callback callback_;
        };

        DWORD WINAPI WindowsUsbWatcher::notificationCallback(HCMNOTIFICATION, PVOID context, CM_NOTIFY_ACTION action,
                                                            PCM_NOTIFY_EVENT_DATA, DWORD)
        {
            auto *self = reinterpret_cast<WindowsUsbWatcher *>(context);
            if (!self || !self->running_.load())
                return ERROR_SUCCESS;
            switch (action)
            {
            case CM_NOTIFY_ACTION_DEVICEINTERFACEARRIVAL:
                if (self->callback_)
                    self->callback_(DeviceEvent::Arrived);
                break;
            case CM_NOTIFY_ACTION_DEVICEINTERFACEREMOVAL:
                if (self->callback_)
                    self->callback_(DeviceEvent::Removed);
                break;
            default:
                if (self->callback_)
                    self->callback_(DeviceEvent::Query);
                break;
            }
            return ERROR_SUCCESS;
        }

        bool WindowsUsbWatcher::start(Callback cb)
        {
            if (running_.exchange(true))
                return true;
            callback_ = std::move(cb);

            filter_.cbSize = sizeof(filter_);
            filter_.Flags = 0;
            filter_.FilterType = CM_NOTIFY_FILTER_TYPE_DEVICEINTERFACE;
            filter_.u.DeviceInterface.ClassGuid = kUsbDeviceGuid;

            const CONFIGRET cr = CM_Register_Notification(&filter_, this, &WindowsUsbWatcher::notificationCallback, &notify_);
            if (cr != CR_SUCCESS)
            {
                running_.store(false);
                notify_ = nullptr;
                return false;
            }
            return true;
        }

        void WindowsUsbWatcher::stop()
        {
            if (!running_.exchange(false))
                return;
            if (notify_)
            {
                CM_Unregister_Notification(notify_);
                notify_ = nullptr;
            }
        }
    } // namespace

    std::unique_ptr<IDeviceWatcher> makeWindowsUsbWatcher()
    {
        return std::make_unique<WindowsUsbWatcher>();
    }
} // namespace pv::platform

#else // !_WIN32

namespace pv::platform
{
    std::unique_ptr<IDeviceWatcher> makeWindowsUsbWatcher() { return nullptr; }
} // namespace pv::platform

#endif
