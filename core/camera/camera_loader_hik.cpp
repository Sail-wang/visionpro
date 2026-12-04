// 海康驱动后端：枚举（控制线程）+ 工厂 + 原生打开器（用最近一次枚举的 SDK 指针）
#include "camera_loader.h"

#include <unordered_map>

#include "camera/hik/hik_camera.hpp"

namespace pv::core
{
    namespace
    {
        struct HikState
        {
            std::shared_ptr<hik::MvsRuntime> runtime;
            std::unordered_map<std::string, const MV_CC_DEVICE_INFO *> last_enum; // 只在控制线程有效
            std::vector<DeviceInfo> last_infos;
        };
    } // namespace

    DriverBackend loadDriverBackend(const std::string &vendor, Status *status)
    {
        DriverBackend b;
        b.vendor = vendor;
        if (vendor != "hik")
        {
            if (status) *status = Status::error(1, "unknown vendor: " + vendor);
            return b;
        }
        auto runtime = hik::MvsRuntime::acquire();
        if (!runtime)
        {
            if (status) *status = Status::error(1, "MV_CC_Initialize failed (MVS SDK not installed?)");
            return b;
        }
        auto state = std::make_shared<HikState>();
        state->runtime = runtime;
        b.runtime = std::static_pointer_cast<void>(state);

        b.enumerate = [](DriverRuntime &rt, uint64_t now_ns) -> std::vector<DeviceInfo> {
            auto st = std::static_pointer_cast<HikState>(rt);
            // MV_CC_EnumDevices 只在这里（控制线程）调用；立刻深拷贝
            const hik::DeviceList list;
            st->last_enum.clear();
            st->last_infos = list.toDeviceInfos(now_ns);
            // 重新按 SN 找 SDK 指针：toDeviceInfos 丢弃了指针，这里再扫一次
            for (unsigned i = 0; i < list.count(); ++i)
            {
                const auto *info = list.at(i);
                if (info)
                    st->last_enum[hik::DeviceList::SerialOf(info)] = info;
            }
            return st->last_infos;
        };

        b.factory = [](const std::string &v, const std::string &sn) -> CameraPtr {
            if (v != "hik")
                return nullptr;
            return std::make_shared<hik::HikCamera>(sn, hik::HikCamera::Options{8});
        };

        b.native_opener = [state](ICamera &cam, const std::string &sn, const CameraSettings &settings) -> Status {
            auto *hik_cam = dynamic_cast<hik::HikCamera *>(&cam);
            if (!hik_cam)
                return Status::error(1, "not a hik camera");
            auto it = state->last_enum.find(sn);
            if (it == state->last_enum.end())
                return Status::error(1, "device not in last enumeration: " + sn);
            return hik_cam->openNative(it->second, settings);
        };
        if (status) *status = Status::Ok();
        return b;
    }
} // namespace pv::core
