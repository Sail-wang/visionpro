// 无 SDK 构建的驱动桩：任何 vendor 都返回"不可用"
#include "camera_loader.h"

namespace pv::core
{
    DriverBackend loadDriverBackend(const std::string &vendor, Status *status)
    {
        DriverBackend b;
        b.vendor = vendor;
        if (status) *status = Status::error(1, "built without camera driver support: " + vendor);
        return b;
    }
} // namespace pv::core
