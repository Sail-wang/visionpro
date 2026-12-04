#include "icamera.h"

namespace pv::core
{
    const char *toString(CameraState s)
    {
        switch (s)
        {
        case CameraState::Disabled: return "Disabled";
        case CameraState::NotFound: return "NotFound";
        case CameraState::Opening: return "Opening";
        case CameraState::Configured: return "Configured";
        case CameraState::Streaming: return "Streaming";
        case CameraState::Degraded: return "Degraded";
        case CameraState::Reconnecting: return "Reconnecting";
        case CameraState::Faulted: return "Faulted";
        }
        return "?";
    }

    bool CameraSettings::operator==(const CameraSettings &o) const
    {
        return pixel_format == o.pixel_format && width == o.width && height == o.height && fps == o.fps &&
               exposure_us == o.exposure_us && gain_db == o.gain_db;
    }

    bool CameraSettings::empty() const
    {
        return !pixel_format && !width && !height && !fps && !exposure_us && !gain_db;
    }
} // namespace pv::core
