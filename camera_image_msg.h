#pragma once
#include <stdint.h>

// ROS2 sensor_msgs/Image compatible binary layout (no padding)
#pragma pack(push, 1)
struct CameraImageMsg
{
    int32_t  stamp_sec;       // nHostTimeStamp / 1'000'000
    uint32_t stamp_nanosec;   // (nHostTimeStamp % 1'000'000) * 1000
    char     frame_id[32];    // null-terminated, fixed 32 bytes
    uint32_t height;
    uint32_t width;
    char     encoding[16];    // "mono8", "rgb8", "bgr8", "bayer_rggb8", etc.
    uint8_t  is_bigendian;    // 0 (little-endian)
    uint32_t step;            // bytes per row = nFrameLen / height
    uint32_t data_len;        // pixel data bytes following this header
};
// Header is 73 bytes; followed by data_len bytes of raw pixel data
#pragma pack(pop)
