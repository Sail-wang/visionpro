#pragma once
#ifndef PV_SLAM_MEASUREMENT_H
#define PV_SLAM_MEASUREMENT_H

// ============================================================
// 测量模型（30-slam.md §3）：SensorAdapter 解码 → Measurement → 入队。
//   适配器只做解码 + 入队；不做时间校正、不做融合。
// ============================================================

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include "libs/wire/wire.h"

namespace pv::slam
{
    enum class MeasurementKind : uint8_t
    {
        TagArray,
        Imu,
        Odom,
    };

    struct TagArrayObs
    {
        int64_t stamp_ns = 0;
        std::string serial;
        bool clock_valid = true;
        std::vector<wire::TagObservation> tags;
    };

    struct ImuSample
    {
        int64_t stamp_ns = 0;
        double ang_vel[3] = {0, 0, 0};
        double lin_acc[3] = {0, 0, 0};
    };

    struct OdomSample
    {
        int64_t stamp_ns = 0;
        double pose[7] = {0, 0, 0, 0, 0, 0, 1}; // x y z qx qy qz qw
        double twist[6] = {0, 0, 0, 0, 0, 0};
    };

    struct Measurement
    {
        MeasurementKind kind;
        int64_t arrival_ns = 0;
        std::variant<TagArrayObs, ImuSample, OdomSample> data;
    };

    inline Measurement makeTagArray(const std::string &serial, const wire::TagObservationArray &hdr,
                                    std::vector<wire::TagObservation> &&tags, int64_t arrival_ns)
    {
        TagArrayObs t;
        t.stamp_ns = hdr.stamp_ns;
        t.serial = serial;
        t.clock_valid = hdr.clock_valid != 0;
        t.tags = std::move(tags);
        return Measurement{MeasurementKind::TagArray, arrival_ns, std::move(t)};
    }
} // namespace pv::slam

#endif // PV_SLAM_MEASUREMENT_H
