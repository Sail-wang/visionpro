#pragma once
#ifndef PV_TAG_DETECTOR_H
#define PV_TAG_DETECTOR_H

// ============================================================
// 标签检测抽象：apriltag3（默认，有 decision_margin/hamming）与 opencv_aruco（备选）共用接口。
// 位姿解算统一在 AprilTagPipeline 里做（IPPE_SQUARE + 平面二义性门控）。
// 坐标约定：角点固定 TL→TR→BR→BL；位姿输出 OpenCV 光学系（x 右、y 下、z 朝前）。
// ============================================================

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "core/common/status.h"

namespace pv::core
{
    struct TagDetection
    {
        int32_t id = -1;
        float corners[8] = {0}; // TL,TR,BR,BL 的 (u,v)
        float decision_margin = 0; // apriltag3 提供；opencv_aruco 填 0
        int32_t hamming = 0;
        uint8_t family = 0; // 0=36h11 1=25h9 2=16h5
    };

    struct TagDetectorConfig
    {
        std::string family = "tag36h11";
        int max_hamming = 0;
        double min_decision_margin = 30.0;
        int quad_decimate = 3;     // apriltag3: 1/2/3/4
        int quad_sigma = 0;
        int nthreads = 1;          // 管线线程并行，不让库内部再开池
    };

    class ITagDetector
    {
    public:
        virtual ~ITagDetector() = default;
        virtual Status open(const TagDetectorConfig &cfg) = 0;
        // 输入灰度图（单通道 8 位），输出检测（未做位姿）
        virtual void detect(const cv::Mat &gray, std::vector<TagDetection> &out) = 0;
        virtual std::string backendName() const = 0;
    };

    // 工厂：detector = "apriltag3" | "opencv_aruco"
    std::unique_ptr<ITagDetector> makeTagDetector(const std::string &detector);

    uint8_t familyCode(const std::string &name); // "tag36h11" → 0
} // namespace pv::core

#endif // PV_TAG_DETECTOR_H
