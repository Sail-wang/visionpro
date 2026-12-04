#pragma once
#ifndef PV_APRILTAG_PIPELINE_H
#define PV_APRILTAG_PIPELINE_H

// ============================================================
// AprilTag 管线：每帧检测 → IPPE_SQUARE 位姿 → 协方差 → TagObservationArray → pv/cameras/{sn}/tags。
//
//   * 每帧一条消息（0 个 tag 也发，publish_empty 可配），SLAM 据此知道"这帧看过了"。
//   * 位姿在 OpenCV 光学系（x 右、y 下、z 朝前）；apriltag 官方约定差 diag(1,-1,-1)，
//     在这里统一转换，SLAM 不需要知道用的哪个库。
//   * 门控：hamming > max_hamming 丢；err2/err1 > 0.2（平面二义性）丢；decision_margin 低于阈值丢。
//   * 协方差：Σ = σ_px² · (JᵀJ)⁻¹，σ_px = max(重投影 RMS, covariance_floor_px)。
// ============================================================

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "core/pipeline/pipeline.h"
#include "core/pipelines/apriltag/tag_detector.h"
#include "libs/wire/wire.h"

namespace pv::core
{
    class AprilTagPipeline final : public IPipeline
    {
    public:
        AprilTagPipeline();
        ~AprilTagPipeline() override;

        Status configure(const PipelineSettings &s, PipelineContext &ctx) override;
        void onFrame(const Frame &frame) override;
        void flush() override {}
        PipelineStats stats() const override;

    private:
        void toGray(const Frame &frame);
        bool solvePose(const TagDetection &det, wire::TagObservation &out, const cv::Mat &K, const cv::Mat &dist);

        PipelineContext ctx_;
        struct Config
        {
            std::string family = "tag36h11";
            double tag_size_m = 0.1651;
            std::string detector = "apriltag3";
            int max_hamming = 0;
            double min_decision_margin = 30.0;
            double max_reprojection_px = 2.0;
            double covariance_floor_px = 0.5;
            bool publish_empty = true;
            int quad_decimate = 3;
            int nthreads = 1;
            std::vector<int> allowlist;
        } cfg_;
        std::string key_;
        std::string key_info_;
        std::unique_ptr<ITagDetector> detector_;
        cv::Mat gray_;
        cv::Mat K_, dist_;
        bool intrinsics_valid_ = false;
        std::vector<TagDetection> detections_;
        std::vector<wire::TagObservation> observations_;
        std::vector<uint8_t> payload_;
        cv::Mat object_points_; // 4x3 tag 角点（±s/2）
        uint64_t seq_ = 0;

        mutable std::mutex stats_mtx_;
        PipelineStats stats_;
        double latency_ema_ = 0, fps_ema_ = 0;
        std::chrono::steady_clock::time_point last_frame_time_{};
        uint64_t skipped_ = 0;
    };

    void registerAprilTagPipeline();
} // namespace pv::core

#endif // PV_APRILTAG_PIPELINE_H
