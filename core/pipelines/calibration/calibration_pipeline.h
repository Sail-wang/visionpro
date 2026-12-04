#pragma once
#ifndef PV_CALIBRATION_PIPELINE_H
#define PV_CALIBRATION_PIPELINE_H

// ============================================================
// Calibration 管线（20-pipelines.md §4）：ChArUco 内参标定，只输出内参，外参归 SLAM。
//
//   状态机：Idle → Warmup(丢 10 帧) → Capturing → Solving → Done | Failed
//           任何状态 calib_cancel → Idle
//   采图条件（全部满足才收）：板完整在画面内（角点距边 > margin_px）、与上一样本 ≥ min_interval_ms、
//     姿态 5×5 分箱（每箱 ≤ 2）、位置 3×3 分箱（每箱 ≤ 4）；最多 max_samples，最少 min_samples 才能求解。
//   求解：cv::calibrateCamera + CV_ELLIPSOIDAL_K（广角更稳）；RMS > max_rms_px → 回到 Capturing 并提示。
//   结果：JSON camera_info 发布到 pv/cameras/{sn}/calib，并由 calib_status / calib_result 查询返回；
//     server 负责写配置并回填 desired.intrinsics，core 不写配置。
//   画面：标定期间把角点 / 板轴 / 分箱热区画到 BGRA 叠加层，交给 PreviewPipeline::injectOverlay
//     （硬件编码器是稀缺资源，标定不自己开编码器）。
// ============================================================

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "core/pipeline/pipeline.h"

namespace pv::core
{
    void registerCalibrationPipeline();

    enum class CalibState
    {
        Idle,
        Warmup,
        Capturing,
        Solving,
        Done,
        Failed,
    };

    const char *toString(CalibState s);

    // 标定进度 / 结果（给前端画热力图与提示）
    struct CalibStatus
    {
        CalibState state = CalibState::Idle;
        int frames = 0;          // 已收样本
        int min_frames = 15;
        int max_frames = 40;
        int pose_bins = 0;       // 已填充姿态箱数（共 25）
        int pos_bins = 0;        // 已填充位置箱数（共 9）
        double rms_px = 0.0;     // 求解后有效
        std::string message;     // 提示 / 错误
        nlohmann::json camera_info; // 求解成功后的内参（null = 无）
    };

    class CalibrationPipeline final : public IPipeline
    {
    public:
        CalibrationPipeline();
        ~CalibrationPipeline() override;

        Status configure(const PipelineSettings &s, PipelineContext &ctx) override;
        void onFrame(const Frame &frame) override;
        void flush() override {}
        PipelineStats stats() const override;

        // 控制面（ControlThread 线程调用）
        Status start();
        void cancel();
        CalibStatus status() const;

        // Preview 管线弱引用：叠加层注入目标；preview 未挂载时为空（标定照常，只是没画面）
        void setPreview(const std::shared_ptr<IPipeline> &preview, int dst_w, int dst_h);

    private:
        struct Sample
        {
            std::vector<cv::Point2f> img;
            std::vector<cv::Point3f> obj;
            int pose_bin = -1;
            int pos_bin = -1;
        };

        void toGray(const Frame &frame);
        bool detectBoard(std::vector<cv::Point2f> &corners, std::vector<int> &ids, cv::Vec3d &rvec, cv::Vec3d &tvec,
                         bool &fully_visible);
        bool acceptSample(const std::vector<cv::Point2f> &corners, const cv::Vec3d &rvec, const cv::Vec3d &tvec,
                          bool fully_visible, int &pose_bin, int &pos_bin);
        void solve();
        void drawOverlay(const std::vector<cv::Point2f> &corners, const cv::Vec3d &rvec, const cv::Vec3d &tvec,
                         bool accepted);
        int poseBinsFilled() const;
        void publishStatus();

        PipelineContext ctx_;
        struct Config
        {
            int squares_x = 5;
            int squares_y = 7;
            double square_len_m = 0.04;
            double marker_len_m = 0.02;
            std::string dictionary = "DICT_5X5_100";
            int min_samples = 15;
            int max_samples = 40;
            int warmup_frames = 10;
            double min_interval_ms = 300;
            double margin_px = 20;
            int pose_bins_n = 5;   // 俯仰 × 偏航
            int pose_per_bin = 2;
            int pos_bins_n = 3;    // 画面 3×3
            int pos_per_bin = 4;
            double max_rms_px = 0.5;
            int stall_bins = 12;      // 覆盖度（姿态箱 + 位置箱）达到此值后开始观察停滞
            double stall_s = 2.0;     // 连续多少秒没有新样本 → 求解
            int blur_min_var = 0;  // Laplacian 方差阈值，0 = 不检查
        } cfg_;

        std::string key_;
        std::vector<cv::Point3f> object_points_;
        struct Impl;
        std::unique_ptr<Impl> impl_; // ArucoDetector / CharucoDetector（pimpl，避免头文件拖 opencv objdetect）

        // 状态（control 线程写、pipeline 线程读；status() 由两者读）
        mutable std::mutex mtx_;
        CalibState state_ = CalibState::Idle;
        std::string message_;
        int warmup_left_ = 0;
        std::vector<Sample> samples_;
        std::vector<int> pose_bin_count_;
        std::vector<int> pos_bin_count_;
        double rms_ = 0.0;
        nlohmann::json camera_info_;
        std::chrono::steady_clock::time_point last_sample_time_{};
        std::chrono::steady_clock::time_point last_accept_time_{};
        std::string model_ = "pinhole_radtan";

        // overlay 目标
        std::shared_ptr<IPipeline> preview_;
        int preview_w_ = 0, preview_h_ = 0;

        cv::Mat gray_;
        std::vector<uint8_t> overlay_;
        cv::Mat overlay_mat_;
        bool overlay_dirty_ = false;

        // 最近一帧的板检测结果（只给 overlay 用）
        std::vector<cv::Point2f> last_corners_;
        std::vector<int> last_ids_;
        cv::Vec3d last_rvec_{0, 0, 0}, last_tvec_{0, 0, 0};
        bool last_visible_ = false;
        bool last_accepted_ = false;

        mutable std::mutex stats_mtx_;
        PipelineStats stats_;
        double latency_ema_ = 0, fps_ema_ = 0;
        std::chrono::steady_clock::time_point last_frame_time_{};
        uint64_t skipped_ = 0;
    };
} // namespace pv::core

#endif // PV_CALIBRATION_PIPELINE_H
