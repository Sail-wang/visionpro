// Calibration 管线：合成 ChArUco 板经已知内参投影 → 自动采图 → calibrateCamera → 内参回收
#include "core/pipelines/calibration/calibration_pipeline.h"

#include <cmath>
#include <memory>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_board.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <gtest/gtest.h>

using namespace pv::core;
using namespace pv;

namespace
{
    constexpr int kW = 640, kH = 480;
    // 真实内参：f=520，主点在中心
    const cv::Mat kK = (cv::Mat_<double>(3, 3) << 520, 0, kW / 2.0, 0, 520, kH / 2.0, 0, 0, 1);

    cv::Mat renderBoard(int px_per_sq = 60)
    {
        cv::aruco::Dictionary dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_100);
        cv::aruco::CharucoBoard board(cv::Size(5, 7), 0.04f, 0.02f, dict);
        cv::Mat img;
        board.generateImage(cv::Size(5 * px_per_sq, 7 * px_per_sq), img, 0, 1);
        return img;
    }

    // 把板（z=0 平面，原点在左上角，5×7 个 0.04 m 方格）按 (rvec, tvec) 投影到 kW×kH 的图上
    cv::Mat warpBoard(const cv::Mat &board, const cv::Vec3d &rvec, const cv::Vec3d &tvec)
    {
        const double s = board.cols / (5.0 * 0.04); // px / m
        const double bw = board.cols / s, bh = board.rows / s;
        std::vector<cv::Point3d> corners = {{0, 0, 0}, {bw, 0, 0}, {bw, bh, 0}, {0, bh, 0}};
        std::vector<cv::Point2f> src = {{0, 0}, {(float)board.cols, 0}, {(float)board.cols, (float)board.rows}, {0, (float)board.rows}};
        std::vector<cv::Point2d> dst;
        cv::projectPoints(corners, cv::Mat(rvec).reshape(1, 3), cv::Mat(tvec).reshape(1, 3), kK, cv::noArray(), dst);
        std::vector<cv::Point2f> dstf(dst.begin(), dst.end());
        cv::Mat H = cv::getPerspectiveTransform(src, dstf);
        cv::Mat warped(kW, kH, CV_8UC1);
        cv::warpPerspective(board, warped, H, cv::Size(kW, kH), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(255));
        return warped;
    }

    FramePtr makeFrame(const cv::Mat &img, uint64_t seq)
    {
        FrameMeta m;
        m.seq = seq;
        m.width = m.step = static_cast<uint32_t>(img.cols);
        m.height = static_cast<uint32_t>(img.rows);
        m.size = static_cast<uint32_t>(img.total());
        m.encoding = PixelEncoding::Mono8;
        m.device_ts_ns = 1000 + seq;
        struct Lease : PixelLease
        {
            cv::Mat mat;
            explicit Lease(cv::Mat m) : mat(m) { data_ = mat.data; size_ = mat.total(); }
        };
        return pv::makeFrame(m, std::make_unique<Lease>(img));
    }

    struct Sink
    {
        std::vector<nlohmann::json> msgs;
        bool publishJson(const std::string &, const nlohmann::json &j)
        {
            msgs.push_back(j);
            return true;
        }
    };

    std::shared_ptr<CalibrationPipeline> makeCalib(PipelineContext &ctx, const std::shared_ptr<Sink> &sink)
    {
        registerCalibrationPipeline();
        std::shared_ptr<IPipeline> p = PipelineRegistry::instance().create("calibration");
        auto calib = std::dynamic_pointer_cast<CalibrationPipeline>(p);
        ctx.serial = "TESTCAM";
        ctx.publishJson = [sink](const std::string &k, const nlohmann::json &j) { return sink->publishJson(k, j); };
        return calib;
    }
} // namespace

TEST(CalibrationPipelineTest, RecoversIntrinsicsFromSyntheticBoard)
{
    PipelineContext ctx;
    auto sink = std::make_shared<Sink>();
    auto calib = makeCalib(ctx, sink);
    ASSERT_NE(calib, nullptr);
    PipelineSettings s;
    s.type = "calibration";
    s.name = "calib";
    s.config = {{"squares_x", 5}, {"squares_y", 7}, {"square_len_m", 0.04}, {"marker_len_m", 0.02},
                {"dictionary", "DICT_5X5_100"}, {"min_interval_ms", 0}, {"min_samples", 8}, {"max_samples", 20}, {"stall_s", 0}};
    ASSERT_TRUE(calib->configure(s, ctx).ok());

    cv::Mat board = renderBoard();
    calib->onFrame(*makeFrame(warpBoard(board, {0.1, 0.2, 0.0}, {-0.1, -0.1, 0.4}), 1));
    EXPECT_EQ(calib->status().state, CalibState::Idle);
    EXPECT_TRUE(sink->msgs.empty());

    ASSERT_TRUE(calib->start().ok());
    EXPECT_EQ(calib->status().state, CalibState::Warmup);
    for (int i = 0; i < 12; ++i)
        calib->onFrame(*makeFrame(warpBoard(board, {0.1, 0.2, 0.0}, {-0.1, -0.1, 0.4}), 10 + i));
    EXPECT_EQ(calib->status().state, CalibState::Capturing);

    // 多姿态采图：俯仰 / 偏航扫 5×5，位置扫 3×3
    int seq = 100;
    for (int py = -2; py <= 2 && calib->status().state == CalibState::Capturing; ++py)
        for (int yw = -2; yw <= 2 && calib->status().state == CalibState::Capturing; ++yw)
            for (int px = 0; px < 3 && calib->status().state == CalibState::Capturing; ++px)
            {
                const cv::Vec3d rvec(py * 15.0 * CV_PI / 180.0, yw * 15.0 * CV_PI / 180.0, 0);
                const cv::Vec3d tvec(-0.12 + px * 0.12, -0.08 + (px % 2) * 0.16, 0.45);
                calib->onFrame(*makeFrame(warpBoard(board, rvec, tvec), seq++));
            }
    // 停滞触发：覆盖度不再增长 → 再喂一帧即求解
    if (calib->status().state == CalibState::Capturing)
        calib->onFrame(*makeFrame(warpBoard(board, {0.05, -0.05, 0.0}, {0.0, 0.0, 0.5}), seq++));

    const CalibStatus st = calib->status();
    ASSERT_EQ(st.state, CalibState::Done) << st.message;
    ASSERT_FALSE(st.camera_info.is_null());
    EXPECT_NEAR(st.camera_info["fx"].get<double>(), 520.0, 520.0 * 0.03);
    EXPECT_NEAR(st.camera_info["fy"].get<double>(), 520.0, 520.0 * 0.03);
    EXPECT_NEAR(st.camera_info["cx"].get<double>(), kW / 2.0, 8.0);
    EXPECT_NEAR(st.camera_info["cy"].get<double>(), kH / 2.0, 8.0);
    EXPECT_LT(st.rms_px, 0.5);
    EXPECT_EQ(st.camera_info["model"].get<std::string>(), "pinhole_radtan");
    EXPECT_GE(st.frames, 8);
    EXPECT_FALSE(sink->msgs.empty());
}

TEST(CalibrationPipelineTest, CancelReturnsToIdle)
{
    PipelineContext ctx;
    auto sink = std::make_shared<Sink>();
    auto calib = makeCalib(ctx, sink);
    ASSERT_NE(calib, nullptr);
    PipelineSettings s;
    s.type = "calibration";
    s.name = "calib";
    ASSERT_TRUE(calib->configure(s, ctx).ok());
    ASSERT_TRUE(calib->start().ok());
    calib->cancel();
    EXPECT_EQ(calib->status().state, CalibState::Idle);
}
