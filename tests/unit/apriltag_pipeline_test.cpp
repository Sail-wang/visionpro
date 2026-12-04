// AprilTag 管线：合成 tag 图检测 + 位姿解算 + POD 发布
#include "core/pipelines/apriltag/apriltag_pipeline.h"

#include <cmath>
#include <cstdio>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <gtest/gtest.h>

using namespace pv::core;
using namespace pv;

namespace
{
    // 用 OpenCV 生成一张 tag36h11 id=0 的图（8x8 cells：6 数据 + 1 黑边）
    FramePtr makeTagFrame(uint64_t seq, int px = 480, int cell = 50)
    {
        cv::Mat img(px, px, CV_8UC1, cv::Scalar(255));
        cv::aruco::Dictionary dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
        cv::Mat tag;
        // sidePixels = 8*cell → 8x8 cells（含 1 cell 黑边），borderBits=1
        dict.generateImageMarker(0, 8 * cell, tag, 1);
        tag.copyTo(img(cv::Rect((px - tag.cols) / 2, (px - tag.rows) / 2, tag.cols, tag.rows)));
        // 排查用：把合成图写到临时目录（opencv imgcodecs 未链接，改用 PGM 手写）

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
        return makeFrame(m, std::make_unique<Lease>(img));
    }

    struct Sink
    {
        std::vector<std::vector<uint8_t>> payloads;
        bool publish(const std::string &, const uint8_t *d, size_t n, PublishQos)
        {
            payloads.emplace_back(d, d + n);
            return true;
        }
    };
} // namespace

TEST(AprilTagPipelineTest, DetectsSyntheticTag)
{
    registerAprilTagPipeline();
    auto p = PipelineRegistry::instance().create("apriltag");
    ASSERT_NE(p, nullptr);

    PipelineContext ctx;
    ctx.serial = "TESTCAM";
    auto sink = std::make_shared<Sink>();
    ctx.publish = [sink](const std::string &k, const uint8_t *d, size_t n, PublishQos q) { return sink->publish(k, d, n, q); };
    PipelineSettings s;
    s.type = "apriltag";
    s.name = "tags";
    s.config = {{"family", "tag36h11"}, {"tag_size_m", 0.1651}, {"detector", "apriltag3"}, {"quad_decimate", 1}};
    ASSERT_TRUE(p->configure(s, ctx).ok());

    p->onFrame(*makeTagFrame(1));
    ASSERT_EQ(sink->payloads.size(), 1u);
    wire::TagObservationArray hdr{};
    std::vector<wire::TagObservation> tags;
    std::string err;
    ASSERT_TRUE(wire::decodeTags(sink->payloads[0].data(), sink->payloads[0].size(), hdr, tags, &err)) << err;
    EXPECT_EQ(hdr.count, 1u);
    ASSERT_EQ(tags.size(), 1u);
    EXPECT_EQ(tags[0].tag_id, 0);
    EXPECT_GT(tags[0].decision_margin, 0.f);
    // 位姿：tag 正对相机，z 应为正且量级合理（tag 0.165 m，焦距 ≈ 0.9*480=432，8 cell = 400px ≈ tag 0.165 m → z ≈ 0.18 m）
    EXPECT_GT(tags[0].t[2], 0.05f);
    EXPECT_LT(tags[0].t[2], 1.0f);
    // 四元数应近似单位
    const float qn = std::sqrt(tags[0].q[0] * tags[0].q[0] + tags[0].q[1] * tags[0].q[1] + tags[0].q[2] * tags[0].q[2] +
                               tags[0].q[3] * tags[0].q[3]);
    EXPECT_NEAR(qn, 1.0f, 1e-3f);
    EXPECT_LT(tags[0].reprojection_px, 2.0f);
    EXPECT_EQ(hdr.serial[0], 'T');
    EXPECT_EQ(tags[0].family, 0u);
}

TEST(AprilTagPipelineTest, PublishesEmptyWhenNoTag)
{
    registerAprilTagPipeline();
    auto p = PipelineRegistry::instance().create("apriltag");
    PipelineContext ctx;
    ctx.serial = "TESTCAM";
    auto sink = std::make_shared<Sink>();
    ctx.publish = [sink](const std::string &k, const uint8_t *d, size_t n, PublishQos q) { return sink->publish(k, d, n, q); };
    PipelineSettings s;
    s.type = "apriltag";
    s.name = "tags";
    s.config = {{"quad_decimate", 1}, {"publish_empty", true}};
    ASSERT_TRUE(p->configure(s, ctx).ok());

    cv::Mat blank(480, 480, CV_8UC1, cv::Scalar(128));
    FrameMeta m;
    m.seq = 1;
    m.width = m.step = 480;
    m.height = 480;
    m.size = 480 * 480;
    m.encoding = PixelEncoding::Mono8;
    struct Lease : PixelLease
    {
        cv::Mat mat;
        explicit Lease(cv::Mat mm) : mat(mm) { data_ = mat.data; size_ = mat.total(); }
    };
    auto f = makeFrame(m, std::make_unique<Lease>(blank));
    p->onFrame(*f);
    ASSERT_EQ(sink->payloads.size(), 1u);
    wire::TagObservationArray hdr{};
    std::vector<wire::TagObservation> tags;
    std::string err;
    ASSERT_TRUE(wire::decodeTags(sink->payloads[0].data(), sink->payloads[0].size(), hdr, tags, &err));
    EXPECT_EQ(hdr.count, 0u);
    EXPECT_TRUE(tags.empty());
}

TEST(AprilTagPipelineTest, OpenCvArucoBackendAlsoDetects)
{
    registerAprilTagPipeline();
    auto p = PipelineRegistry::instance().create("apriltag");
    PipelineContext ctx;
    ctx.serial = "TESTCAM";
    auto sink = std::make_shared<Sink>();
    ctx.publish = [sink](const std::string &k, const uint8_t *d, size_t n, PublishQos q) { return sink->publish(k, d, n, q); };
    PipelineSettings s;
    s.type = "apriltag";
    s.name = "tags";
    s.config = {{"detector", "opencv_aruco"}, {"quad_decimate", 1}};
    ASSERT_TRUE(p->configure(s, ctx).ok());
    p->onFrame(*makeTagFrame(1));
    ASSERT_EQ(sink->payloads.size(), 1u);
    wire::TagObservationArray hdr{};
    std::vector<wire::TagObservation> tags;
    std::string err;
    ASSERT_TRUE(wire::decodeTags(sink->payloads[0].data(), sink->payloads[0].size(), hdr, tags, &err));
    EXPECT_EQ(tags.size(), 1u);
    if (!tags.empty())
        EXPECT_EQ(tags[0].tag_id, 0);
    EXPECT_EQ(p->stats().backend, "opencv_aruco");
}
