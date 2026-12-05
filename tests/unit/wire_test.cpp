// libs/wire锛氬竷灞€绋冲畾鎬с€佸線杩斻€佸仴澹€с€侀噾鏍囧噯瀛楄妭
#include "libs/wire/wire.h"

#include <cstdint>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <cstddef>

using namespace pv::wire;

namespace
{
    TagObservation randomTag(std::mt19937 &rng, int32_t id)
    {
        TagObservation t{};
        std::uniform_real_distribution<float> d(-5.f, 5.f);
        t.tag_id = id;
        t.family = 0;
        for (auto &c : t.corners) c = d(rng);
        for (auto &v : t.t) v = d(rng);
        for (auto &v : t.q) v = d(rng);
        for (auto &c : t.covariance) c = d(rng);
        t.decision_margin = d(rng);
        t.reprojection_px = d(rng);
        return t;
    }

    void expectEq(const TagObservation &a, const TagObservation &b)
    {
        EXPECT_EQ(a.tag_id, b.tag_id);
        EXPECT_EQ(a.family, b.family);
        EXPECT_EQ(std::memcmp(a.corners, b.corners, sizeof(a.corners)), 0);
        EXPECT_EQ(std::memcmp(a.t, b.t, sizeof(a.t)), 0);
        EXPECT_EQ(std::memcmp(a.q, b.q, sizeof(a.q)), 0);
        EXPECT_EQ(std::memcmp(a.covariance, b.covariance, sizeof(a.covariance)), 0);
        EXPECT_FLOAT_EQ(a.decision_margin, b.decision_margin);
        EXPECT_FLOAT_EQ(a.reprojection_px, b.reprojection_px);
    }
} // namespace

TEST(WireTest, LayoutSizes)
{
    EXPECT_EQ(sizeof(PvHeader), 20u);
    EXPECT_EQ(sizeof(TagObservation), 220u);
    EXPECT_EQ(sizeof(TagObservationArray), 20u + 52u);
    EXPECT_EQ(sizeof(H264Segment), 20u + 8u + 32u + 8u);
    EXPECT_EQ(sizeof(JpegFrame), 20u + 8u + 4u + 4u);
    EXPECT_EQ(offsetof(JpegFrame, data_size), 32u);
    EXPECT_EQ(offsetof(TagObservationArray, stamp_ns), 20u);
    EXPECT_EQ(offsetof(TagObservationArray, serial), 28u);
    EXPECT_EQ(offsetof(TagObservationArray, count), 60u);
}

TEST(WireTest, FixedRoundTrip)
{
    Imu imu{};
    imu.stamp_ns = 1234567890123LL;
    imu.ang_vel[0] = 0.1; imu.ang_vel[1] = -0.2; imu.ang_vel[2] = 0.3;
    imu.lin_acc[0] = 0.0; imu.lin_acc[1] = 0.0; imu.lin_acc[2] = 9.81;
    fillHeader(imu, Kind::Imu, 7, sizeof(Imu) - sizeof(PvHeader));
    auto bytes = encodeFixed(imu);
    Imu out{};
    std::string err;
    ASSERT_TRUE(decodeFixed(bytes.data(), bytes.size(), out, &err)) << err;
    EXPECT_EQ(out.stamp_ns, imu.stamp_ns);
    EXPECT_DOUBLE_EQ(out.lin_acc[2], 9.81);
    EXPECT_EQ(out.header.seq, 7u);
}

TEST(WireTest, TagsRoundTrip)
{
    std::mt19937 rng(42);
    TagObservationArray hdr{};
    hdr.stamp_ns = 99887766554433LL;
    setChar(hdr.serial, sizeof(hdr.serial), "DA1234567");
    hdr.clock_valid = 1;
    hdr.count = 3;
    hdr.header.seq = 11;
    std::vector<TagObservation> tags{randomTag(rng, 1), randomTag(rng, 2), randomTag(rng, 3)};

    auto bytes = encodeTags(hdr, tags.data());
    EXPECT_EQ(bytes.size(), sizeof(TagObservationArray) + 3 * sizeof(TagObservation));

    TagObservationArray h2{};
    std::vector<TagObservation> t2;
    std::string err;
    ASSERT_TRUE(decodeTags(bytes.data(), bytes.size(), h2, t2, &err)) << err;
    EXPECT_EQ(h2.stamp_ns, hdr.stamp_ns);
    EXPECT_EQ(getChar(h2.serial, sizeof(h2.serial)), "DA1234567");
    EXPECT_EQ(h2.clock_valid, 1u);
    EXPECT_EQ(h2.count, 3u);
    ASSERT_EQ(t2.size(), 3u);
    for (size_t i = 0; i < 3; ++i)
        expectEq(tags[i], t2[i]);

    // JSON 闀滃儚
    nlohmann::json j = toJson(h2, t2);
    EXPECT_EQ(j["serial"], "DA1234567");
    EXPECT_EQ(j["tags"].size(), 3u);
    EXPECT_EQ(j["tags"][0]["id"], 1);
}

TEST(WireTest, RejectsTruncatedAndCorrupt)
{
    std::mt19937 rng(1);
    TagObservationArray hdr{};
    hdr.count = 2;
    std::vector<TagObservation> tags{randomTag(rng, 1), randomTag(rng, 2)};
    auto bytes = encodeTags(hdr, tags.data());

    TagObservationArray h{};
    std::vector<TagObservation> t;
    std::string err;

    EXPECT_FALSE(decodeTags(bytes.data(), 5, h, t, &err)) << err;
    EXPECT_FALSE(decodeTags(bytes.data(), bytes.size() - 1, h, t, &err)) << err;

    auto bad = bytes;
    bad[0] = 'X';
    EXPECT_FALSE(decodeTags(bad.data(), bad.size(), h, t, &err));

    auto huge = bytes;
    uint32_t big = 0xFFFFFFFFu;
    std::memcpy(huge.data() + offsetof(TagObservationArray, count), &big, 4);
    EXPECT_FALSE(decodeTags(huge.data(), huge.size(), h, t, &err));

    auto badElem = bytes;
    uint32_t es = 4;
    std::memcpy(badElem.data() + offsetof(TagObservationArray, elem_size), &es, 4);
    EXPECT_FALSE(decodeTags(badElem.data(), badElem.size(), h, t, &err));
}

TEST(WireTest, H264SegmentRoundTrip)
{
    H264Segment seg{};
    seg.stamp_ns = 777;
    setChar(seg.serial, sizeof(seg.serial), "SN");
    seg.width = 1280; seg.height = 960; seg.fps = 30;
    seg.header.flags = kFlagKeyframe;
    seg.header.seq = 3;
    std::vector<std::vector<uint8_t>> nalus{{0x67, 0x42, 0x00, 0x28}, {0x68, 0x01}, {0x65, 0x88, 0x84, 0x00, 0x01}};
    auto bytes = encodeH264(seg, nalus);
    EXPECT_EQ(bytes.size(), sizeof(H264Segment) + 3 * 4 + (4 + 2 + 5));

    H264Segment s2{};
    std::vector<std::vector<uint8_t>> n2;
    std::string err;
    ASSERT_TRUE(decodeH264(bytes.data(), bytes.size(), s2, n2, &err)) << err;
    EXPECT_TRUE(s2.header.flags & kFlagKeyframe);
    EXPECT_EQ(s2.width, 1280u);
    ASSERT_EQ(n2.size(), 3u);
    EXPECT_EQ(n2[2], nalus[2]);

    EXPECT_FALSE(decodeH264(bytes.data(), bytes.size() - 3, s2, n2, &err));
}

TEST(WireTest, JpegFrameRoundTrip)
{
    JpegFrame f{};
    f.stamp_ns = 4242;
    f.width = 960;
    f.height = 720;
    f.header.seq = 9;
    const std::vector<uint8_t> jpeg = {0xff, 0xd8, 0xff, 0xe0, 0x00, 0x10, 0xff, 0xd9};
    const auto bytes = encodeJpeg(f, jpeg.data(), jpeg.size());
    ASSERT_EQ(bytes.size(), sizeof(JpegFrame) + jpeg.size());

    JpegFrame f2{};
    const uint8_t *out = nullptr;
    size_t out_size = 0;
    std::string err;
    ASSERT_TRUE(decodeJpeg(bytes.data(), bytes.size(), f2, out, out_size, &err)) << err;
    EXPECT_EQ(f2.header.seq, 9u);
    EXPECT_EQ(f2.width, 960u);
    EXPECT_EQ(f2.height, 720u);
    EXPECT_EQ(f2.stamp_ns, 4242);
    EXPECT_TRUE(f2.header.flags & kFlagKeyframe); // 每个 JPEG 都是关键帧
    ASSERT_EQ(out_size, jpeg.size());
    EXPECT_EQ(std::vector<uint8_t>(out, out + out_size), jpeg);
    // 被截断 / kind 不对都要拒绝
    EXPECT_FALSE(decodeJpeg(bytes.data(), sizeof(JpegFrame) - 1, f2, out, out_size, &err));
    H264Segment hs{};
    std::vector<std::vector<uint8_t>> nalus;
    EXPECT_FALSE(decodeH264(bytes.data(), bytes.size(), hs, nalus, &err)); // kind 是 Jpeg
}

TEST(WireTest, GoldenBytes)
{
    // 閲戞爣鍑嗭細鍥哄畾杈撳叆 鈫?鍥哄畾瀛楄妭锛岄槻姝㈣鏀瑰竷灞€
    TagObservationArray hdr{};
    hdr.stamp_ns = 1;
    memset(hdr.serial, 0, sizeof(hdr.serial));
    hdr.count = 1;
    hdr.clock_valid = 1;
    hdr.header.seq = 1;
    TagObservation t{};
    t.tag_id = 7;
    t.family = 0;
    auto bytes = encodeTags(hdr, &t);
    ASSERT_EQ(bytes.size(), sizeof(TagObservationArray) + sizeof(TagObservation)); // 72 + 220
    // magic "PVM1" + version/kind/flags
    EXPECT_EQ(bytes[0], 'P'); EXPECT_EQ(bytes[1], 'V'); EXPECT_EQ(bytes[2], 'M'); EXPECT_EQ(bytes[3], '1');
    EXPECT_EQ(bytes[4], 1u); EXPECT_EQ(bytes[5], 1u); EXPECT_EQ(bytes[6], 1u);
    EXPECT_EQ(bytes[60], 1u); // count=1 (LE)
    EXPECT_EQ(bytes[68], 1u); // clock_valid=1
}
