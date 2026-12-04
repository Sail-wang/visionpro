// CameraClock: watermark anchor window-min, drift fit, latch fallback
#include "core/camera/camera_clock.h"

#include <cmath>
#include <random>

#include <gtest/gtest.h>

using namespace pv::core;

TEST(CameraClockTest, WatermarkWindowMinRejectsPositiveJitter)
{
    CameraClock c(10.0); // 10 ns/tick
    c.setPtpLocked(true);
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> jit(0.0, 8e5);
    const double true_offset = 1e9;
    for (uint32_t i = 0; i < 200; ++i)
    {
        const double dev_ns = 1e12 + i * 1e9 / 120.0;
        const double wm_ns = std::fmod(dev_ns, 30e9);
        const uint32_t sec = static_cast<uint32_t>(wm_ns / 1e9);
        const uint32_t cyc = static_cast<uint32_t>((wm_ns - sec * 1e9) / 125000.0);
        const uint32_t off = static_cast<uint32_t>((wm_ns - sec * 1e9 - cyc * 125000.0) / 20.0);
        const uint64_t host = static_cast<uint64_t>(dev_ns + true_offset + jit(rng));
        c.onWatermarkFrame(dev_ns, sec, cyc, off, host, true);
    }
    const auto info = c.info();
    EXPECT_EQ(info.anchor, 0u);
    EXPECT_LT(std::fabs(info.offset_ns - true_offset), 2e5);
    EXPECT_LT(info.residual_ns, 1e6);
    EXPECT_TRUE(info.valid);
    EXPECT_LT(std::fabs(c.toUnixNs(1e12) - (1e12 + true_offset)), 2e5);
}

TEST(CameraClockTest, WatermarkUnwrapAcross30sBoundary)
{
    const double dev = 30e9 + 2e6;
    const double wm = 30e9 - 1e6;
    EXPECT_LT(std::fabs(CameraClock::watermarkAbsolute(dev, wm) - (dev - 3e6)), 1.0);
    EXPECT_LT(std::fabs(CameraClock::watermarkAbsolute(5e9, 4.9e9) - 4.9e9), 1.0);
}

TEST(CameraClockTest, InvalidWithoutPtpOrFrames)
{
    CameraClock c(10.0);
    EXPECT_FALSE(c.valid());
    c.setPtpLocked(true);
    EXPECT_FALSE(c.valid());
}

TEST(CameraClockTest, LatchFallbackIsAnchorOneAndZeroSkewShortSpan)
{
    CameraClock c(10.0);
    c.setPtpLocked(true);
    const uint64_t t0 = 1797000000000000000ULL;
    const double true_offset = 2e9;
    std::mt19937 rng(3);
    std::uniform_real_distribution<double> rtt(0.0, 1.5e6);
    for (int i = 0; i < 10; ++i)
    {
        const uint64_t host = t0 + static_cast<uint64_t>(i) * 1000000000ULL;
        const double dev = static_cast<double>(host) - true_offset - rtt(rng); // RTT makes dev read early
        c.onLatchSample(host, dev);
    }
    const auto info = c.info();
    EXPECT_EQ(info.anchor, 1u);
    EXPECT_LT(std::fabs(info.skew_ppm), 1e-6);
    EXPECT_LT(std::fabs(info.offset_ns - true_offset), 1e6);
    EXPECT_TRUE(info.valid);
}

TEST(CameraClockTest, TickKeepsWatermarkAnchor)
{
    CameraClock c(10.0);
    c.setPtpLocked(true);
    const uint64_t t0 = 1797000000000000000ULL;
    c.onWatermarkFrame(1e9, 1, 0, 0, t0 + 1000001000ULL, true);
    for (int i = 0; i < 20; ++i)
        c.tick(t0 + static_cast<uint64_t>(i) * 1000000000ULL);
    const auto info = c.info();
    EXPECT_EQ(info.anchor, 0u);
    EXPECT_GE(info.window_frames, 1u);
}
