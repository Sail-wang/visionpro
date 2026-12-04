#include "libs/platform/device_watcher.h"
#include "libs/platform/platform.h"

#include <atomic>
#include <chrono>
#include <thread>

#include <gtest/gtest.h>

using namespace pv::platform;
using namespace std::chrono_literals;

TEST(PlatformTest, PollingWatcherFiresQueryAndStops)
{
    auto w = makePollingWatcher(20ms);
    std::atomic<int> count{0};
    ASSERT_TRUE(w->start([&](DeviceEvent ev) {
        if (ev == DeviceEvent::Query)
            count.fetch_add(1);
    }));
    EXPECT_EQ(w->backend(), "polling");
    std::this_thread::sleep_for(250ms);
    w->stop();
    w->stop(); // 幂等
    EXPECT_GE(count.load(), 3);
    std::this_thread::sleep_for(60ms);
    const int after = count.load();
    std::this_thread::sleep_for(60ms);
    EXPECT_EQ(count.load(), after) << "stop 后不再回调";
}

TEST(PlatformTest, AutoFallsBackToPolling)
{
    auto w = makeDeviceWatcher("auto", 50ms);
    ASSERT_NE(w, nullptr);
    EXPECT_FALSE(w->backend().empty());
}

TEST(PlatformTest, ClocksAdvance)
{
    const uint64_t a = unixNowNs();
    const uint64_t s = steadyNowNs();
    EXPECT_GT(a, 1'600'000'000'000'000'000ULL);
    std::this_thread::sleep_for(2ms);
    EXPECT_GT(unixNowNs(), a);
    EXPECT_GT(steadyNowNs(), s);
}

TEST(PlatformTest, ThreadNameDoesNotCrash)
{
    setThreadName("pv-core:test");
    TimerResolution tr;
    SUCCEED();
}
