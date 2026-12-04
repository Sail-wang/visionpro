// CameraManager：状态机、对账幂等、断线重连、Faulted
#include "core/camera/camera_manager.h"

#include <atomic>
#include <chrono>
#include <thread>

#include <gtest/gtest.h>

using namespace pv;
using namespace pv::core;

namespace
{
    // 可编程假相机：记录调用次数、可注入失败、可模拟 streaming
    class FakeCamera : public ICamera
    {
    public:
        FakeCamera(std::string sn, std::shared_ptr<std::atomic<int>> fail_opens)
            : fail_opens_(std::move(fail_opens)), desc_{std::move(sn), "", "fake", "FakeCam", "usb3"}
        {
        }

        const CameraDescriptor &descriptor() const override { return desc_; }
        CameraCapabilities capabilities() const override { return {}; }
        Status open(const DeviceInfo &, const CameraSettings &s) override
        {
            ++opens;
            if (fail_opens_->load() > 0)
            {
                fail_opens_->fetch_sub(1);
                return Status::error(1, "injected open failure");
            }
            applied = s;
            open_ = true;
            return Status::Ok();
        }
        Status applyLive(const CameraSettings &) override { return Status::Ok(); }
        Status start(FrameSink &) override
        {
            ++starts;
            streaming_ = true;
            return Status::Ok();
        }
        Status stop() override
        {
            ++stops;
            streaming_ = false;
            return Status::Ok();
        }
        void close() override
        {
            ++closes;
            open_ = false;
        }
        void setDisconnectHandler(DisconnectHandler h) override { on_disconnect = std::move(h); }
        ClockInfo clockInfo() const override { return {}; }
        CameraStats stats() const override { return {}; }
        bool isOpen() const override { return open_; }
        bool isStreaming() const override { return streaming_; }

        int opens = 0, starts = 0, stops = 0, closes = 0;
        bool open_ = false, streaming_ = false;
        CameraSettings applied;
        DisconnectHandler on_disconnect;

    private:
        std::shared_ptr<std::atomic<int>> fail_opens_;
        CameraDescriptor desc_;
    };

    using FakePtr = std::shared_ptr<FakeCamera>;

    struct Fixture
    {
        DeviceRegistry registry;
        std::shared_ptr<std::atomic<int>> fail_opens = std::make_shared<std::atomic<int>>(0);
        std::unordered_map<std::string, FakePtr> cameras;
        std::unique_ptr<CameraManager> mgr;

        Fixture()
        {
            mgr = std::make_unique<CameraManager>(
                registry,
                [this](const std::string &, const std::string &sn) -> CameraPtr {
                    auto c = std::make_shared<FakeCamera>(sn, fail_opens);
                    cameras[sn] = c; // Fixture keeps ownership so the test can inspect call counts
                    return c;
                },
                CameraManagerConfig{5, std::chrono::milliseconds(10), std::chrono::milliseconds(50),
                                     std::chrono::milliseconds(50), std::chrono::milliseconds(1000)});
        }

        CameraDesired desired(const std::string &sn, bool enabled = true)
        {
            CameraDesired d;
            d.serial = sn;
            d.alias = sn;
            d.enabled = enabled;
            return d;
        }
        void present(const std::string &sn)
        {
            DeviceInfo d;
            d.serial = sn;
            registry.update({d}, 1);
        }
        uint64_t now() const
        {
            return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                             std::chrono::system_clock::now().time_since_epoch())
                                             .count());
        }
    };
} // namespace

TEST(CameraManagerTest, NotFoundWhenDeviceAbsent)
{
    Fixture f;
    auto rejected = f.mgr->setDesired({f.desired("A")});
    EXPECT_TRUE(rejected.empty());
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::NotFound);
    EXPECT_EQ(f.cameras.size(), 0u) << "设备不在时不创建相机";
}

TEST(CameraManagerTest, OpensAndStreamsWhenPresent)
{
    Fixture f;
    f.present("A");
    f.mgr->setDesired({f.desired("A")});
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::Streaming);
    ASSERT_EQ(f.cameras["A"]->opens, 1);
    EXPECT_EQ(f.cameras["A"]->starts, 1);
    const auto snap = f.mgr->snapshot();
    ASSERT_EQ(snap.size(), 1u);
    EXPECT_EQ(snap[0].generation, 1u);
}

TEST(CameraManagerTest, ReconcileIsIdempotent)
{
    Fixture f;
    f.present("A");
    f.mgr->setDesired({f.desired("A")});
    f.mgr->setDesired({f.desired("A")}); // 同一 desired 再下一次
    f.mgr->notifyDiscovery();
    f.mgr->tick(f.now());
    EXPECT_EQ(f.cameras["A"]->opens, 1) << "幂等：不重复 open";
    EXPECT_EQ(f.cameras["A"]->starts, 1);
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::Streaming);
}

TEST(CameraManagerTest, DeviceAppearsLaterViaDiscovery)
{
    Fixture f;
    f.mgr->setDesired({f.desired("A")});
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::NotFound);
    f.present("A");
    f.mgr->notifyDiscovery();
    f.mgr->tick(f.now());
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::Streaming);
}

TEST(CameraManagerTest, DisconnectReconnectsAndFaultsAfterMaxFailures)
{
    Fixture f;
    f.present("A");
    f.mgr->setDesired({f.desired("A")});
    ASSERT_EQ(f.mgr->stateOf("A"), CameraState::Streaming);

    // 模拟 SDK 异常回调（任意线程）：只入队
    f.cameras["A"]->on_disconnect("A");
    f.mgr->tick(f.now());
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::Reconnecting);
    EXPECT_EQ(f.cameras["A"]->stops, 1) << "断线时先停流";
    EXPECT_EQ(f.cameras["A"]->closes, 1);

    // 设备回来后重连成功
    f.present("A");
    f.fail_opens->store(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(80)); // 越过 open_cooldown
    f.mgr->notifyDiscovery();
    f.mgr->tick(f.now());
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::Streaming);
    EXPECT_GE(f.mgr->snapshot()[0].generation, 2u) << "reconnect bumps generation";

    // 再次断线，连续 5 次 open 失败 → Faulted
    f.cameras["A"]->on_disconnect("A");
    f.mgr->tick(f.now());
    f.fail_opens->store(10);
    for (int i = 0; i < 10; ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
        f.mgr->notifyDiscovery();
        f.mgr->tick(f.now());
        if (f.mgr->stateOf("A") == CameraState::Faulted)
            break;
    }
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::Faulted);

    // reset 后回 NotFound 并可再次打开
    f.fail_opens->store(0);
    f.mgr->resetCamera("A");
    f.mgr->notifyDiscovery();
    std::this_thread::sleep_for(std::chrono::milliseconds(550));
    f.mgr->tick(f.now());
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::Streaming);
}

TEST(CameraManagerTest, DisabledStopsAndCloses)
{
    Fixture f;
    f.present("A");
    f.mgr->setDesired({f.desired("A")});
    f.mgr->setDesired({f.desired("A", false)});
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::Disabled);
    EXPECT_EQ(f.cameras["A"]->stops, 1);
    EXPECT_EQ(f.cameras["A"]->closes, 1);
}

TEST(CameraManagerTest, RemovingFromDesiredDestroysRuntime)
{
    Fixture f;
    f.present("A");
    f.mgr->setDesired({f.desired("A")});
    f.mgr->setDesired({});
    EXPECT_FALSE(f.mgr->has("A"));
    EXPECT_EQ(f.cameras["A"]->closes, 1) << "销毁前必须 close";
}

TEST(CameraManagerTest, OpenFailureGoesDegraded)
{
    Fixture f;
    f.present("A");
    f.fail_opens->store(1);
    auto rejected = f.mgr->setDesired({f.desired("A")});
    ASSERT_EQ(rejected.size(), 1u);
    EXPECT_EQ(f.mgr->stateOf("A"), CameraState::Degraded);
    EXPECT_FALSE(f.mgr->snapshot()[0].last_error.empty());
}
