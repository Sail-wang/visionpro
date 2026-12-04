// FrameHub 不变量测试（docs/architecture/10-vision-core.md §6.5）
#include "libs/protocol/frame_hub.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

namespace
{
    using namespace pv;

    // 可计数的像素凭证：析构次数 == 归还驱动次数
    struct CountingLease : PixelLease
    {
        explicit CountingLease(std::shared_ptr<std::atomic<int>> counter, size_t bytes)
            : counter_(std::move(counter)), bytes_(bytes, 0xAB)
        {
            data_ = bytes_.data();
            size_ = bytes_.size();
        }
        ~CountingLease() override { counter_->fetch_add(1); }
        std::shared_ptr<std::atomic<int>> counter_;
        std::vector<uint8_t> bytes_;
    };

    struct Fixture
    {
        std::shared_ptr<std::atomic<int>> released = std::make_shared<std::atomic<int>>(0);

        FramePtr make(uint64_t seq, uint32_t w = 4, uint32_t h = 4)
        {
            FrameMeta m;
            m.seq = seq;
            m.width = w;
            m.height = h;
            m.step = w;
            m.size = w * h;
            m.encoding = PixelEncoding::Mono8;
            return makeFrame(m, std::make_unique<CountingLease>(released, w * h));
        }
    };

    TEST(FrameHubTest, PublishFanOutThreeReadersNoCopy)
    {
        Fixture fx;
        FrameHub hub(4);
        FrameHub::Cursor a(hub, FrameHub::Cursor::Mode::Sequential);
        FrameHub::Cursor b(hub, FrameHub::Cursor::Mode::Sequential);
        FrameHub::Cursor c(hub, FrameHub::Cursor::Mode::Sequential);

        FramePtr ha, hb, hc;
        for (uint64_t i = 1; i <= 3; ++i)
        {
            hub.publish(fx.make(i));
            ha = a.take(std::chrono::milliseconds(100));
            hb = b.take(std::chrono::milliseconds(100));
            hc = c.take(std::chrono::milliseconds(100));
            ASSERT_NE(ha, nullptr);
            ASSERT_NE(hb, nullptr);
            ASSERT_NE(hc, nullptr);
            EXPECT_EQ(ha->seq(), i);
            EXPECT_EQ(hb->seq(), i);
            EXPECT_EQ(hc->seq(), i);
            // 三个读者拿到的是同一份像素（共享所有权，零拷贝）
            EXPECT_EQ(ha->data(), hb->data());
            EXPECT_EQ(ha->data(), hc->data());
        }
        EXPECT_EQ(fx.released->load(), 0) << "still referenced, pixels must not be returned";
        ha.reset();
        hb.reset();
        hc.reset();
        // slots still hold seq 1..3 -> in_flight == 3, nothing released yet
        EXPECT_EQ(hub.stats().in_flight, 3u);
        EXPECT_EQ(fx.released->load(), 0);
        hub.clear();
        EXPECT_EQ(hub.stats().in_flight, 0u);
        EXPECT_EQ(fx.released->load(), 3) << "slots cleared -> all pixels returned";
    }

    TEST(FrameHubTest, OverwriteReleasesOldestWhenUnread)
    {
        Fixture fx;
        FrameHub hub(2);
        hub.publish(fx.make(1));
        hub.publish(fx.make(2));
        EXPECT_EQ(fx.released->load(), 0);
        hub.publish(fx.make(3)); // 覆盖 seq=1
        EXPECT_EQ(fx.released->load(), 1);
        EXPECT_EQ(hub.stats().overwritten, 1u);
        EXPECT_EQ(hub.stats().published, 3u);
    }

    TEST(FrameHubTest, SlowCursorDoesNotStarveOthers)
    {
        Fixture fx;
        FrameHub hub(4);
        FrameHub::Cursor slow(hub, FrameHub::Cursor::Mode::LatestOnly);
        FrameHub::Cursor fast(hub, FrameHub::Cursor::Mode::Sequential);

        hub.publish(fx.make(1));
        ASSERT_NE(slow.take(std::chrono::milliseconds(100)), nullptr);
        ASSERT_NE(fast.take(std::chrono::milliseconds(100)), nullptr);

        // publish one frame at a time: fast must get every frame, slow only the latest
        for (uint64_t i = 2; i <= 50; ++i)
        {
            hub.publish(fx.make(i));
            FramePtr f = fast.take(std::chrono::milliseconds(100));
            ASSERT_NE(f, nullptr) << "fast starved at " << i;
            EXPECT_EQ(f->seq(), i);
        }
        EXPECT_EQ(fast.skipped(), 0u);

        FramePtr f = slow.take(std::chrono::milliseconds(100));
        ASSERT_NE(f, nullptr);
        EXPECT_EQ(f->seq(), 50u);
        EXPECT_EQ(slow.skipped(), 48u);
    }

    TEST(FrameHubTest, SequentialSkipsWhenLagBeyondSlots)
    {
        Fixture fx;
        FrameHub hub(3);
        FrameHub::Cursor seq(hub, FrameHub::Cursor::Mode::Sequential);
        for (uint64_t i = 1; i <= 10; ++i)
            hub.publish(fx.make(i));
        FramePtr f = seq.take(std::chrono::milliseconds(100));
        ASSERT_NE(f, nullptr);
        EXPECT_EQ(f->seq(), 8u); // 最旧可用 = 10 - 3 + 1
        EXPECT_EQ(seq.skipped(), 7u);
    }

    TEST(FrameHubTest, ClearReleasesSlotsOnly)
    {
        Fixture fx;
        FrameHub hub(4);
        FrameHub::Cursor c(hub, FrameHub::Cursor::Mode::Sequential);
        hub.publish(fx.make(1));
        hub.publish(fx.make(2));
        FramePtr held = c.take(std::chrono::milliseconds(100));
        ASSERT_NE(held, nullptr);
        EXPECT_EQ(hub.stats().in_flight, 3u) << "2 slots + 1 consumer-held";
        hub.clear();
        // slot 2 released; slot 1 and the consumer token share one lease -> still alive
        EXPECT_EQ(fx.released->load(), 1);
        EXPECT_EQ(hub.stats().in_flight, 1u);
        held.reset();
        EXPECT_EQ(hub.stats().in_flight, 0u);
        EXPECT_EQ(fx.released->load(), 2);
    }

    TEST(FrameHubTest, CloseWakesWaitersAndRejectsPublish)
    {
        Fixture fx;
        FrameHub hub(4);
        FrameHub::Cursor c(hub, FrameHub::Cursor::Mode::LatestOnly);
        hub.publish(fx.make(1));
        hub.close();
        EXPECT_EQ(c.take(std::chrono::seconds(5)), nullptr); // 立即返回，不等 5 s
        hub.publish(fx.make(2));
        EXPECT_EQ(hub.stats().rejected, 1u);
        EXPECT_EQ(fx.released->load(), 2); // close() clears slot (seq=1); rejected seq=2 returned immediately
    }

    TEST(FrameHubTest, OneWriterThreeReadersStress)
    {
        Fixture fx;
        FrameHub hub(8);
        std::atomic<bool> stop{false};
        std::atomic<uint64_t> max_seq[3]{};
        std::atomic<uint64_t> total[3]{};

        auto reader = [&](int idx, FrameHub::Cursor::Mode mode) {
            FrameHub::Cursor c(hub, mode);
            uint64_t last = 0;
            while (!stop.load())
            {
                FramePtr f = c.take(std::chrono::milliseconds(20));
                if (!f)
                    continue;
                const uint64_t s = f->seq();
                EXPECT_GT(s, last) << "reader " << idx << " seq not monotonic";
                last = s;
                total[idx].fetch_add(1);
                uint64_t m = max_seq[idx].load();
                while (s > m && !max_seq[idx].compare_exchange_weak(m, s))
                    ;
            }
        };
        std::thread r0(reader, 0, FrameHub::Cursor::Mode::Sequential);
        std::thread r1(reader, 1, FrameHub::Cursor::Mode::LatestOnly);
        std::thread r2(reader, 2, FrameHub::Cursor::Mode::LatestOnly);

        for (uint64_t i = 1; i <= 5000; ++i)
        {
            hub.publish(fx.make(i, 16, 16));
            if (i % 7 == 0)
                std::this_thread::yield();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        stop.store(true);
        r0.join();
        r1.join();
        r2.join();

        EXPECT_EQ(hub.stats().published, 5000u);
        EXPECT_EQ(max_seq[0].load(), 5000u);
        EXPECT_EQ(max_seq[1].load(), 5000u);
        EXPECT_EQ(max_seq[2].load(), 5000u);
        EXPECT_LE(hub.stats().peak_in_flight, 8u + 3u);

        hub.clear();
        EXPECT_EQ(hub.stats().in_flight, 0u);
        EXPECT_EQ(fx.released->load(), 5000);
    }
} // namespace
