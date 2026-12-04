// zenoh_io：回环 put/sub、query/queryable、QoS 声明、订阅者跟踪能力查询
#include "libs/zenoh_io/zenoh_io.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

#include <gtest/gtest.h>

using namespace pv::zenoh_io;
using pv::Status;
using namespace std::chrono_literals;

namespace
{
    struct Received
    {
        std::mutex mtx;
        std::condition_variable cv;
        std::vector<std::pair<std::string, std::vector<uint8_t>>> items;
        void push(const std::string &k, const uint8_t *d, size_t n)
        {
            std::lock_guard<std::mutex> lk(mtx);
            items.emplace_back(k, std::vector<uint8_t>(d, d + n));
            cv.notify_all();
        }
        bool wait(size_t n, std::chrono::milliseconds to)
        {
            std::unique_lock<std::mutex> lk(mtx);
            return cv.wait_for(lk, to, [&] { return items.size() >= n; });
        }
    };

    // 同进程内两个 peer 互连：A 监听，B 连接
    struct TwoPeers
    {
        Session a, b;
        SessionConfig ca, cb;
        TwoPeers()
        {
            ca.mode = "peer";
            ca.multicast_scouting = false;
            ca.listen = "tcp/127.0.0.1:17447";
            cb.mode = "peer";
            cb.multicast_scouting = false;
            cb.connect = {"tcp/127.0.0.1:17447"};
        }
        Status openBoth()
        {
            Status s = a.open(ca);
            if (!s.ok())
                return s;
            s = b.open(cb);
            return s;
        }
    };
} // namespace

TEST(ZenohIoTest, PublisherSubscriberLoopback)
{
    TwoPeers p;
    ASSERT_TRUE(p.openBoth().ok()) << p.openBoth().message;
    EXPECT_FALSE(p.a.info().empty());

    Received rx;
    Subscriber sub;
    ASSERT_TRUE(sub.declare(p.b, "pv/test/**", [&](const std::string &k, const uint8_t *d, size_t n) { rx.push(k, d, n); }).ok());

    Publisher pub;
    ASSERT_TRUE(pub.declare(p.a, "pv/test/x", Qos::DataDrop).ok());
    EXPECT_TRUE(pub.hasSubscriberTracking() || !pub.hasSubscriberTracking()); // 能力查询不崩
    std::this_thread::sleep_for(100ms);

    const std::string msg = "hello";
    for (int i = 0; i < 5; ++i)
    {
        EXPECT_TRUE(pub.putString(msg));
        std::this_thread::sleep_for(20ms);
    }
    EXPECT_TRUE(rx.wait(1, 3s));
    ASSERT_FALSE(rx.items.empty());
    EXPECT_EQ(rx.items[0].first, "pv/test/x");
    EXPECT_EQ(std::string(rx.items[0].second.begin(), rx.items[0].second.end()), "hello");
}

TEST(ZenohIoTest, QueryableRoundTrip)
{
    TwoPeers p;
    ASSERT_TRUE(p.openBoth().ok());

    Queryable q;
    auto st = q.declare(p.b, "pv/ctrl/test", [](const QueryRequest &req, QueryReply &reply) {
        if (req.parameters == "ping")
            reply.replyJson(req.key, "{\"pong\":true}");
        else
            reply.replyError("unknown");
    });
    ASSERT_TRUE(st.ok()) << st.message;
    std::this_thread::sleep_for(100ms);

    std::vector<QueryReplyItem> items;
    std::string err;
    EXPECT_TRUE(query(p.a, "pv/ctrl/test", "ping", items, 2s, &err)) << err;
    ASSERT_FALSE(items.empty());
    EXPECT_EQ(std::string(items[0].payload.begin(), items[0].payload.end()), "{\"pong\":true}");
}

TEST(ZenohIoTest, CameraKey)
{
    EXPECT_EQ(cameraKey("DA123", "tags"), "pv/cameras/DA123/tags");
    EXPECT_EQ(cameraKey("", "preview"), "pv/cameras//preview");
}
