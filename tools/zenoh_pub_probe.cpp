// pub_probe：独立进程发布 N 条，验证跨进程 zenoh 连通
#include "libs/zenoh_io/zenoh_io.h"
#include <chrono>
#include <cstdio>
#include <string>
#include <atomic>
#include <thread>
using namespace pv::zenoh_io;
int main(int argc, char **argv) {
    const std::string role = argc > 1 ? argv[1] : "pub";
    const bool listen = role == "pub";
    const bool is_sub = role == "sub";
    Session s; SessionConfig c; c.mode = "peer"; c.multicast_scouting = false;
    const std::string endpoint = argc > 2 ? argv[2] : "tcp/127.0.0.1:17448";
    if (listen) c.listen = endpoint; else c.connect = {endpoint};
    if (!s.open(c).ok()) { printf("open fail\n"); return 1; }
    printf("session %s peers=%zu\n", s.info().c_str(), s.peerCount());
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    printf("after 500ms peers=%zu\n", s.peerCount());
    if (is_sub) {
        Subscriber sub; std::atomic<int> got{0};
        const std::string subkey = argc > 3 ? argv[3] : "pv/**";
        const auto st = sub.declare(s, subkey, [&](const std::string &k, const uint8_t *data, size_t n) {
            if (got.fetch_add(1) < 3)
            {
                printf("got key=%s size=%zu\n", k.c_str(), n);
                if (k.find("json") != std::string::npos || k.find("state") != std::string::npos)
                    printf("  payload=%.*s\n", static_cast<int>(n), reinterpret_cast<const char *>(data));
            }
        });
        printf("sub declare ok=%d msg=%s\n", st.ok(), st.message.c_str());
        for (int i = 0; i < 80; ++i) { std::this_thread::sleep_for(std::chrono::milliseconds(100)); if (i % 20 == 0) { printf("got=%d peers=%zu\n", got.load(), s.peerCount()); fflush(stdout); } }
        printf("total=%d\n", got.load());
        return 0;
    }
    Publisher p;
    if (!p.declare(s, "pv/x", Qos::RealTimeDrop).ok()) { printf("declare fail\n"); return 1; }
    int n = 0;
    for (int i = 0; i < 50; ++i) { p.putString("hi"); std::this_thread::sleep_for(std::chrono::milliseconds(100)); if (i % 10 == 0) { printf("put %d\n", i); fflush(stdout); } }
    printf("done n=%d\n", n);
    return 0;
}
