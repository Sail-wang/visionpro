// 合成相机：按配置帧率生成帧 → FrameHub → N 个消费者（压力 / 基准工具，无硬件）
//
//   synthetic_camera [--slots 4] [--fps 120] [--seconds 10] [--consumers 3] [--slow-ms 0]
//                    [--width 1440] [--height 1080]
#include "frame_hub.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace
{
    struct BufferLease : pv::PixelLease
    {
        explicit BufferLease(size_t bytes) : bytes_(bytes) { data_ = bytes_.data(); size_ = bytes_.size(); }
        std::vector<uint8_t> bytes_;
    };

    struct Options
    {
        unsigned slots = 4;
        double fps = 120;
        double seconds = 10;
        unsigned consumers = 3;
        unsigned slow_ms = 0;
        unsigned width = 1440;
        unsigned height = 1080;
    };

    pv::FramePtr makeFrame(uint64_t seq, const Options &o)
    {
        pv::FrameMeta m;
        m.seq = seq;
        m.device_ts_ns = m.host_ts_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count());
        m.width = o.width;
        m.height = o.height;
        m.step = o.width;
        m.size = o.width * o.height;
        m.encoding = pv::PixelEncoding::Mono8;
        std::snprintf(m.frame_id, sizeof(m.frame_id), "synthetic");
        return pv::makeFrame(m, std::make_unique<BufferLease>(m.size));
    }

    struct Consumer
    {
        std::thread thread;
        std::atomic<uint64_t> frames{0};
        std::atomic<uint64_t> last_seq{0};
        uint64_t skipped = 0;

        void start(pv::FrameHub &hub, pv::FrameHub::Cursor::Mode mode, unsigned slow_ms, std::atomic<bool> &stop)
        {
            thread = std::thread([this, &hub, mode, slow_ms, &stop] {
                pv::FrameHub::Cursor c(hub, mode);
                while (!stop.load())
                {
                    pv::FramePtr f = c.take(std::chrono::milliseconds(50));
                    if (!f)
                        continue;
                    if (slow_ms)
                        std::this_thread::sleep_for(std::chrono::milliseconds(slow_ms));
                    frames.fetch_add(1);
                    last_seq.store(f->seq());
                }
                skipped = c.skipped();
            });
        }
    };
} // namespace

int main(int argc, char **argv)
{
    Options o;
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        auto next = [&]() -> double { return i + 1 < argc ? std::atof(argv[++i]) : 0.0; };
        if (a == "--slots") o.slots = static_cast<unsigned>(next());
        else if (a == "--fps") o.fps = next();
        else if (a == "--seconds") o.seconds = next();
        else if (a == "--consumers") o.consumers = static_cast<unsigned>(next());
        else if (a == "--slow-ms") o.slow_ms = static_cast<unsigned>(next());
        else if (a == "--width") o.width = static_cast<unsigned>(next());
        else if (a == "--height") o.height = static_cast<unsigned>(next());
    }

    std::printf("synthetic_camera: %ux%u @ %.0f fps, %u slots, %u consumers (slow=%u ms), %.1f s\n",
                o.width, o.height, o.fps, o.slots, o.consumers, o.slow_ms, o.seconds);

    pv::FrameHub hub(o.slots);
    std::atomic<bool> stop{false};
    std::vector<std::unique_ptr<Consumer>> consumers;
    for (unsigned i = 0; i < o.consumers; ++i)
    {
        auto c = std::make_unique<Consumer>();
        // 第一个消费者逐帧，其余只取最新；--slow-ms 只施加给最后一个（模拟慢管线）
        const auto mode = i == 0 ? pv::FrameHub::Cursor::Mode::Sequential : pv::FrameHub::Cursor::Mode::LatestOnly;
        c->start(hub, mode, i + 1 == o.consumers ? o.slow_ms : 0, stop);
        consumers.push_back(std::move(c));
    }

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / o.fps));
    const auto t0 = std::chrono::steady_clock::now();
    const auto deadline = t0 + std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(o.seconds));
    auto next_frame = t0;
    uint64_t seq = 0;
    while (std::chrono::steady_clock::now() < deadline)
    {
        hub.publish(makeFrame(++seq, o));
        next_frame += period;
        std::this_thread::sleep_until(next_frame);
    }
    stop.store(true);
    for (auto &c : consumers)
        c->thread.join();
    hub.clear(); // 释放槽内帧后再读统计，in_flight 应为 0

    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const pv::HubStats s = hub.stats();
    std::printf("\n=== summary (%.2f s) ===\n", elapsed);
    std::printf("published=%llu (%.1f fps) overwritten=%llu in_flight=%u peak=%u\n",
                static_cast<unsigned long long>(s.published), s.published / elapsed,
                static_cast<unsigned long long>(s.overwritten), s.in_flight, s.peak_in_flight);
    for (size_t i = 0; i < consumers.size(); ++i)
        std::printf("  consumer %zu: frames=%llu (%.1f fps) last_seq=%llu skipped=%llu\n", i,
                    static_cast<unsigned long long>(consumers[i]->frames.load()), consumers[i]->frames.load() / elapsed,
                    static_cast<unsigned long long>(consumers[i]->last_seq.load()),
                    static_cast<unsigned long long>(consumers[i]->skipped));
    return s.in_flight == 0 ? 0 : 1;
}
