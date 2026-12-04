// hik_probe：真机冒烟工具。枚举 → 打开 → 取流 N 秒 → 打印 fps / in_flight / 时钟状态。
// 不依赖 Zenoh / OpenCV，只依赖 camera/hik。
//
//   hik_probe [--sn <SN>] [--seconds 10] [--width 1440] [--height 1080] [--fps 120]
//             [--exposure 4000] [--gain 0] [--slots 4] [--buffers 8] [--dump-xml]
#include "camera/hik/hik_camera.hpp"
#include "libs/platform/platform.h"
#include "libs/protocol/frame_hub.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

namespace
{
    struct Options
    {
        std::string sn;
        double seconds = 10;
        uint32_t width = 1440, height = 1080;
        double fps = 120, exposure = 4000, gain = 0;
        unsigned slots = 4, buffers = 8;
        bool dump_xml = false;
    };

    struct Consumer
    {
        std::thread thread;
        std::atomic<uint64_t> frames{0};
        std::atomic<uint64_t> last_seq{0};
        uint64_t skipped = 0;
        // 时钟诊断：首末帧的 device_ts 与墙钟
        bool first = true;
        uint64_t first_dev = 0, last_dev = 0;
        std::chrono::steady_clock::time_point t_first, t_last;
        void start(pv::FrameHub &hub, std::atomic<bool> &stop)
        {
            thread = std::thread([this, &hub, &stop] {
                pv::FrameHub::Cursor c(hub, pv::FrameHub::Cursor::Mode::LatestOnly);
                while (!stop.load())
                {
                    pv::FramePtr f = c.take(std::chrono::milliseconds(100));
                    if (f)
                    {
                        frames.fetch_add(1);
                        last_seq.store(f->seq());
                        const auto now = std::chrono::steady_clock::now();
                        if (first) { first = false; first_dev = f->meta().device_ts_ns; t_first = now; }
                        last_dev = f->meta().device_ts_ns; t_last = now;
                    }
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
        auto next = [&]() -> const char * { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--sn") o.sn = next();
        else if (a == "--seconds") o.seconds = std::atof(next());
        else if (a == "--width") o.width = static_cast<uint32_t>(std::atoi(next()));
        else if (a == "--height") o.height = static_cast<uint32_t>(std::atoi(next()));
        else if (a == "--fps") o.fps = std::atof(next());
        else if (a == "--exposure") o.exposure = std::atof(next());
        else if (a == "--gain") o.gain = std::atof(next());
        else if (a == "--slots") o.slots = static_cast<unsigned>(std::atoi(next()));
        else if (a == "--buffers") o.buffers = static_cast<unsigned>(std::atoi(next()));
        else if (a == "--dump-xml") o.dump_xml = true;
    }

    pv::platform::TimerResolution timer;

    auto runtime = pv::hik::MvsRuntime::acquire();
    if (!runtime)
    {
        std::printf("MV_CC_Initialize failed\n");
        return 1;
    }

    const pv::hik::DeviceList devices;
    if (devices.result() != MV_OK || devices.count() == 0)
    {
        std::printf("enum devices: ret=0x%x count=%u\n", devices.result(), devices.count());
        return 1;
    }
    std::printf("=== %u device(s) ===\n", devices.count());
    for (unsigned i = 0; i < devices.count(); ++i)
    {
        const auto *info = devices.at(i);
        std::printf("  [%u] SN=%-16s model=%-20s name=%s\n", i, pv::hik::DeviceList::SerialOf(info).c_str(),
                    pv::hik::DeviceList::ModelOf(info).c_str(), pv::hik::DeviceList::NameOf(info).c_str());
    }

    const MV_CC_DEVICE_INFO *info = nullptr;
    if (o.sn.empty())
        info = devices.at(0);
    else
        for (unsigned i = 0; i < devices.count(); ++i)
            if (pv::hik::DeviceList::SerialOf(devices.at(i)) == o.sn)
                info = devices.at(i);
    if (!info)
    {
        std::printf("device %s not found\n", o.sn.c_str());
        return 1;
    }
    const std::string sn = pv::hik::DeviceList::SerialOf(info);

    pv::hik::HikCamera::Options copts{o.buffers};
    pv::hik::HikCamera camera(sn, copts);
    std::atomic<bool> disconnected{false};
    camera.setDisconnectHandler([&](const std::string &s) {
        disconnected.store(true);
        std::printf("!! disconnect event: %s\n", s.c_str());
    });

    pv::core::CameraSettings settings;
    settings.pixel_format = "Mono8";
    settings.width = o.width;
    settings.height = o.height;
    settings.fps = o.fps;
    settings.exposure_us = o.exposure;
    settings.gain_db = o.gain;

    auto st = camera.openNative(info, settings);
    if (!st.ok())
    {
        std::printf("open failed: %s (code=%d)\n", st.message.c_str(), st.code);
        return 1;
    }
    {
        uint64_t inc = 0, up = 0, ts = 0;
        if (camera.nativeHandleForProbe())
        {
            MVCC_INTVALUE_EX v{};
            if (MV_CC_GetIntValueEx(camera.nativeHandleForProbe(), "DeviceTimestampIncrement", &v) == MV_OK) inc = v.nCurValue;
            if (MV_CC_GetIntValueEx(camera.nativeHandleForProbe(), "DeviceUptime", &v) == MV_OK) up = v.nCurValue;
            if (MV_CC_GetIntValueEx(camera.nativeHandleForProbe(), "DeviceTimestamp", &v) == MV_OK) ts = v.nCurValue;
        }
        std::printf("opened %s: DeviceTimestampIncrement=%llu Uptime=%llu DeviceTimestamp=%llu\n", sn.c_str(),
                    (unsigned long long)inc, (unsigned long long)up, (unsigned long long)ts);
    }
    if (o.dump_xml)
        std::printf("(dump xml via hik_probe requires DeviceSession; skipped)\n");

    pv::FrameHub hub(o.slots);
    st = camera.start(hub);
    if (!st.ok())
    {
        std::printf("start failed: %s\n", st.message.c_str());
        return 1;
    }

    std::atomic<bool> stop{false};
    Consumer consumer;
    consumer.start(hub, stop);

    const auto t0 = std::chrono::steady_clock::now();
    uint64_t last_frames = 0;
    auto last_report = t0;
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < o.seconds)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        const auto now = std::chrono::steady_clock::now();
        if (now - last_report >= std::chrono::seconds(1))
        {
            camera.tickClock();
            camera.latchClock(); // 水印不可用时走锁存降级
            const auto s = camera.stats();
            const double dt = std::chrono::duration<double>(now - last_report).count();
            const double fps = static_cast<double>(s.frames - last_frames) / dt;
            last_frames = s.frames;
            last_report = now;
            const auto c = camera.clockInfo();
            std::printf("t=%5.1fs fps=%6.1f frames=%llu in_flight=%zu peak=%zu | clock anchor=%u off=%.0fns "
                        "resid=%.0fns skew=%.2fppm valid=%d | hub in_flight=%u peak=%u\n",
                        std::chrono::duration<double>(now - t0).count(), fps, static_cast<unsigned long long>(s.frames),
                        s.in_flight, s.peak_in_flight, static_cast<unsigned>(c.anchor), c.offset_ns, c.residual_ns,
                        c.skew_ppm, c.valid ? 1 : 0, hub.stats().in_flight, hub.stats().peak_in_flight);
            if (disconnected.load())
                break;
        }
    }
    stop.store(true);
    consumer.thread.join();
    hub.clear(); // 先释放槽内帧（FreeImageBuffer 必须在停流前），再停流
    camera.stop();
    const auto s = camera.stats();
    {
        const double wall_ns = std::chrono::duration<double, std::nano>(consumer.t_last - consumer.t_first).count();
        const double dev_ns = static_cast<double>(consumer.last_dev - consumer.first_dev);
        std::printf("clock-diag: dev_dt=%.0f ns over wall=%.0f ns -> ratio=%.6f (1.0 = perfect)\n", dev_ns, wall_ns,
                    wall_ns > 0 ? dev_ns / wall_ns : 0.0);
    }
    std::printf("\n=== summary: frames=%llu dropped=%llu consumer=%llu in_flight=%zu hub_in_flight=%u ===\n",
                static_cast<unsigned long long>(s.frames), static_cast<unsigned long long>(s.dropped),
                static_cast<unsigned long long>(consumer.frames.load()), s.in_flight, hub.stats().in_flight);
    camera.close();
    return (s.in_flight == 0 && !disconnected.load()) ? 0 : 2;
}
