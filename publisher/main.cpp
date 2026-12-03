// 采集进程（单进程、单消费者）：
//   MVS 驱动 --DMA--> 注册缓冲区 --所有权转移--> FrameRing --take--> 处理线程
//
// 像素全程只被写一次、读一次，没有任何拷贝：帧的所有权用 unique_ptr 表示，
// 离开作用域时自动把驱动缓存交还，不需要一处手写释放。
//
// 用法：
//   photonvision_publisher [--slots 8] [--buffers 8] [--seconds 10]
//                          [--mode latest|next] [--work-ms 0] [--sn <SN>]...

#include <atomic>
#include <chrono>
#include <conio.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "MvCameraControl.h"
#include "frame_ring.h"
#include "hikcamare.hpp"

namespace
{
    enum class ReadMode
    {
        Latest, // 只处理最新一帧（实时性优先，允许跳帧）
        Next    // 逐帧处理（按序号顺序，不跳帧）
    };

    struct Options
    {
        // 环形队列槽位数。必须小于 buffers：否则队列能占满整个缓冲区池，
        // 驱动拿不到空闲缓冲就会停止出图。
        unsigned slots = 6;
        unsigned buffers = 8; // 注册给驱动的缓冲区数量
        double seconds = 0;   // 0 = 等到按键
        ReadMode mode = ReadMode::Next;
        unsigned work_ms = 0; // 模拟处理耗时
        std::vector<std::string> sns;
    };

    // 消费者线程：取走一帧、独占地用、用完自动归还
    class FrameConsumer
    {
    public:
        FrameConsumer(std::shared_ptr<pv::FrameRing> ring, std::string name, ReadMode mode, unsigned work_ms)
            : ring_(std::move(ring)), name_(std::move(name)), mode_(mode), work_ms_(work_ms)
        {
        }

        ~FrameConsumer() { stop(); }

        void start()
        {
            running_.store(true);
            thread_ = std::thread([this] { run(); });
        }

        void stop()
        {
            running_.store(false);
            if (thread_.joinable())
                thread_.join();
        }

        uint64_t frames() const { return frames_.load(); }
        uint64_t skipped() const { return skipped_.load(); }
        uint64_t lastSeq() const { return last_seq_.load(); }
        uint64_t checksum() const { return checksum_.load(); }
        const std::string &name() const { return name_; }

    private:
        void run()
        {
            uint64_t cursor = 0;

            while (running_.load())
            {
                // 唯一所有权在这里转移：离开作用域即归还驱动缓存
                pv::FramePtr frame =
                    mode_ == ReadMode::Latest ? ring_->takeLatest() : ring_->takeNext(cursor);
                if (!frame)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }

                // 真正的视觉处理直接读 frame->data()，零拷贝
                uint64_t checksum = 0;
                const uint8_t *pixels = frame->data();
                const size_t size = frame->size();
                const size_t stride = size > 64 ? size / 64 : 1;
                for (size_t i = 0; i < size; i += stride)
                    checksum = checksum * 131 + pixels[i];

                if (work_ms_ > 0)
                    std::this_thread::sleep_for(std::chrono::milliseconds(work_ms_));

                const uint64_t seq = frame->seq();
                // 无论 takeLatest 还是 takeNext，序号跳变都说明中间那些帧已被覆盖
                const uint64_t previous = last_seq_.load(std::memory_order_relaxed);
                if (previous != 0 && seq > previous + 1)
                    skipped_.fetch_add(seq - previous - 1, std::memory_order_relaxed);

                checksum_.store(checksum, std::memory_order_relaxed);
                last_seq_.store(seq, std::memory_order_relaxed);
                frames_.fetch_add(1, std::memory_order_relaxed);
            }
        }

        std::shared_ptr<pv::FrameRing> ring_;
        std::string name_;
        ReadMode mode_ = ReadMode::Next;
        unsigned work_ms_ = 0;
        std::thread thread_;
        std::atomic<bool> running_{false};
        std::atomic<uint64_t> frames_{0};
        std::atomic<uint64_t> skipped_{0};
        std::atomic<uint64_t> last_seq_{0};
        std::atomic<uint64_t> checksum_{0};
    };

    std::vector<std::string> ReadSerialNumbers(const Options &options)
    {
        if (!options.sns.empty())
            return options.sns;

        std::vector<std::string> list;
        printf("\nEnter camera SN(s), one per line (empty line to finish):\n");
        while (true)
        {
            std::string line;
            if (!std::getline(std::cin, line) || line.empty())
                break;
            list.push_back(line);
        }
        return list;
    }

    ReadMode ParseMode(const char *value)
    {
        return (value && std::strcmp(value, "latest") == 0) ? ReadMode::Latest : ReadMode::Next;
    }
} // namespace

int main(int argc, char **argv)
{
    Options options;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--slots" && i + 1 < argc)
            options.slots = static_cast<unsigned>(std::atoi(argv[++i]));
        else if (arg == "--buffers" && i + 1 < argc)
            options.buffers = static_cast<unsigned>(std::atoi(argv[++i]));
        else if (arg == "--seconds" && i + 1 < argc)
            options.seconds = std::atof(argv[++i]);
        else if (arg == "--mode" && i + 1 < argc)
            options.mode = ParseMode(argv[++i]);
        else if (arg == "--work-ms" && i + 1 < argc)
            options.work_ms = static_cast<unsigned>(std::atoi(argv[++i]));
        else if (arg == "--sn" && i + 1 < argc)
            options.sns.emplace_back(argv[++i]);
    }

    printf("=====================================================\n");
    printf("  photonvision publisher (camera -> ring buffer)\n");
    printf("=====================================================\n");

    if (options.slots >= options.buffers)
        printf("WARNING: --slots (%u) >= --buffers (%u): 队列可能占满缓冲区池导致出图停顿\n", options.slots,
               options.buffers);

    auto runtime = hikcamare::MvsRuntime::acquire();
    if (!runtime)
    {
        printf("MV_CC_Initialize fail\n");
        return 1;
    }

    const hikcamare::DeviceList devices(MV_USB_DEVICE | MV_GIGE_DEVICE);
    if (devices.result() != MV_OK || devices.count() == 0)
    {
        printf("enum devices fail or no device (ret=0x%x, num=%u)\n", devices.result(), devices.count());
        return 1;
    }

    printf("=== Found %u device(s) ===\n", devices.count());
    for (unsigned i = 0; i < devices.count(); ++i)
    {
        const MV_CC_DEVICE_INFO *info = devices.at(i);
        printf("[%u] Name: %-16s  SN: %s\n", i, hikcamare::DeviceList::NameOf(info).c_str(),
               hikcamare::DeviceList::SerialOf(info).c_str());
    }

    const std::vector<std::string> sns = ReadSerialNumbers(options);
    if (sns.empty())
    {
        printf("No SN entered, exit.\n");
        return 1;
    }

    struct CameraContext
    {
        std::shared_ptr<pv::FrameRing> ring;
        std::unique_ptr<FrameConsumer> consumer;
        hikcamare::HikCamare camera;
    };

    std::vector<std::unique_ptr<CameraContext>> cameras;
    for (const std::string &sn : sns)
    {
        auto context = std::make_unique<CameraContext>();
        context->camera = hikcamare::HikCamare(sn);

        // 帧的唯一去向：环形队列（一帧只能被一个消费者取走，故只建一个）
        context->ring = std::make_shared<pv::FrameRing>(options.slots);
        context->consumer =
            std::make_unique<FrameConsumer>(context->ring, sn + "/consumer", options.mode, options.work_ms);

        const int nRet = context->camera.activate(devices, context->ring, {options.buffers});
        if (nRet != MV_OK)
        {
            printf("activate %s fail! [0x%x]\n", sn.c_str(), nRet);
            continue;
        }

        if (context->camera.start() != MV_OK)
        {
            printf("start %s fail!\n", sn.c_str());
            context->camera.deactivate();
            continue;
        }

        context->consumer->start();
        cameras.push_back(std::move(context));
    }

    if (cameras.empty())
    {
        printf("No camera started, exit.\n");
        return 1;
    }

    printf("\n=== running: %zu camera(s), mode=%s. %s ===\n", cameras.size(),
           options.mode == ReadMode::Latest ? "latest" : "next",
           options.seconds > 0 ? "auto-stop by --seconds" : "press any key to stop");

    const auto start_time = std::chrono::steady_clock::now();
    const auto deadline = start_time + std::chrono::milliseconds(static_cast<int64_t>(options.seconds * 1000));
    auto last_report = start_time;
    std::vector<uint64_t> last_published(cameras.size(), 0);

    while (true)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        const auto now = std::chrono::steady_clock::now();

        if (options.seconds > 0 && now >= deadline)
            break;
        if (options.seconds <= 0 && _kbhit())
        {
            _getch();
            break;
        }

        if (now - last_report >= std::chrono::seconds(1))
        {
            const double dt = std::chrono::duration<double>(now - last_report).count();
            printf("t=%5.1fs\n", std::chrono::duration<double>(now - start_time).count());

            for (size_t i = 0; i < cameras.size(); ++i)
            {
                const auto &camera = *cameras[i];
                const uint64_t published = camera.ring->published();
                const double fps = dt > 0 ? static_cast<double>(published - last_published[i]) / dt : 0.0;
                last_published[i] = published;

                printf("  [cam %zu] fps=%-6.1f published=%-8llu buffered=%-3zu in_flight=%-3zu | %s=%llu skipped=%llu\n",
                       i, fps, (unsigned long long)published, camera.ring->buffered(), camera.camera.framesInFlight(),
                       camera.consumer->name().c_str(), (unsigned long long)camera.consumer->frames(),
                       (unsigned long long)camera.consumer->skipped());
            }
            fflush(stdout);
            last_report = now;
        }
    }

    printf("\n=== stopping ===\n");
    for (auto &camera : cameras)
    {
        camera->consumer->stop();    // 先停消费者：释放它手里的那一帧
        camera->ring->clear();       // 归还队列里剩下的帧（必须在停流前）
        camera->camera.stop();       // 停流（此时已没有在途帧）
        camera->camera.deactivate(); // 注销缓冲区 → 关设备
    }

    printf("\n=== summary ===\n");
    for (auto &camera : cameras)
    {
        printf("  %-12s published=%-8llu buffered=%-3zu in_flight=%zu\n", camera->camera.serialNumber().c_str(),
               (unsigned long long)camera->ring->published(), camera->ring->buffered(),
               camera->camera.framesInFlight());
        printf("    %-20s frames=%-8llu skipped=%-8llu last_seq=%llu checksum=0x%llx\n",
               camera->consumer->name().c_str(), (unsigned long long)camera->consumer->frames(),
               (unsigned long long)camera->consumer->skipped(), (unsigned long long)camera->consumer->lastSeq(),
               (unsigned long long)camera->consumer->checksum());
    }

    return 0;
}
