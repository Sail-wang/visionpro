#pragma once
#ifndef PHOTONVISION_FRAME_HUB_H
#define PHOTONVISION_FRAME_HUB_H

// ============================================================
// 环形 FrameHub：单写者、多读者，固定槽位
//
//   * 槽位是 std::array<Slot, 8>，运行期有效长度 slot_count ≤ 8，无堆分配。
//   * 槽里存的是 FramePtr（shared_ptr），不是像素：覆盖时被换出的旧句柄在锁外
//     析构，若是最后一个引用，PixelLease 的 RAII 把缓存归还驱动。
//   * 写者只有一个（相机 SDK 回调串行）；读者只前进自己的游标，不改槽。
//   * 每个消费者一个 Cursor：LatestOnly 直接跳到最新（允许跳帧），Sequential 逐帧，
//     落后超过 slot_count 时跳到最旧可用并计 skipped。
//   * 不变量：slot_count < SDK 缓冲节点数。hub 最多占 slot_count 个节点，每个
//     消费者手里最多 1 个，驱动始终有空闲节点可 DMA。
//
// 线程归属：publish() 只在相机回调线程调用；Cursor::take() 在各自管线线程调用；
// clear()/close() 在控制线程调用。Cursor 必须先于 FrameHub 销毁。
// ============================================================

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>

#include "frame_sink.h"

namespace pv
{
    struct HubStats
    {
        uint64_t published = 0;     // publish 总次数
        uint64_t overwritten = 0;   // 被覆盖时没有任何读者取过的帧数
        uint64_t rejected = 0;      // 关闭状态下被丢弃的帧
        uint32_t in_flight = 0;     // 当前被持有的 FramePtr 数（槽内 + 消费者手里）
        uint32_t peak_in_flight = 0;
    };

    class FrameHub final : public FrameSink
    {
    public:
        static constexpr size_t kMaxSlots = 8;

        // slot_count 会被夹到 [2, kMaxSlots]
        explicit FrameHub(size_t slot_count);
        ~FrameHub() override;

        FrameHub(const FrameHub &) = delete;
        FrameHub &operator=(const FrameHub &) = delete;

        // 相机回调线程：绝不阻塞。把帧放入下一个槽，唤醒等待的 Cursor。
        void publish(FramePtr frame) noexcept override;

        // 控制线程：释放槽内所有帧（像素归还驱动）。消费者手里的帧不受影响。
        void clear();
        // 控制线程：停止接收新帧并唤醒所有等待的 Cursor（take 返回 nullptr）。
        void close();
        // 控制线程：恢复接收新帧。游标落后会自动跳到最旧可用。
        void reopen();

        size_t slots() const { return slot_count_; }
        bool closed() const { return closed_.load(std::memory_order_acquire); }
        uint64_t lastSeq() const { return write_seq_.load(std::memory_order_acquire); }
        HubStats stats() const;

        class Cursor
        {
        public:
            enum class Mode
            {
                LatestOnly,  // 只看最新（实时管线，允许跳帧）
                Sequential   // 逐帧（录制 / 基准）
            };

            Cursor(FrameHub &hub, Mode mode) : hub_(hub), mode_(mode) {}
            ~Cursor() = default;
            Cursor(const Cursor &) = delete;
            Cursor &operator=(const Cursor &) = delete;

            // 阻塞等待下一帧；超时或 hub 已关闭且无新帧时返回 nullptr
            FramePtr take(std::chrono::milliseconds timeout);
            uint64_t skipped() const { return skipped_; }
            Mode mode() const { return mode_; }
            FrameHub &hub() { return hub_; }

        private:
            FrameHub &hub_;
            Mode mode_;
            uint64_t next_seq_ = 1;
            uint64_t skipped_ = 0;
        };

    private:
        // 槽位由 mtx_ 保护：publish() 持锁做"换帧 + 写 seq"，take() 持锁做"校验 seq + 拷贝句柄"。
        // 两段都是几十纳秒、不调用 SDK；PixelLease 析构一律在锁外。
        struct Slot
        {
            FramePtr frame;
            uint64_t seq = 0;
            bool taken = false;
        };

        struct Token;

        FramePtr track(FramePtr frame);
        void release();

        std::array<Slot, kMaxSlots> slots_{};
        const size_t slot_count_;
        std::atomic<uint64_t> write_seq_{0};
        std::atomic<bool> closed_{false};

        mutable std::mutex mtx_; // 保护槽位 + 等待条件
        std::condition_variable cv_;

        std::atomic<uint64_t> published_{0};
        std::atomic<uint64_t> overwritten_{0};
        std::atomic<uint64_t> rejected_{0};
        std::atomic<uint32_t> in_flight_{0};
        std::atomic<uint32_t> peak_in_flight_{0};
    };
} // namespace pv

#endif // PHOTONVISION_FRAME_HUB_H
