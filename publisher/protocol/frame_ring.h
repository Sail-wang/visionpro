#pragma once
#ifndef PHOTONVISION_FRAME_RING_H
#define PHOTONVISION_FRAME_RING_H

// ============================================================
// 最简单的线程安全环形队列
//
//   * 槽位是 std::unique_ptr<const Frame>：写方移动进去，读者移动出来，
//     全程零复制、零原子操作。
//   * 一把互斥量保护写指针与槽位，不做无锁、不支持跨进程。
//   * 写满后覆盖最旧的一帧：被覆盖的 unique_ptr 析构，像素立刻交还驱动；
//     被读者取走的帧则已离开队列，驱动同样拿不回去。
//   * 取走语义（take）：一帧只能被一个读者持有，因此队列天然只服务单消费者。
// ============================================================

#include <cstddef>
#include <cstdint>
#include <memory>

#include "frame_sink.h"

namespace pv
{
    class FrameRing final : public FrameSink
    {
    public:
        // 槽位过少没有意义，构造时会被抬到 2
        explicit FrameRing(size_t slot_count);
        ~FrameRing() override;

        FrameRing(const FrameRing &) = delete;
        FrameRing &operator=(const FrameRing &) = delete;

        // 写入下一个槽位，覆盖该槽位上的旧帧
        void publish(FramePtr frame) override;

        // 取走最新一帧（槽位随即清空）；队列为空返回 nullptr
        FramePtr takeLatest();

        // 取走序号大于 cursor 的最旧一帧，并把 cursor 推进到它的序号；
        // 已被覆盖的帧会被跳过。没有新帧返回 nullptr。
        FramePtr takeNext(uint64_t &cursor);

        uint64_t published() const;
        size_t slotCount() const;
        // 当前槽位里可取的帧数
        size_t buffered() const;

        // 丢弃队列里的所有帧（像素立刻归还）。停流前调用，避免带着在途帧关设备。
        void clear();

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };
} // namespace pv

#endif // PHOTONVISION_FRAME_RING_H
