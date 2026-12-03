#pragma once
#ifndef PHOTONVISION_PROTOCOL_H
#define PHOTONVISION_PROTOCOL_H

// ============================================================
// 帧的数据协议（跨模块共享的唯一来源）
//
// 设计原则：
//   * 只有数据结构与像素编码，不依赖相机 SDK、不依赖传输层。
//   * 像素用 unique_ptr 独占持有：一份像素在同一时刻只有一个所有者，
//     传递 FramePtr 就是移动，零复制、零原子操作、零手动释放。
//   * "帧还活着"等价于"像素不会被驱动复用"，因此读者不需要加锁、
//     不需要校验撕裂，也不可能读到悬空内存。
//   * 若将来需要多个读者同时持有同一帧，把 FramePtr 改成 shared_ptr 即可。
// ============================================================

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>

namespace pv
{
    inline constexpr size_t kFrameIdChars = 64;

    // 像素编码。与具体相机 SDK 的枚举解耦，相机层负责转换。
    enum class PixelEncoding : uint32_t
    {
        Mono8 = 0,
        Rgb8,
        Bgr8,
        BayerRggb8,
        BayerBggr8,
        BayerGrbg8,
        BayerGbrg8,
        Unknown
    };

    // 一帧的描述信息。相机内参等等价信息随帧一起发布，不需要独立的 camera_info 通道。
    struct FrameMeta
    {
        uint64_t seq = 0;       // 全局帧序号，从 1 开始
        uint64_t device_ts_ns = 0;
        uint64_t host_ts_ns = 0;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t step = 0;      // 行字节数
        uint32_t size = 0;      // 有效像素字节数
        PixelEncoding encoding = PixelEncoding::Unknown;
        uint32_t frame_num = 0; // 相机自身的帧号
        char frame_id[kFrameIdChars] = {};
    };

    // 像素的所有权凭证：持有它期间，这块内存不会被释放、也不会被驱动复用。
    // 由相机层实现（例如"析构时把 MVS 缓存交还驱动"），协议层只认这个接口。
    class PixelLease
    {
    public:
        virtual ~PixelLease() = default;

        const uint8_t *data() const noexcept { return data_; }
        size_t size() const noexcept { return size_; }

    protected:
        const uint8_t *data_ = nullptr;
        size_t size_ = 0;
    };

    using PixelLeasePtr = std::unique_ptr<PixelLease>;

    // 不可变帧：独占自己那份像素的所有权，只能移动、不能拷贝。
    class Frame
    {
    public:
        Frame(FrameMeta meta, PixelLeasePtr lease) noexcept : meta_(meta), lease_(std::move(lease)) {}

        const FrameMeta &meta() const noexcept { return meta_; }
        const uint8_t *data() const noexcept { return lease_ ? lease_->data() : nullptr; }
        size_t size() const noexcept { return lease_ ? lease_->size() : 0; }
        uint64_t seq() const noexcept { return meta_.seq; }
        PixelEncoding encoding() const noexcept { return meta_.encoding; }

    private:
        FrameMeta meta_;
        PixelLeasePtr lease_;
    };

    // 帧的唯一句柄：传递即所有权转移
    using FramePtr = std::unique_ptr<const Frame>;

} // namespace pv

#endif // PHOTONVISION_PROTOCOL_H
