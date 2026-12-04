#pragma once
#ifndef PHOTONVISION_PROTOCOL_H
#define PHOTONVISION_PROTOCOL_H

// ============================================================
// 帧的数据协议（跨模块共享的唯一来源）
//
// 设计原则：
//   * 只有数据结构与像素编码，不依赖相机 SDK、不依赖传输层。
//   * 像素用 shared_ptr 共享只读：一份像素可以被 ≤3 条管线同时借用，
//     最后一个 FramePtr 析构时才归还驱动，零复制、零手动释放。
//   * "帧还活着"等价于"像素不会被驱动复用"，因此读者不需要加锁、
//     不需要校验撕裂，也不可能读到悬空内存。
//   * 扇出经环形 FrameHub（frame_hub.h）：单写者、每消费者一个只读游标。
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

    // 不可变帧：持有自己那份像素的所有权，只能移动、不能拷贝。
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

    // 帧的共享只读句柄：最后一个引用释放时像素才归还驱动（RAII）。
    // 由相机层用 shared_ptr 构造（deleter 负责归还），消费者只拷贝句柄。
    using FramePtr = std::shared_ptr<const Frame>;

    // 便捷构造：把 lease 包装成可共享的只读帧
    inline FramePtr makeFrame(FrameMeta meta, PixelLeasePtr lease)
    {
        return FramePtr(new Frame(std::move(meta), std::move(lease)));
    }

} // namespace pv

#endif // PHOTONVISION_PROTOCOL_H
