#include "frame_ring.h"

#include <mutex>
#include <vector>

namespace pv
{
    struct FrameRing::Impl
    {
        explicit Impl(size_t slot_count) : slots(slot_count) {}

        mutable std::mutex mtx;
        std::vector<FramePtr> slots;
        size_t write = 0;
        uint64_t published = 0;
    };

    FrameRing::FrameRing(size_t slot_count)
        : impl_(std::make_unique<Impl>(slot_count < 2 ? 2 : slot_count))
    {
    }

    FrameRing::~FrameRing() = default;

    void FrameRing::publish(FramePtr frame)
    {
        if (!frame)
            return;

        std::lock_guard<std::mutex> lk(impl_->mtx);
        // 覆盖旧帧：赋值先析构槽位里原来的帧，那块像素当场交还驱动
        impl_->slots[impl_->write] = std::move(frame);
        impl_->write = (impl_->write + 1) % impl_->slots.size();
        ++impl_->published;
    }

    FramePtr FrameRing::takeLatest()
    {
        std::lock_guard<std::mutex> lk(impl_->mtx);

        size_t best = impl_->slots.size();
        for (size_t i = 0; i < impl_->slots.size(); ++i)
        {
            const FramePtr &frame = impl_->slots[i];
            if (frame && (best == impl_->slots.size() || frame->seq() > impl_->slots[best]->seq()))
                best = i;
        }

        if (best == impl_->slots.size())
            return nullptr;
        return std::move(impl_->slots[best]);
    }

    FramePtr FrameRing::takeNext(uint64_t &cursor)
    {
        std::lock_guard<std::mutex> lk(impl_->mtx);

        size_t best = impl_->slots.size();
        for (size_t i = 0; i < impl_->slots.size(); ++i)
        {
            const FramePtr &frame = impl_->slots[i];
            if (!frame || frame->seq() <= cursor)
                continue;
            if (best == impl_->slots.size() || frame->seq() < impl_->slots[best]->seq())
                best = i;
        }

        if (best == impl_->slots.size())
            return nullptr;

        cursor = impl_->slots[best]->seq();
        return std::move(impl_->slots[best]);
    }

    uint64_t FrameRing::published() const
    {
        std::lock_guard<std::mutex> lk(impl_->mtx);
        return impl_->published;
    }

    size_t FrameRing::slotCount() const
    {
        return impl_->slots.size();
    }

    size_t FrameRing::buffered() const
    {
        std::lock_guard<std::mutex> lk(impl_->mtx);

        size_t count = 0;
        for (const FramePtr &frame : impl_->slots)
        {
            if (frame)
                ++count;
        }
        return count;
    }

    void FrameRing::clear()
    {
        std::vector<FramePtr> dropped;
        {
            std::lock_guard<std::mutex> lk(impl_->mtx);
            // 移出临界区再析构：像素归还（FreeImageBuffer）可能较慢，不要占着队列锁
            dropped.swap(impl_->slots);
            impl_->slots.resize(dropped.size());
            impl_->write = 0;
        }
        dropped.clear();
    }
} // namespace pv
