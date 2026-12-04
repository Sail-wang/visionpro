#include "frame_hub.h"

#include <utility>

namespace pv
{
    namespace
    {
        void bump_peak(std::atomic<uint32_t> &peak, uint32_t value)
        {
            uint32_t cur = peak.load(std::memory_order_relaxed);
            while (value > cur && !peak.compare_exchange_weak(cur, value, std::memory_order_relaxed))
                ;
        }
    } // namespace

    // 消费者手里的帧的伴随令牌：析构时向 hub 记账。
    struct FrameHub::Token
    {
        FrameHub *hub;
        FramePtr frame;
    };

    FrameHub::FrameHub(size_t slot_count)
        : slot_count_(slot_count < 2 ? 2 : (slot_count > kMaxSlots ? kMaxSlots : slot_count))
    {
    }

    FrameHub::~FrameHub()
    {
        clear();
    }

    void FrameHub::publish(FramePtr frame) noexcept
    {
        if (!frame)
            return;
        if (closed_.load(std::memory_order_acquire))
        {
            rejected_.fetch_add(1, std::memory_order_relaxed);
            return; // frame 在此析构 → 归还驱动
        }

        // 单写者。持有 mtx_ 只为与 take() 的"校验 seq + 拷贝句柄"互斥（几十 ns，无系统调用）；
        // PixelLease 的析构（可能调用 SDK）在锁外。
        const uint64_t seq = write_seq_.load(std::memory_order_relaxed) + 1;
        Slot &slot = slots_[seq % slot_count_];

        FramePtr old;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            old = std::move(slot.frame);
            slot.frame = std::move(frame);
            if (old && !slot.taken)
                overwritten_.fetch_add(1, std::memory_order_relaxed);
            slot.taken = false;
            slot.seq = seq;
            write_seq_.store(seq, std::memory_order_release);
        }
        if (old)
            in_flight_.fetch_sub(1, std::memory_order_relaxed);

        in_flight_.fetch_add(1, std::memory_order_relaxed);
        bump_peak(peak_in_flight_, in_flight_.load(std::memory_order_relaxed));
        published_.fetch_add(1, std::memory_order_relaxed);

        // old 在通知之后、锁外析构：若是最后一个引用则 PixelLease 归还 SDK 缓存
        {
            std::lock_guard<std::mutex> lk(mtx_);
        }
        cv_.notify_all();
    }

    FramePtr FrameHub::track(FramePtr frame)
    {
        if (!frame)
            return nullptr;
        auto *token = new Token{this, std::move(frame)};
        in_flight_.fetch_add(1, std::memory_order_relaxed);
        bump_peak(peak_in_flight_, in_flight_.load(std::memory_order_relaxed));
        std::shared_ptr<Token> owner(token, [](Token *t) {
            t->hub->release();
            delete t;
        });
        return FramePtr(owner, owner->frame.get());
    }

    void FrameHub::release()
    {
        in_flight_.fetch_sub(1, std::memory_order_relaxed);
    }

    FramePtr FrameHub::Cursor::take(std::chrono::milliseconds timeout)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        std::unique_lock<std::mutex> lk(hub_.mtx_);
        for (;;)
        {
            const uint64_t w = hub_.write_seq_.load(std::memory_order_acquire);
            if (mode_ == Mode::LatestOnly && w > next_seq_)
            {
                skipped_ += w - next_seq_;
                next_seq_ = w;
            }
            if (w >= next_seq_)
            {
                for (;;)
                {
                    Slot &slot = hub_.slots_[next_seq_ % hub_.slot_count_];
                    if (slot.seq == next_seq_ && slot.frame)
                    {
                        FramePtr frame = slot.frame; // 拷贝 shared_ptr（持锁，与 publish 互斥）
                        slot.taken = true;
                        ++next_seq_;
                        lk.unlock();
                        return hub_.track(std::move(frame));
                    }
                    // 该帧已被覆盖：跳到最旧可用
                    uint64_t oldest = w >= hub_.slot_count_ ? w - hub_.slot_count_ + 1 : 1;
                    if (oldest <= next_seq_)
                        oldest = next_seq_ + 1;
                    skipped_ += oldest - next_seq_;
                    next_seq_ = oldest;
                    if (next_seq_ > w)
                        break;
                }
            }
            if (hub_.closed_.load(std::memory_order_acquire))
                return nullptr;
            if (hub_.cv_.wait_until(lk, deadline) == std::cv_status::timeout)
            {
                // 超时前再检查一次，避免丢掉刚到的帧
                if (hub_.write_seq_.load(std::memory_order_acquire) < next_seq_)
                    return nullptr;
            }
        }
    }

    void FrameHub::clear()
    {
        std::array<FramePtr, kMaxSlots> dropped{};
        {
            std::lock_guard<std::mutex> lk(mtx_);
            for (size_t i = 0; i < slot_count_; ++i)
            {
                dropped[i] = std::move(slots_[i].frame);
                if (dropped[i])
                    in_flight_.fetch_sub(1, std::memory_order_relaxed);
                slots_[i].seq = 0;
            }
        }
        // 锁外析构：PixelLease 归还可能调用 SDK
        for (auto &f : dropped)
            f.reset();
    }

    void FrameHub::close()
    {
        closed_.store(true, std::memory_order_release);
        clear(); // 关闭即释放槽内帧：等待的 Cursor 醒来后 take 返回 nullptr
        {
            std::lock_guard<std::mutex> lk(mtx_);
        }
        cv_.notify_all();
    }

    void FrameHub::reopen()
    {
        closed_.store(false, std::memory_order_release);
    }

    HubStats FrameHub::stats() const
    {
        HubStats s;
        s.published = published_.load(std::memory_order_relaxed);
        s.overwritten = overwritten_.load(std::memory_order_relaxed);
        s.rejected = rejected_.load(std::memory_order_relaxed);
        s.in_flight = in_flight_.load(std::memory_order_relaxed);
        s.peak_in_flight = peak_in_flight_.load(std::memory_order_relaxed);
        return s;
    }
} // namespace pv
