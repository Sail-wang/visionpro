#pragma once
#ifndef PV_SLAM_BOUNDED_QUEUE_H
#define PV_SLAM_BOUNDED_QUEUE_H

// ============================================================
// BoundedQueue（30-slam.md §4）：MPSC 有界队列，mutex + deque + condvar。
//   * DropPolicy::DropOldest：满则丢最旧（tags / imu / odom 都用这个，丢弃计数进遥测）
//   * 不用无锁队列：争用可忽略，可读性优先。
// ============================================================

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <utility>

namespace pv::slam
{
    enum class DropPolicy
    {
        DropOldest,
        RejectNewest,
    };

    template <typename T>
    class BoundedQueue
    {
    public:
        explicit BoundedQueue(size_t capacity, DropPolicy policy = DropPolicy::DropOldest)
            : capacity_(capacity ? capacity : 1), policy_(policy)
        {
        }

        // 返回 false 表示本条被拒（RejectNewest 满时）；DropOldest 总是接收，可能丢最旧
        bool push(T &&v)
        {
            std::lock_guard<std::mutex> lk(mtx_);
            bool accepted = true;
            if (q_.size() >= capacity_)
            {
                if (policy_ == DropPolicy::RejectNewest)
                {
                    ++rejected_;
                    return false;
                }
                q_.pop_front();
                ++dropped_;
                accepted = true;
            }
            q_.push_back(std::move(v));
            cv_.notify_one();
            return accepted;
        }

        bool pop(T &out, std::chrono::milliseconds timeout)
        {
            std::unique_lock<std::mutex> lk(mtx_);
            if (!cv_.wait_for(lk, timeout, [this] { return !q_.empty(); }))
                return false;
            out = std::move(q_.front());
            q_.pop_front();
            return true;
        }

        size_t depth() const
        {
            std::lock_guard<std::mutex> lk(mtx_);
            return q_.size();
        }
        uint64_t dropped() const
        {
            std::lock_guard<std::mutex> lk(mtx_);
            return dropped_;
        }
        uint64_t rejected() const
        {
            std::lock_guard<std::mutex> lk(mtx_);
            return rejected_;
        }
        void clear()
        {
            std::lock_guard<std::mutex> lk(mtx_);
            q_.clear();
        }

    private:
        mutable std::mutex mtx_;
        std::condition_variable cv_;
        std::deque<T> q_;
        const size_t capacity_;
        const DropPolicy policy_;
        uint64_t dropped_ = 0;
        uint64_t rejected_ = 0;
    };
} // namespace pv::slam

#endif // PV_SLAM_BOUNDED_QUEUE_H
