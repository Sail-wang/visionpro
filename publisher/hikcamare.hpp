#pragma once
#ifndef HIKCAMARE_HPP
#define HIKCAMARE_HPP

#include <functional>
#include <memory>
#include <string>

#include "MvCameraControl.h"

// 前向声明，避免 zenoh 头文件传染到所有包含本头文件的编译单元
namespace zenoh
{
    class Publisher;
}

namespace hikcamare
{
    // 回调上下文（实现细节，供 ImageCallback 和 HikCamare 共享）
    struct CbContext
    {
        zenoh::Publisher *publisher;
        std::string cam_name;
        uint64_t timestamp_increment_ns;  // DeviceTimestampIncrement: ns per tick
        uint64_t timeoffset_ns;           // 将设备 tick 转为 Unix 纳秒的偏移量
    };

    class HikCamare
    {
    public:
        HikCamare() = default;
        HikCamare(std::string sn) : sn_code(std::move(sn)) {}
        ~HikCamare();

        // 移动语义：必须手动置空 raw handle，否则移后源析构会销毁设备
        HikCamare(HikCamare &&other) noexcept
            : handle(other.handle)
            , publisher(std::move(other.publisher))
            , timeoffset_ns(other.timeoffset_ns)
            , timestamp_increment_ns(other.timestamp_increment_ns)
            , sn_code(std::move(other.sn_code))
            , cam_name(std::move(other.cam_name))
            , cb_ctx_(std::move(other.cb_ctx_))
            , state(other.state)
        {
            other.handle = nullptr;
            other.state = 0;
        }

        HikCamare &operator=(HikCamare &&other) noexcept
        {
            if (this != &other)
            {
                deactive();
                handle = other.handle;
                publisher = std::move(other.publisher);
                timeoffset_ns = other.timeoffset_ns;
                timestamp_increment_ns = other.timestamp_increment_ns;
                sn_code = std::move(other.sn_code);
                cam_name = std::move(other.cam_name);
                cb_ctx_ = std::move(other.cb_ctx_);
                state = other.state;
                other.handle = nullptr;
                other.state = 0;
            }
            return *this;
        }

        int active(const MV_CC_DEVICE_INFO_LIST &devList,
                   std::function<zenoh::Publisher(std::string)> getPublisher);
        int start();
        int stop();
        int deactive();

        void debug() const;

    private:
        void *handle = nullptr;
        std::unique_ptr<zenoh::Publisher> publisher;
        uint64_t timestamp_increment_ns = 0;  // DeviceTimestampIncrement
        uint64_t timeoffset_ns = 0;           // Unix 纳秒偏移量

        std::string sn_code;
        std::string cam_name;

        std::unique_ptr<CbContext> cb_ctx_;
        uint8_t state = 0;
    };
}

#endif // HIKCAMARE_HPP