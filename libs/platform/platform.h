#pragma once
#ifndef PV_PLATFORM_THREAD_H
#define PV_PLATFORM_THREAD_H

// 平台相关：线程命名、定时精度、时钟。业务代码不出现 #ifdef _WIN32。

#include <chrono>
#include <cstdint>
#include <string>

namespace pv::platform
{
    // 给当前线程命名（Windows: SetThreadDescription；Linux: pthread_setname_np，截到 15 字符）
    void setThreadName(const std::string &name);

    // Windows 上 sleep_for(1ms) 默认可能是 15.6 ms；RAII 对象在生命周期内把计时精度提到 1 ms。
    class TimerResolution
    {
    public:
        TimerResolution();
        ~TimerResolution();
        TimerResolution(const TimerResolution &) = delete;
        TimerResolution &operator=(const TimerResolution &) = delete;

    private:
        bool active_ = false;
    };

    // Unix ns（UTC），等价于 CLOCK_REALTIME / system_clock
    inline uint64_t unixNowNs()
    {
        using namespace std::chrono;
        return static_cast<uint64_t>(duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count());
    }

    // 单调 ns，用于测间隔
    inline uint64_t steadyNowNs()
    {
        using namespace std::chrono;
        return static_cast<uint64_t>(duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count());
    }
} // namespace pv::platform

#endif // PV_PLATFORM_THREAD_H
