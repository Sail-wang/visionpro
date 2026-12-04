#include "platform.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <timeapi.h>
#else
#include <pthread.h>
#include <time.h>
#endif

namespace pv::platform
{
    void setThreadName(const std::string &name)
    {
#if defined(_WIN32)
        std::wstring wide(name.begin(), name.end());
        SetThreadDescription(GetCurrentThread(), wide.c_str());
#else
        const std::string truncated = name.substr(0, 15);
        pthread_setname_np(pthread_self(), truncated.c_str());
#endif
    }

    TimerResolution::TimerResolution()
    {
#if defined(_WIN32)
        active_ = timeBeginPeriod(1) == TIMERR_NOERROR;
#else
        active_ = true;
#endif
    }

    TimerResolution::~TimerResolution()
    {
#if defined(_WIN32)
        if (active_)
            timeEndPeriod(1);
#endif
    }
} // namespace pv::platform
