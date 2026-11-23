#pragma once
#include <chrono>
#include <cstdint>
#include "hr_error.hpp"
#include "hr_store.hpp"
namespace hr::device
{

#define UTIL_CHECK_TIMEOUT(timer, timeout_ms) \
    if ((timer).IsTimeout(timeout_ms))        \
    {                                         \
        return hr::error::HR_TIMEOUT_CODE;    \
    }
#define UTIL_CHECK_SIGNAL(signal)                         \
    if (hr::store::StoreFactory::GetState()->GetSignal()) \
    {                                                     \
        return hr::error::HR_STOP_SIGNAL_CODE;            \
    }

    // 用来计算超时时间
    class Timer
    {
        std::chrono::_V2::system_clock::time_point start_time = std::chrono::high_resolution_clock::now();

    public:
        int64_t GetRunTimeMs()
        {
            return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now() - start_time).count();
        }

        bool IsTimeout(uint64_t timeout_ms)
        {
            return GetRunTimeMs() > timeout_ms;
        }

        void Reset()
        {
            start_time = std::chrono::high_resolution_clock::now();
        }
    };

}