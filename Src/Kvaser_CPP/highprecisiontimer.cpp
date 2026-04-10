#include "HighPrecisionTimer.h"
#include <iostream>

HighPrecisionTimer::HighPrecisionTimer()
{
    reset();
}

void HighPrecisionTimer::reset()
{
    startTime_ = Clock::now();
}

double HighPrecisionTimer::elapsed() const
{
    auto now = Clock::now();
    Duration duration = now - startTime_;
    return duration.count();
}

void HighPrecisionTimer::sleepFor(double seconds)
{
    if (seconds <= 0) return;

    auto start = Clock::now();
    auto target = start + Duration(seconds);

    // 对于较长的休眠时间，使用线程休眠
    if (seconds > 0.005) { // 5ms 以上
        std::this_thread::sleep_for(Duration(seconds * 0.9));
    }

    // 忙等待剩余时间以达到更高精度
    while (Clock::now() < target) {
        std::this_thread::yield();
    }
}

void HighPrecisionTimer::sleepUntil(double targetTime)
{
    auto now = Clock::now();
    auto target = startTime_ + Duration(targetTime);

    if (target > now) {
        auto sleepDuration = target - now;
        sleepFor(std::chrono::duration<double>(sleepDuration).count());
    }
}
