#ifndef HIGHPRECISIONTIMER_H
#define HIGHPRECISIONTIMER_H

#include <chrono>
#include <thread>

class HighPrecisionTimer
{
public:
    using Clock = std::chrono::high_resolution_clock;
    using TimePoint = std::chrono::time_point<Clock>;
    using Duration = std::chrono::duration<double>;

    HighPrecisionTimer();

    void reset();  // 重命名 start 为 reset，更符合语义
    double elapsed() const;
    void sleepFor(double seconds);
    void sleepUntil(double targetTime);

private:
    TimePoint startTime_;
};

#endif // HIGHPRECISIONTIMER_H
