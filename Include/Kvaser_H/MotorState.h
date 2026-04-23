#ifndef MOTOR_STATE_H
#define MOTOR_STATE_H

#include <atomic>
#include <mutex>

struct MotorTelemetry {
    std::atomic<double> position{ 0.0 };   // 度
    std::atomic<double> velocity{ 0.0 };   // 度/秒
    // 可添加更多字段（力矩、状态等）
    std::atomic<bool> valid{ false };      // 是否收到过有效数据
};

#endif
