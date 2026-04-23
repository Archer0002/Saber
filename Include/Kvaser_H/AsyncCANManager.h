#ifndef ASYNC_CAN_MANAGER_H
#define ASYNC_CAN_MANAGER_H

#include <atomic>
#include <thread>
#include <memory>
#include "KvaserLeg.h"
#include "MotorState.h"

class AsyncCANManager {
public:
    AsyncCANManager(KvaserLeg* kvaser, uint8_t motor_id_knee, uint8_t motor_id_ankle);
    ~AsyncCANManager();

    // 启动/停止后台线程
    bool start(double request_rate_hz = 200.0);   // request_rate_hz: 状态请求频率
    void stop();

    // 主线程读取最新状态（非阻塞）
    double getKneePosition() const { return knee_state_.position.load(); }
    double getKneeVelocity() const { return knee_state_.velocity.load(); }
    double getAnklePosition() const { return ankle_state_.position.load(); }
    double getAnkleVelocity() const { return ankle_state_.velocity.load(); }

    bool isKneeValid() const { return knee_state_.valid.load(); }
    bool isAnkleValid() const { return ankle_state_.valid.load(); }

private:
    void workerThread();                      // 后台线程主循环
    void sendStateRequest(uint8_t motor_id, uint8_t cmd); // 发送请求（位置0x08,速度0x06）
    bool receiveAndUpdate();                  // 接收一帧并更新状态

    KvaserLeg* kvaser_;
    uint8_t motor_knee_;
    uint8_t motor_ankle_;

    MotorTelemetry knee_state_;
    MotorTelemetry ankle_state_;

    std::atomic<bool> running_{ false };
    std::thread worker_;

    double request_interval_ms_;              // 请求间隔（毫秒）
};

#endif