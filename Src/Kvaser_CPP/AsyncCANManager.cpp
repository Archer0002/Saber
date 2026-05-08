#include "AsyncCANManager.h"
#include <chrono>
#include <thread>

AsyncCANManager::AsyncCANManager(KvaserLeg* kvaser, uint8_t knee_id, uint8_t ankle_id)
    : kvaser_(kvaser), motor_knee_(knee_id), motor_ankle_(ankle_id) {
}

AsyncCANManager::~AsyncCANManager() { stop(); }

bool AsyncCANManager::start(double request_rate_hz) {
    if (running_) return false;
    request_interval_ms_ = 1000.0 / request_rate_hz;
    running_ = true;
    worker_ = std::thread(&AsyncCANManager::workerThread, this);
    return true;
}

void AsyncCANManager::stop() {
    running_ = false;
    if (worker_.joinable()) worker_.join();
}

void AsyncCANManager::sendStateRequest(uint8_t motor_id, uint8_t cmd) {
    CANMessage tx;
    tx.COB_ID = motor_id;
    tx.DLC = 1;
    tx.Byte[0] = cmd;
    for (int i = 1; i < 8; ++i) tx.Byte[i] = 0;
    kvaser_->canSendQuick(tx);  // 非阻塞发送
}

bool AsyncCANManager::receiveAndUpdate() {
    CANMessage rx;
    rx.COB_ID = 0;   // 接收任何ID
    rx.DLC = 8;

    // 非阻塞尝试接收，立即返回
    if (kvaser_->canReceiveQuick(rx) != EXIT_SUCCESS)
        return false;

    // 根据 CAN ID 和第一个字节（命令码）判断是哪个电机的什么数据
    uint8_t motor = static_cast<uint8_t>(rx.COB_ID);
    uint8_t cmd = rx.Byte[0];    // 响应帧第一个字节通常是原命令码

    // 位置响应 (命令0x08)
    if (cmd == 0x08) {
        int32_t cnt = rx.byte2int(1);
        double pos_deg = (static_cast<double>(cnt) / 262144.0) * 360.0;
        if (motor == motor_knee_) {
            knee_state_.position.store(pos_deg);
            knee_state_.valid.store(true);
        }
        else if (motor == motor_ankle_) {
            ankle_state_.position.store(pos_deg);
            ankle_state_.valid.store(true);
        }
    }
    // 速度响应 (命令0x06)
    else if (cmd == 0x06) {
        int32_t vel_cnt = rx.byte2int(1);
        double vel_degps = (static_cast<double>(vel_cnt) / 100.0 / Gear_Ratio) * 360.0;
        if (motor == motor_knee_) {
            knee_state_.velocity.store(vel_degps);
            knee_state_.valid.store(true);
        }
        else if (motor == motor_ankle_) {
            ankle_state_.velocity.store(vel_degps);
            ankle_state_.valid.store(true);
        }
    }
    // 可扩展其他响应（力矩、状态等）

    return true;
}

void AsyncCANManager::workerThread() {
    // 使用高精度计时器控制请求频率
    auto next_request = std::chrono::steady_clock::now();

    while (running_) {
        // ---- 发送状态请求（位置和速度）----
        sendStateRequest(motor_knee_, 0x08);   // 请求位置
        sendStateRequest(motor_knee_, 0x06);   // 请求速度
        sendStateRequest(motor_ankle_, 0x08);
        sendStateRequest(motor_ankle_, 0x06);

        // ---- 持续接收响应，直到没有新数据（或超时）----
        auto recv_start = std::chrono::steady_clock::now();
        while (std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - recv_start).count() < request_interval_ms_ * 0.8) {
            receiveAndUpdate();
            std::this_thread::yield(); // 避免忙等占用过高CPU
        }

        // ---- 控制请求频率（保留小数毫秒精度，避免逐次截断造成累积误差）----
        next_request += std::chrono::milliseconds(static_cast<int>(request_interval_ms_));
        std::this_thread::sleep_until(next_request);
    }
}