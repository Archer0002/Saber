#include "PIDcontrol.h"
#include <iostream>

// PID控制器构造函数
PIDController::PIDController(double kp, double ki, double kd,
    double maxOutput, double minOutput,
    double maxIntegral, double minIntegral)
    : kp_(kp), ki_(ki), kd_(kd),
    maxOutput_(maxOutput), minOutput_(minOutput),
    maxIntegral_(maxIntegral), minIntegral_(minIntegral),
    error_(0.0), prevError_(0.0), prevPrevError_(0.0),
    integral_(0.0), output_(0.0) {}

// 位置式PID计算
double PIDController::computePosition(double setpoint, double processVariable, double dt) {
    // 计算误差
    error_ = setpoint - processVariable;

    // 计算积分项并应用积分限幅
    integral_ += error_ * dt;
    if (integral_ > maxIntegral_) integral_ = maxIntegral_;
    if (integral_ < minIntegral_) integral_ = minIntegral_;

    // 计算微分项(带低通滤波)
    double derivative = (error_ - prevError_) / dt;

    // 计算PID输出
    output_ = kp_ * error_ + ki_ * integral_ + kd_ * derivative;

    // 应用输出限幅
    if (output_ > maxOutput_) output_ = maxOutput_;
    if (output_ < minOutput_) output_ = minOutput_;

    // 保存当前误差用于下次计算
    prevError_ = error_;
    //std::cout <<output_<<","<< error_ << "," << kp_ * error_ << "," << ki_ * integral_ << "," << kd_ * derivative << std::endl;

    return output_;
}

//// 增量式PID计算
//double PIDController::computeIncrement(double setpoint, double processVariable, double dt) {
//    // 计算误差
//    error_ = setpoint - processVariable;
//
//    // 计算控制量增量
//    double increment = kp_ * (error_ - prevError_) +
//        ki_ * error_ * dt +
//        kd_ * (error_ - 2 * prevError_ + prevPrevError_) / dt;
//
//    // 保存误差用于下次计算
//    prevPrevError_ = prevError_;
//    prevError_ = error_;
//
//    // 计算新的输出并应用限幅
//    output_ += increment;
//    if (output_ > maxOutput_) output_ = maxOutput_;
//    if (output_ < minOutput_) output_ = minOutput_;
//
//    return increment;
//}

// 重置PID控制器状态
void PIDController::reset() {
    error_ = 0.0;
    prevError_ = 0.0;
    prevPrevError_ = 0.0;
    integral_ = 0.0;
    output_ = 0.0;
}

// 设置PID参数
void PIDController::setPID(double kp, double ki, double kd) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

// 设置输出限幅
void PIDController::setOutputLimits(double maxOutput, double minOutput) {
    maxOutput_ = maxOutput;
    minOutput_ = minOutput;

    // 确保当前输出在新的限幅范围内
    if (output_ > maxOutput_) output_ = maxOutput_;
    if (output_ < minOutput_) output_ = minOutput_;
}

// 设置积分限幅
void PIDController::setIntegralLimits(double maxIntegral, double minIntegral) {
    maxIntegral_ = maxIntegral;
    minIntegral_ = minIntegral;

    // 确保当前积分项在新的限幅范围内
    if (integral_ > maxIntegral_) integral_ = maxIntegral_;
    if (integral_ < minIntegral_) integral_ = minIntegral_;
}

// 获取当前PID参数
void PIDController::getPID(double& kp, double& ki, double& kd) const {
    kp = kp_;
    ki = ki_;
    kd = kd_;
}

// 获取当前积分项值
double PIDController::getIntegral() const {
    return integral_;
}