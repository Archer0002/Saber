#include "RBFAdaptiveController.h"
#include <algorithm>

RBFAdaptiveController::RBFAdaptiveController(int rbf_hidden_num,
    double k, double lambda, double gamma, double eta)
    : rbf(3, rbf_hidden_num),  // 输入：误差、误差导数、控制量
    k(k), lambda(lambda), gamma(gamma), eta(eta),
    last_error(0), ki(0.4), integral_error(0), last_theta(0),
    max_Torque(80.0), min_Torque(-80.0) {

    rbf.setLearningRates(0.3, 0.03, 0.03);
}

// 计算控制量
double RBFAdaptiveController::computeControl(double desired_theta, double desired_omega,
    double desired_alpha, double dt, double current_theta, double current_omega) {

    // 计算误差
    double error = desired_theta - current_theta;

    // 对测量速度进行低通滤波
    //filtered_vel = alpha_filter * current_omega + (1 - alpha_filter) * last_filtered_vel;
    //last_filtered_vel = filtered_vel;
    //double error_derivative = desired_omega - filtered_vel;  // 使用滤波后的速度
    double error_derivative = desired_omega - current_omega;

    // 计算误差积分（用于监控）
    integral_error += error * dt;

    // 滑模面
    double s = lambda * error + error_derivative + ki * integral_error;

    // RBF输入：误差相关特征
    //std::vector<double> rbf_input = { error, error_derivative, s };
    //归一化RBF输入，避免激活函数饱和
    std::vector<double> rbf_input = {
    error / 90.0,           // 归一化到[-1,1]
    error_derivative / (45 * 3.14159265358979323846), // 根据最大角速度调整
    s / (lambda * 90 + 45 * 3.14159265358979323846)               // 滑模面归一化
    };

    // RBF估计的不确定性/扰动
    double f_hat = rbf.forward(rbf_input);

    // 计算名义控制量（PD控制 + 前馈补偿）
    //double u_nominal = kp * error + kd * error_derivative +
    //    desired_alpha;  // 前馈加速度项

    // 自适应补偿控制
    //double u_adaptive = f_hat;

    // 总控制量
    //饱和函数
    double phi = 0.2;  // 边界层厚度
    //double sat = s / phi;
    //if (sat > 1.0) sat = 1.0;
    //else if (sat < -1.0) sat = -1.0;
    // 使用带符号函数的完整控制律：
    //double u_total = desired_alpha + lambda * error_derivative 
    //    - f_hat + eta * (s > 0 ? 1.0 : (s < 0 ? -1.0 : 0.0));
    // 使用饱和函数代替符号函数的完整控制律：
    double u_total = desired_alpha + lambda * error_derivative + k * s
        - f_hat + eta * std::tanh(s / phi);

    // 力矩限制
    u_total = clampTorque(u_total);

    // 更新RBF网络（在线学习）
    updateRBF(rbf_input, s, u_total, dt);

    last_error = error;
    last_theta = current_theta;

    return u_total;
}

// 更新RBF网络权重
void RBFAdaptiveController::updateRBF(const std::vector<double>& input, double sliding_surface,
    double control, double dt) {
    // 获取隐层输出
    std::vector<double> h = rbf.getHiddenOutputs(input);

    // 计算自适应律（基于Lyapunov稳定性分析）
    double adaptive_law = -gamma * sliding_surface;

    // 更新权重
    rbf.updateWeights(h, adaptive_law, dt);
}

// 扭矩限制
double RBFAdaptiveController::clampTorque(double Torque) {
    if (Torque > max_Torque) return max_Torque;
    if (Torque < min_Torque) return min_Torque;
    return Torque;
}


// 重置
void RBFAdaptiveController::reset() {
    last_error = 0;
    integral_error = 0;
    last_theta = 0;
}