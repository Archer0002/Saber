#include "RBFAdaptiveController.h"
#include <cmath>
#include <algorithm>

// 符号函数（或直接使用标准库 std::copysign）
inline double sign(double x) {
    return (x > 0) - (x < 0);
}

// 饱和函数
inline double sat(double s, double phi) {
    if (std::abs(s) < phi) return s / phi;
    return sign(s);
}

RBFAdaptiveController::RBFAdaptiveController(int rbf_hidden_num,
    double k, double lambda, double gamma, double eta, double phi, double angleMax, double omegaMax)
    : rbf(3, rbf_hidden_num),  // 输入：误差、误差导数、控制量
	k(k), lambda(lambda), gamma(gamma), eta(eta), phi(phi), angleMax(angleMax), omegaMax(omegaMax),
	last_error(0), integral_error(0), s_current(0), last_f_hat(0), last_u_equivalent(0), last_u_compensation(0), last_u_robust(0),
    max_Torque(110.0), min_Torque(-110.0) {

    rbf.setLearningRates(0.2, 0.02, 0.02);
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

    // 滑模面
    double s = lambda * error + error_derivative;
    s_current = s;
    // RBF输入：误差相关特征
    //std::vector<double> rbf_input = { error, error_derivative, s };
    //归一化RBF输入，避免激活函数饱和
    std::vector<double> rbf_input = {
    error / angleMax,           // 归一化到[-1,1]，除以角度的最大值
    error_derivative / omegaMax, // 根据最大角速度调整
    s / (lambda * angleMax + omegaMax)               // 滑模面归一化
    };

    // RBF估计的不确定性/扰动
    double f_hat = rbf.forward(rbf_input);
    last_f_hat = f_hat;
    // ----- 滑模控制律 -----
    // u = desired_alpha + lambda*edot + k*s - f_hat + η * sign(s)
    double u_equivalent = lambda * error_derivative + k * s;
    double u_compensation = -f_hat;                     // RBF 补偿
    double u_robust = eta * sat(s, phi);                // 鲁棒项 (使用饱和函数)

    double u_total = u_equivalent + u_compensation + u_robust;

	last_u_equivalent = u_equivalent;
	last_u_compensation = u_compensation;
	last_u_robust = u_robust;

    // 力矩限制
    u_total = clampTorque(u_total);

    // 更新RBF网络（在线学习）
    updateRBF(rbf_input, s, dt);
    // 更新历史变量 (用于监视)
    last_error = error;
    // 计算误差积分（用于监控）
    integral_error += error * dt;

    return u_total;
}

// 更新RBF网络权重
void RBFAdaptiveController::updateRBF(const std::vector<double>& input, double sliding_surface,
    double dt) {
    // 获取隐层输出
    std::vector<double> h = rbf.getHiddenOutputs(input);

    // 计算自适应律（基于Lyapunov稳定性分析）dot_W = -gamma * s * h(x)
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
    s_current = 0;
}