#ifndef RBFADAPTIVECONTROLLER_H
#define RBFADAPTIVECONTROLLER_H

#include "RBFNetwork.h"
#include <vector>
#include "KvaserLeg.h"

class RBFAdaptiveController {
private:
    RBFNetwork rbf;          // RBF神经网络

    // 控制器参数
    double lambda;           // 滑模面参数
    double gamma;            // 自适应增益
    double k;                // 滑模面增益 (k > 0)
    double eta;              // 符号函数增益（鲁棒项）
    double ki;               // 积分增益

    // 历史值
    double last_error;
    double integral_error;
    double last_theta;

    // 限制
    double max_Torque;
    double min_Torque;

    //滤波参数
    double alpha_filter = 0.1;  // 滤波系数 (0-1)，越小滤波越强
    double filtered_vel = 0;    // 滤波后的速度
    double last_filtered_vel = 0;

public:
    RBFAdaptiveController(int rbf_hidden_num = 7, double k = 20.0,
        double lambda = 10.0, double gamma = 0.1, double eta = 0.5);

    // 设置滤波参数
    void setFilterParam(double alpha) { alpha_filter = alpha; }


    // 计算控制量
    double computeControl(double desired_theta, double desired_omega,
        double desired_alpha, double dt, double current_theta, double current_omega);

    // 更新RBF网络权重
    void updateRBF(const std::vector<double>& input, double sliding_surface,
        double control, double dt);

    // 扭矩限制
    double clampTorque(double Torque);

    // 获取性能指标
    double getError() const { return last_error; }
    double getIntegralError() const { return integral_error; }

    // 重置
    void reset();

    // 设置控制器参数
    void setControllerParams(double new_k, 
        double new_lambda, double new_gamma) {
        k = new_k;
        lambda = new_lambda;
        gamma = new_gamma;
    }

    // 获取RBF权重
    std::vector<double> getRBFWeights() const { return rbf.getWeights(); }
};

#endif // RBFADAPTIVECONTROLLER_H
