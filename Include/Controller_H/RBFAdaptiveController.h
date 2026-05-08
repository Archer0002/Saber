#ifndef RBFADAPTIVECONTROLLER_H
#define RBFADAPTIVECONTROLLER_H

#include "RBFNetwork.h"
#include <vector>
#include "KvaserLeg.h"

class RBFAdaptiveController {
private:
    RBFNetwork rbf;          // RBF神经网络

    // 控制器参数
    double lambda;           // 滑模面系数 (s = lambda*e + edot)
    double gamma;            // 自适应增益(权重更新律)
    double k;                // 滑模面增益 (k > 0)，滑模面比例增益 (等效控制中的 k*s)
    double eta;              // 符号函数增益（鲁棒项），鲁棒切换项增益 (η * sign(s))
    double phi;              // 边界层厚度 (用于饱和函数替代 sign)
	double angleMax;          // 角度最大值（用于输入归一化）
	double omegaMax;          // 角速度最大值（用于输入归一化）

    // 历史值
    double last_error;
    double integral_error;
    double s_current;        // 当前滑模面值
    double last_f_hat;
	double last_u_equivalent;// 上次等效控制量
	double last_u_compensation;// 上次RBF补偿量
	double last_u_robust;// 上次鲁棒控制量

    // 限制
    double max_Torque;
    double min_Torque;

    //滤波参数
    double alpha_filter = 0.1;  // 滤波系数 (0-1)，越小滤波越强
    double filtered_vel = 0;    // 滤波后的速度
    double last_filtered_vel = 0;

public:
    RBFAdaptiveController(int rbf_hidden_num = 7, double k = 20.0,
        double lambda = 10.0, double gamma = 0.1, double eta = 0.5, double phi = 0.05,
        double angleMax = 60, double omegaMax = 300);

    // 设置滤波参数
    void setFilterParam(double alpha) { alpha_filter = alpha; }

	// 获取RBF补偿估计值
    double getLastFhat() const { return last_f_hat; }
	// 获取控制量的等效控制部分
    double getLast_u_equivalent() const { return last_u_equivalent; }
	// 获取控制量的RBF补偿部分
	double getLast_u_compensation() const { return last_u_compensation; }
	// 获取控制量的鲁棒部分
	double getLast_u_robust() const { return last_u_robust; }
    // 计算控制量
    double computeControl(double desired_theta, double desired_omega,
        double desired_alpha, double dt, double current_theta, double current_omega);

    // 更新RBF网络权重
    void updateRBF(const std::vector<double>& input, double sliding_surface,
        double dt);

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
