#include "RBFNetwork.h"
#include <random>
#include <cmath>
#include <algorithm>

RBFNetwork::RBFNetwork(int input_dim, int hidden_num)
    : input_dim(input_dim), hidden_num(hidden_num) {
    // 初始化参数
    eta_w = 0.3;
    eta_c = 0.1;
    eta_b = 0.1;

    // 初始化权重和参数
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(-1.0, 1.0);

    weights.resize(hidden_num);
    centers.resize(hidden_num * input_dim);
    widths.resize(hidden_num);

    for (int i = 0; i < hidden_num; i++) {
        weights[i] = dis(gen);
        widths[i] = 1.0;
        for (int j = 0; j < input_dim; j++) {
            centers[i * input_dim + j] = dis(gen);
        }
    }
}

// RBF径向基函数（高斯函数）
double RBFNetwork::gaussianRBF(const std::vector<double>& x, int center_idx) {
    double distance = 0.0;
    for (int i = 0; i < input_dim; i++) {
        double diff = x[i] - centers[center_idx * input_dim + i];
        distance += diff * diff;
    }
    return exp(-distance / (2 * widths[center_idx] * widths[center_idx]));
}

// 前向计算
double RBFNetwork::forward(const std::vector<double>& x) {
    double output = 0.0;
    for (int i = 0; i < hidden_num; i++) {
        output += weights[i] * gaussianRBF(x, i);
    }
    return output;
}

// 获取隐层输出
std::vector<double> RBFNetwork::getHiddenOutputs(const std::vector<double>& x) {
    std::vector<double> h(hidden_num);
    for (int i = 0; i < hidden_num; i++) {
        h[i] = gaussianRBF(x, i);
    }
    return h;
}

// 更新权重（基于梯度下降）
void RBFNetwork::updateWeights(const std::vector<double>& h, double error, double learning_factor) {
    for (int i = 0; i < hidden_num; i++) {
        weights[i] += eta_w * error * h[i];
    }
}

// 更新中心和宽度
void RBFNetwork::updateCentersWidths(const std::vector<double>& x, const std::vector<double>& h,
    double error, const std::vector<double>& weights_grad) {
    for (int i = 0; i < hidden_num; i++) {
        for (int j = 0; j < input_dim; j++) {
            double diff = x[j] - centers[i * input_dim + j];
            centers[i * input_dim + j] += eta_c * error * weights[i] * h[i] *
                diff / (widths[i] * widths[i]);
        }
        // 宽度更新（补上正确的距离项）
        double dist_sq = 0.0;
        for (int j = 0; j < input_dim; j++) {
            double diff = x[j] - centers[i * input_dim + j];
            dist_sq += diff * diff;
        }

        widths[i] += eta_b * error * weights[i] * h[i] * dist_sq / (widths[i] * widths[i] * widths[i]);
        widths[i] = std::max(widths[i], 0.1);  // 防止宽度过小
    }
}