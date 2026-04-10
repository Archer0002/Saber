#ifndef RBFNETWORK_H
#define RBFNETWORK_H

#include <vector>

class RBFNetwork {
private:
    int input_dim;      // 输入维度
    int hidden_num;     // 隐层节点数
    std::vector<double> centers;  // RBF中心
    std::vector<double> widths;   // RBF宽度
    std::vector<double> weights;  // 输出权重
    double eta_w;       // 权重学习率
    double eta_c;       // 中心学习率
    double eta_b;       // 宽度学习率

public:
    RBFNetwork(int input_dim = 1, int hidden_num = 5);

    // RBF径向基函数（高斯函数）
    double gaussianRBF(const std::vector<double>& x, int center_idx);

    // 前向计算
    double forward(const std::vector<double>& x);

    // 获取隐层输出
    std::vector<double> getHiddenOutputs(const std::vector<double>& x);

    // 更新权重（基于梯度下降）
    void updateWeights(const std::vector<double>& h, double error, double learning_factor = 1.0);

    // 更新中心和宽度
    void updateCentersWidths(const std::vector<double>& x, const std::vector<double>& h,
        double error, const std::vector<double>& weights_grad);

    // 获取权重
    std::vector<double> getWeights() const { return weights; }

    // 设置学习率
    void setLearningRates(double w, double c, double b) {
        eta_w = w;
        eta_c = c;
        eta_b = b;
    }
};

#endif // RBFNETWORK_H
