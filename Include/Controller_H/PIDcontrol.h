#ifndef PID_control_H
#define PID_contro_H

class PIDController {
public:
    /**
     * PID控制器构造函数
     * @param kp 比例系数
     * @param ki 积分系数
     * @param kd 微分系数
     * @param maxOutput 最大输出值
     * @param minOutput 最小输出值
     * @param maxIntegral 积分项最大值
     * @param minIntegral 积分项最小值
     */
    PIDController(double kp, double ki, double kd,
        double maxOutput = 1000.0, double minOutput = -1000.0,
        double maxIntegral = 1000.0, double minIntegral = -1000.0);

    /**
     * 位置式PID计算
     * @param setpoint 目标值
     * @param processVariable 当前测量值
     * @param dt 时间间隔(秒)
     * @return 计算出的控制量
     */
    double computePosition(double setpoint, double processVariable, double dt);

    ///**
    // * 增量式PID计算
    // * @param setpoint 目标值
    // * @param processVariable 当前测量值
    // * @param dt 时间间隔(秒)
    // * @return 控制量的增量
    // */
    //double computeIncrement(double setpoint, double processVariable, double dt);

    /**
     * 重置PID控制器状态
     */
    void reset();

    /**
     * 设置PID参数
     * @param kp 比例系数
     * @param ki 积分系数
     * @param kd 微分系数
     */
    void setPID(double kp, double ki, double kd);

    /**
     * 设置输出限幅
     * @param maxOutput 最大输出值
     * @param minOutput 最小输出值
     */
    void setOutputLimits(double maxOutput, double minOutput);

    /**
     * 设置积分限幅
     * @param maxIntegral 积分项最大值
     * @param minIntegral 积分项最小值
     */
    void setIntegralLimits(double maxIntegral, double minIntegral);

    /**
     * 获取当前PID参数
     */
    void getPID(double& kp, double& ki, double& kd) const;

    /**
     * 获取当前积分项值
     */
    double getIntegral() const;

private:
    // PID参数
    double kp_;  // 比例系数
    double ki_;  // 积分系数
    double kd_;  // 微分系数

    // 输出限幅
    double maxOutput_;
    double minOutput_;

    // 积分限幅
    double maxIntegral_;
    double minIntegral_;

    // 状态变量
    double error_;           // 当前误差
    double prevError_;       // 上一次误差
    double prevPrevError_;   // 上上次误差
    double integral_;        // 积分项
    double output_;          // 输出值
};

#endif // PID_CONTROLLER_H  