
/*====================================系统集成控制测试======================================*/

#include <atomic>
#include "TcpService.h"
#include "UdpService.h"
#include "MedianFilter.h"
#include <mutex>
#include <unordered_map>
#include <memory>
#include "sensor_data_queue.h"
#include "Linear_Mapping.h"
#include <math.h>

#ifdef _WIN32
#include <windows.h>
#include <conio.h>      // _kbhit
#endif

/*===================================================================================================*/

#include <iostream>
#include <chrono>
#include <thread>
#include <fstream>  // 添加文件操作头文件
#include <string> // 包含 <string> 头文件以使用 std::to_string
#include <cmath>   // 用于幂运算函数 pow()
#include "PIDcontrol.h"
#include "KvaserLeg.h"
#include "HighPrecisionTimer.h"
#include "RBFAdaptiveController.h"
#include "AsyncCANManager.h"
#include <sstream>
#include <vector>
#include <algorithm>
#include <iomanip>
#include <stdexcept>

using namespace std;

#include <ctime>          // std::tm, localtime_s, std::strftime
#include <mmsystem.h>
#pragma comment(lib, "winmm.lib")

/*=============================================传感器======================================================*/

// 全局对象,用于映射关节角度
AngleMapper g_kneeMapper;
AngleMapper g_ankleMapper;

// 原子变量
std::atomic<float> g_kneeAngle{ 0.0f };
std::atomic<float> g_ankleAngle{ 0.0f };

MedianFilter<double> AngleMedianFilter(9);//对大腿角度中值滤波
MedianFilter<double> VelMedianFilter(9);//对大腿角速度中值滤波
LowPassFilter AngleLPFilter(0.02);//对大腿角度的低通滤波
LowPassFilter VelLPFilter(0.02);//对大腿角速度的低通滤波

LowPassFilter KneeLPFilter(0.03);//对膝关节角度的低通滤波
LowPassFilter AnkleLPFilter(0.03);//对踝关节角度的低通滤波

LowPassFilter omega_knee_filter(0.02);   // 角速度滤波，时间常数 0.02s
//LowPassFilter alpha_knee_filter(0.03);   // 角加速度滤波，时间常数 0.03s
LowPassFilter omega_ankle_filter(0.02);
//LowPassFilter alpha_ankle_filter(0.03);
/*==================================================================================================*/

// 行走状态枚举
enum class WalkState {
    Walking,    // 行走中
    Stopped     // 停止
};

// 每个设备的状态信息
struct WalkStateInfo {
    WalkState state = WalkState::Walking;   // 初始假设行走（可根据实际情况调整）
    int holdCount = 0;                      // 连续低于阈值的计数（停止检测用）
    int startHoldCount = 0;                 // 连续高于阈值的计数（启动检测用）
    double stopTimestamp = 0.0;             // 停止事件发生的时间戳
    double startTimestamp = 0.0;            // 启动事件发生的时间戳
};

// 全局状态映射（支持多设备）
std::unordered_map<std::string, WalkStateInfo> g_walkStates;
std::mutex g_walkMutex;                     // 保护状态访问（虽然消费者单线程，但保留用于扩展）

// 检测参数
const float VEL_THRESHOLD = 5.0f;           // 角速度阈值（°/s）
const int STOP_HOLD_COUNT = 50;             // 停止所需连续低于阈值的点数
const int START_HOLD_COUNT = 20;            // 启动所需连续高于阈值的点数

/*==================================================================================================*/
constexpr double PI = 3.14159265358979323846;
float AngleX_max = 10;
float AngleX_min = -40;
float VelX_max = 50;
float VelX_min = -100;
//变换参数计算
float scale_param = fabsf(VelX_max - VelX_min) / fabsf(AngleX_max - AngleX_min);
float shift_angle_param = -(AngleX_max + AngleX_min) / 2;
float shift_vel_param = -(VelX_max + VelX_min) / 2;
//定义全局步态相位（原子操作，线程安全）
std::atomic<float> gait_phase{ 0.0f };

/*==================================================================================================*/

// 全局运行标志
atomic<bool> running(true);

atomic<bool> button(false);

// 消费者对象（全局，便于回调访问）
unique_ptr<SensorDataConsumer> g_consumer;


// 文件写入相关（在消费者线程中使用，无需额外锁）
ofstream g_csvFile;
once_flag g_fileInitFlag;
const char* CSV_PATH = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\传感器数据\sensor_data_phase_16.csv)";//保存数据的路径
//const wchar_t* CSV_PATH = LR"(D:\Robotic\下肢假肢\毕业设计\传感器\数据\sensor_data.csv)";//保存数据的路径,使用宽字符路径，防止中文编码错误
const char* Knee_PATH = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\映射的DMP相位轨迹\phase_knee_pro.csv)";
const char* Ankle_PATH = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\映射的DMP相位轨迹\phase_ankle_pro.csv)";


// 队列大小监控周期
const size_t QUEUE_WARN_THRESHOLD = 1000;  // 警告阈值

// 初始化CSV文件（只调用一次）
void initCsvFile() {
    g_csvFile.open(CSV_PATH, std::ios::out | std::ios::trunc);//注意修改文件名以保存旧数据，写入模式为覆盖，若无文件则自动创建"sensor_data.csv"
    //检测文件是否打开
    if (!g_csvFile.is_open()) {
        std::cerr << "文件打开失败！" << std::endl;
    }

    if (g_csvFile.is_open() && g_csvFile.tellp() == 0) {
        // 写入表头（如果文件为空）
        g_csvFile << "Timestamp,DeviceID,AngleX,AngleY,AngleZ,VelX,Phase,kneeAngle,ankleAngle\n";
        cout << "数据文件已创建: " << CSV_PATH << endl;
    }
}

// 消费者处理回调（在消费者线程中执行）
void processSensorData(const SensorData& data) {
    // 初始化CSV文件（线程安全，仅一次）
    call_once(g_fileInitFlag, initCsvFile);

    //计算步态相位
    float angleX_scaled = scale_param * (AngleLPFilter.filter(AngleMedianFilter.update(data.angleX)) + shift_angle_param);
    float velX_scaled = -(VelLPFilter.filter(VelMedianFilter.update(data.velX)) + shift_vel_param);
    gait_phase = atan2(velX_scaled, angleX_scaled);
    //定义归一化步态相位[0,1)
    float gait_phase_norm = (gait_phase / (2 * PI)) + 0.5f;
    if (gait_phase_norm >= 1.0f) gait_phase_norm -= 1.0f;    // 边界处理（通常不会正好等于1）

    // 映射膝关节角度
    
    if (g_kneeMapper.isValid()) {
        g_kneeAngle.store ( - g_kneeMapper.getAngle(gait_phase_norm));
        
    }
    else {
        // 可以打印一次警告，或使用默认值
        static bool knee_warned = false;
        if (!knee_warned) {
            std::cerr << "膝关节曲线未加载，膝关节角度输出为0" << std::endl;
            knee_warned = true;
        }
    }

    // 映射踝关节角度
    
    if (g_ankleMapper.isValid()) {
        g_ankleAngle.store (g_ankleMapper.getAngle(gait_phase_norm));
        
    }
    else {
        // 可以打印一次警告，或使用默认值
        static bool ankle_warned = false;
        if (!ankle_warned) {
            std::cerr << "踝关节曲线未加载，踝关节角度输出为0" << std::endl;
            ankle_warned = true;
        }
    }

    // 行走停止/启动检测
    {
        std::lock_guard<std::mutex> lock(g_walkMutex);
        auto& ws = g_walkStates[data.deviceName];
        float absVel = std::fabs(data.velX);
        float absAngle = std::fabs(data.angleX);

        if (ws.state == WalkState::Walking) {
            // 行走状态：检测是否停止
            if (absVel < VEL_THRESHOLD) {
                ws.holdCount++;
                if ((ws.holdCount >= STOP_HOLD_COUNT) && (absAngle <= 5.0)) {
                    // 停止事件触发
                    ws.state = WalkState::Stopped;
                    ws.stopTimestamp = data.timestamp;
                    std::cout << "[停止] 设备 " << data.deviceName
                        << " 于时间 " << std::fixed << std::setprecision(3) << ws.stopTimestamp
                        << " 停止" << std::endl;
                    button = false;
                    ws.holdCount = 0;
                }
            }
            else {
                // 角速度超过阈值，重置计数器
                ws.holdCount = 0;
            }
        }
        else { // 当前处于停止状态
            // 停止状态：检测是否启动
            if (absVel >= VEL_THRESHOLD) {
                ws.startHoldCount++;
                if (ws.startHoldCount >= START_HOLD_COUNT) {
                    // 启动事件触发
                    ws.state = WalkState::Walking;
                    ws.startTimestamp = data.timestamp;
                    std::cout << "[启动] 设备 " << data.deviceName
                        << " 于时间 " << std::fixed << std::setprecision(3) << ws.startTimestamp
                        << " 启动" << std::endl;
                    button = true;
                    ws.startHoldCount = 0;
                }
            }
            else {
                // 角速度低于阈值，重置启动计数器
                ws.startHoldCount = 0;
            }
        }
    }


    // 写入CSV文件
    if (g_csvFile.is_open()) {
        g_csvFile << std::fixed << std::setprecision(3)
            << data.timestamp << ","
            << data.deviceName << ","
            << data.angleX << ","
            << data.angleY << ","
            << data.angleZ << ","
            << data.velX << ","
            << gait_phase_norm << ","
            << g_kneeAngle << ","
            << g_ankleAngle << "\n";
    }
}


// 服务器数据更新回调（在接收线程中执行）
void updateData(DeviceModel* device) {

    // 快速打包数据入队，不进行任何耗时操作
    SensorData data;
    data.deviceName = device->getDeviceName();


    // 获取当前系统时间戳（秒，带毫秒）
    auto now = chrono::system_clock::now();
    auto now_ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch()).count();
    data.timestamp = static_cast<double>(now_ms) / 1000.0;

    data.angleX = device->getFloat("AngleX");
    data.angleY = device->getFloat("AngleY");
    data.angleZ = device->getFloat("AngleZ");
    data.velX = device->getFloat("AsX");
    // 如果有其他数据也可添加

    g_consumer->pushData(data);

}

// 信号处理函数
#ifdef _WIN32
// Windows 控制台控制事件回调（Ctrl-C、Ctrl-Break、关闭窗口都会进来）
BOOL WINAPI ConsoleHandler(DWORD fdwCtrlType)
{
    switch (fdwCtrlType)
    {
    case CTRL_C_EVENT:
    case CTRL_BREAK_EVENT:
    case CTRL_CLOSE_EVENT:
        std::cout << "接收到停止信号，正在关闭服务器..." << std::endl;
        running = false;          // 让主循环退出
        return TRUE;              // 返回 TRUE 表示“已处理”
    default:
        return FALSE;
    }
}
#endif
/*=======================================传感器============================================================*/

/*=========================================控制系统==========================================================*/
std::string getCurrentTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto now_c = std::chrono::system_clock::to_time_t(now);
    std::tm tm_info;
    localtime_s(&tm_info, &now_c);

    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

    char buffer[26];
    std::strftime(buffer, sizeof(buffer), "%H:%M:%S", &tm_info);
    std::string timestamp(buffer);
    timestamp += "." + std::to_string(ms.count());
    return timestamp;
}


const char* kCsvPath_target_knee = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\控制系统数据集\gait_knee_data_16.csv)";   // 生成的目标数据集
const char* kCsvPath_test_knee = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\控制系统数据集\test_data_knee_16.csv)";   // 生成的测试数据集
const char* kCsvPath_Torque_knee = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\控制系统数据集\Torque_data_knee_16.csv)";   // 生成力矩数据集

const char* kCsvPath_target_ankle = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\控制系统数据集\gait_ankle_data_16.csv)";   // 生成的目标数据集
const char* kCsvPath_test_ankle = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\控制系统数据集\test_data_ankle_16.csv)";   // 生成的测试数据集
const char* kCsvPath_Torque_ankle = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\控制系统数据集\Torque_data_ankle_16.csv)";   // 生成力矩数据集

const char* kCsvPath_Differentiator = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\控制系统数据集\Differentiator_6.csv)";   // 记录后向差分所得出的角速度和角加速度数据集
const char* kCsvPath_ControlValue = R"(D:\Robotic\下肢假肢\毕业设计\系统集成\数据绘图点集\数据点列表\控制系统数据集\ControlValue_4.csv)";   // 记录控制器控制量的各个组成部分的数据集


/*===================================================================================================*/


/*=============================================控制系统======================================================*/

/*==========================================主函数=========================================================*/

int main() {

    KvaserLeg kvaser(0);
    uint8_t motor_knee = 0x01;
    uint8_t motor_ankle = 0x02;
	// 启动异步CAN管理器，持续获取电机状态
    AsyncCANManager canManager(&kvaser, motor_knee, motor_ankle);
    if (!canManager.start(200.0)) {   // 200 Hz 请求频率
        std::cerr << "启动异步CAN管理器失败" << std::endl;
        return 1;
    }

    /*===========================================调整电机校零========================================================*/

    //double knee_pos = 0;//85，相对于出厂设置的角度
    //double ankle_pos = 0;//130，相对于出厂设置的角度
    //kvaser.GetPos(motor_knee, & knee_pos);
    //std::cout << "膝关节角度值：" << knee_pos << std::endl;
    //kvaser.GetPos(motor_ankle, & ankle_pos);
    //std::cout << "踝关节角度值：" << ankle_pos << std::endl;


    //kvaser.SndPosCmd(motor_knee, knee_pos);
    //kvaser.SndPosCmd(motor_ankle, ankle_pos);
    ////设置膝关节零位
    //int32_t target_cnt_knee = (int32_t)((knee_pos / 360) * 262144); // 计算目标cnt
    //int32_t current_offset_knee;
    //int32_t total_offset_knee;
    //if (kvaser.WaitForPosReached(motor_knee, target_cnt_knee)) {
    //    // 到位后设置零位
    //    kvaser.GetPosOffset(motor_knee, & current_offset_knee);
    //    total_offset_knee = target_cnt_knee + current_offset_knee;
    //    kvaser.SetPosOffset(motor_knee, total_offset_knee);
    //    std::cout << "膝关节已设置零位" << std::endl;
    //}
    //else {
    //    std::cout << "膝关节响应超时" << std::endl;
    //}
    ////设置踝关节零位
    //int32_t target_cnt_ankle = (int32_t)((ankle_pos / 360) * 262144); // 计算目标cnt
    //int32_t current_offset_ankle;
    //int32_t total_offset_ankle;
    //if (kvaser.WaitForPosReached(motor_ankle, target_cnt_ankle)) {
    //    // 到位后设置零位
    //    kvaser.GetPosOffset(motor_ankle, &current_offset_ankle);
    //    total_offset_ankle = target_cnt_ankle + current_offset_ankle;
    //    kvaser.SetPosOffset(motor_ankle, total_offset_ankle);
    //    std::cout << "踝关节已设置零位" << std::endl;
    //}
    //else {
    //    std::cout << "踝关节响应超时" << std::endl;
    //}

    //kvaser.StopMotor(motor_knee);
    //kvaser.StopMotor(motor_ankle);

    //kvaser.StoreFlash(motor_knee);
    //kvaser.StoreFlash(motor_ankle);

    //位置校零测试
    //int32_t precnt, offset_cnt;
    //double postPos;
    //kvaser.GetPosCnt(motor_knee, & precnt);

    //kvaser.GetPosOffset(motor_knee, & offset_cnt);
    //
    //
    //std::cout << "计数值：" << precnt << std::endl;
    //
    //std::cout << "偏移值：" << offset_cnt << std::endl;

    //
    //kvaser.GetPos(motor_knee, & postPos);
    //std::cout << "角度值：" << postPos << std::endl;

    /*===================================================================================================*/

    std::ofstream fout1(kCsvPath_target_knee);
    std::ofstream fout2(kCsvPath_test_knee);
    std::ofstream fout3(kCsvPath_Torque_knee);

    std::ofstream fout4(kCsvPath_target_ankle);
    std::ofstream fout5(kCsvPath_test_ankle);
    std::ofstream fout6(kCsvPath_Torque_ankle);

    std::ofstream fout7(kCsvPath_Differentiator);
    std::ofstream fout8(kCsvPath_ControlValue);

    //检测文件
    if (!fout1) {
        std::cerr << "无法创建文件: " << kCsvPath_target_knee << '\n';
        return 1;
    }

    if (!fout2) {
        std::cerr << "无法创建文件: " << kCsvPath_test_knee << '\n';
        return 1;
    }

    if (!fout3) {
        std::cerr << "无法创建文件: " << kCsvPath_Torque_knee << '\n';
        return 1;
    }

    if (!fout4) {
        std::cerr << "无法创建文件: " << kCsvPath_target_ankle << '\n';
        return 1;
    }

    if (!fout5) {
        std::cerr << "无法创建文件: " << kCsvPath_test_ankle << '\n';
        return 1;
    }

    if (!fout6) {
        std::cerr << "无法创建文件: " << kCsvPath_Torque_ankle << '\n';
        return 1;
    }

    if (!fout7) {
        std::cerr << "无法创建文件: " << kCsvPath_Differentiator << '\n';
        return 1;
    }

    if (!fout8) {
        std::cerr << "无法创建文件: " << kCsvPath_ControlValue << '\n';
        return 1;
    }

    // 写表头
    fout1 << "t,y\n";
    fout2 << "t,y\n";
    fout3 << "t,y\n";
    fout4 << "t,y\n";
    fout5 << "t,y\n";
    fout6 << "t,y\n";
    fout7 << "t,omega_knee,omega_ankle\n";
    fout8 << "t,u_equivalent_knee,u_compensation_knee,u_robust_knee,u_equivalent_ankle,u_compensation_ankle,u_robust_ankle\n";

    /*==========================================================================================*/

    timeBeginPeriod(1);                       // ← 1 ms 粒度

    // 1. 初始化定时器
    HighPrecisionTimer timer;

    // 2. 循环配置
    const double targetFrequency = 200.0;       // 目标循环频率：200Hz
    const double interval = 1.0 / targetFrequency;  // 单次循环间隔：5ms（0.005秒）

    /*==========================================================================================*/

    //PID参数配置

    //PIDController PID_knee(0, 0, 0);//初始化
    //PID_knee.setPID(30, 0, 0.5);//设置Kp= 30, Ki = 0, Kd = 0.5
    //PID_knee.setOutputLimits(110, -110);//设置输出限幅

    //PIDController PID_ankle(0, 0, 0);//初始化
    //PID_ankle.setPID(30, 0, 0.5);//设置Kp= 30, Ki = 0, Kd = 0.5
    //PID_ankle.setOutputLimits(110, -110);//设置输出限幅

    /*==========================================================================================*/
    
    //RBF参数配置

    RBFAdaptiveController knee_RBFcontroller(15,     // RBF隐层节点数
        3.0,   // 滑模增益 k
        1.0,   // 滑模面系数 lambda
        0.35,    // 自适应学习率 gamma
        1.0,    // 鲁棒项增益 eta
        0.2,    // 饱和函数边界层 phi
		70,     // 角度最大值（用于输入归一化）
		300      // 角速度最大值（用于输入归一化）
    );
    RBFAdaptiveController ankle_RBFcontroller(15,     // RBF隐层节点数
        2.0,   // 滑模增益 k
        1.0,   // 滑模面系数 lambda
        0.15,    // 自适应学习率 gamma
        1.0,    // 鲁棒项增益 eta
        0.2,    // 饱和函数边界层 phi
		15,     // 角度最大值（用于输入归一化）
		60      // 角速度最大值（用于输入归一化）
    );

    /*==========================================================================================*/

    uint64_t num = 0;//循环计数
    double t = 0;//时间参数

    double target_angle_knee = 0;//膝关节目标角度
	double last_target_angle_knee = 0;//上次膝关节目标角度
    double target_angle_ankle = 0;//踝关节目标角度
	double last_target_angle_ankle = 0;//上次踝关节目标角度
	double target_omega_knee = 0;//膝关节目标角速度
	double last_target_omega_knee = 0;//上次膝关节目标角速度
	double target_omega_ankle = 0;//踝关节目标角速度
	double last_target_omega_ankle = 0;//上次踝关节目标角速度
	double target_alpha_knee = 0;//膝关节目标角加速度
	double target_alpha_ankle = 0;//踝关节目标角加速度

    double current_angle_knee = 0;//膝关节当前角度
    double current_angle_ankle = 0;//踝关节当前角度
	double current_omega_knee = 0;//膝关节当前角速度
	double current_omega_ankle = 0;//踝关节当前角速度

    double Output_knee = 0;//调控膝关节输出值
    double Output_ankle = 0;//调控踝关节输出值

    double current_time = 0.0;
    double last_time = 0.0;
    double det_t = 0.005;

    /*==========================================================================================*/

    /*==========================================================================================*/

    // 注册信号处理
#ifdef _WIN32
    SetConsoleCtrlHandler(ConsoleHandler, TRUE);   // 注册
#endif

    cout << "传感器数据服务器" << endl;
    cout << "选择服务器类型:" << endl;
    cout << "1. TCP服务器" << endl;
    cout << "2. UDP服务器" << endl;
    cout << "请选择 (1/2): ";

    int choice;
    cin >> choice;

    // 创建消费者对象（在服务器启动前）
    g_consumer = make_unique<SensorDataConsumer>(processSensorData);

    // 加载膝关节曲线（两列：phase, angle）
    if (!g_kneeMapper.loadCurveFromFile(Knee_PATH)) {
        std::cerr << "警告：未能加载膝关节曲线，将输出默认值0" << std::endl;
    }

    // 加载踝关节曲线（两列：phase, angle）
    if (!g_ankleMapper.loadCurveFromFile(Ankle_PATH)) {
        std::cerr << "警告：未能加载膝关节曲线，将输出默认值0" << std::endl;
    }

    unique_ptr<TcpService> tcpServer;
    unique_ptr<UdpService> udpServer;

    if (choice == 1) {
        // 创建TCP服务器
        tcpServer = make_unique<TcpService>(1399, updateData);
        if (!tcpServer->start()) {
            cerr << "TCP服务器启动失败" << endl;
            return 1;
        }
        cout << "TCP服务器已启动，按Ctrl+C停止服务器" << endl;
    }
    else if (choice == 2) {
        // 创建UDP服务器
        udpServer = make_unique<UdpService>(1399, updateData);
        if (!udpServer->start()) {
            cerr << "UDP服务器启动失败" << endl;
            return 1;
        }
        cout << "UDP服务器已启动，按Ctrl+C停止服务器" << endl;
    }
    else {
        cerr << "无效的选择" << endl;
        return 1;
    }

    /*==========================================================================================*/

    while (running) {
        
        last_time = timer.elapsed();


        // 缩放得到目标角度
        if (button) {
            float raw_knee = g_kneeAngle.load() - 25;
			float raw_ankle = g_ankleAngle.load();
            target_angle_knee = 1.4 * KneeLPFilter.filter (raw_knee);
            target_angle_ankle = 0.5 * AnkleLPFilter.filter (raw_ankle);
        }
        else {
            target_angle_knee = 0;
            target_angle_ankle = 0;
        }
        /*==========================================================================================*/
        // 原始微分（后向差分）
        target_omega_knee = (target_angle_knee - last_target_angle_knee) / det_t;
        target_omega_ankle = (target_angle_ankle - last_target_angle_ankle) / det_t;
        
		double filtered_omega_knee = omega_knee_filter.filter(target_omega_knee);
		double filtered_omega_ankle = omega_ankle_filter.filter(target_omega_ankle);

        //记录更新的目标角度
        fout7 << std::fixed << std::setprecision(6) << t << ',' << filtered_omega_knee << ',' << filtered_omega_ankle << '\n';

        // 更新上次值
        last_target_angle_knee = target_angle_knee;
        last_target_angle_ankle = target_angle_ankle;
        /*==========================================================================================*/

        current_angle_knee = canManager.getKneePosition();
        current_angle_ankle = canManager.getAnklePosition();
        current_omega_knee = canManager.getKneeVelocity();
        current_omega_ankle = canManager.getAnkleVelocity();

        /*==========================================================================================*/

        // 监控队列大小
        size_t qsize = g_consumer->queueSize();
        if (qsize > QUEUE_WARN_THRESHOLD) {
            cout << "[警告] 数据队列堆积: " << qsize << " 条，可能处理速度不足！" << endl;
        }

        //输出力矩计算

        /*==========================================================================================*/

        //PID计算
        //Output_knee = PID_knee.computePosition(target_angle_knee, current_angle_knee, det_t);
        //Output_ankle = PID_ankle.computePosition(target_angle_ankle, current_angle_ankle, det_t);

        /*==========================================================================================*/
		
        //RBF计算
        Output_knee = knee_RBFcontroller.computeControl (target_angle_knee, target_omega_knee, target_alpha_knee, 
                                                        det_t, current_angle_knee, current_omega_knee);
		Output_ankle = ankle_RBFcontroller.computeControl(target_angle_ankle, target_omega_ankle, target_alpha_ankle,
			                                            det_t, current_angle_ankle, current_omega_ankle);

        /*==========================================================================================*/

        kvaser.SndTrqCmd(motor_knee, Output_knee);
        kvaser.SndTrqCmd(motor_ankle, Output_ankle);

        fout1 << std::fixed << std::setprecision(6) << t << ',' << target_angle_knee << '\n';//记录更新的目标角度
        fout3 << std::fixed << std::setprecision(6) << t << ',' << Output_knee << '\n';//记录更新的输出力矩
        fout2 << std::fixed << std::setprecision(6) << t << ',' << current_angle_knee << '\n';//记录更新的当前角度

        fout4 << std::fixed << std::setprecision(6) << t << ',' << target_angle_ankle << '\n';//记录更新的目标角度
        fout6 << std::fixed << std::setprecision(6) << t << ',' << Output_ankle << '\n';//记录更新的输出力矩
        fout5 << std::fixed << std::setprecision(6) << t << ',' << current_angle_ankle << '\n';//记录更新的当前角度

        static int print_cnt = 0;
        if (++print_cnt >= 200) {
            print_cnt = 0;
            std::cout << "t=" << t << " f_hat=" << knee_RBFcontroller.getLastFhat() << std::endl;
        }
		//记录RBF控制器的各个组成部分
        fout8 << std::fixed << std::setprecision(6) << t << ',' 
                            << knee_RBFcontroller.getLast_u_equivalent() << ','
                            << knee_RBFcontroller.getLast_u_compensation() << ','
                            << knee_RBFcontroller.getLast_u_robust() << ','
                            << ankle_RBFcontroller.getLast_u_equivalent() << ','
                            << ankle_RBFcontroller.getLast_u_compensation() << ','
                            << ankle_RBFcontroller.getLast_u_robust() << '\n';

        /*==========================================================================================*/
        //安全控制
        if (std::abs(target_angle_knee - current_angle_knee) > 40.0) { // 跟踪误差超过40度
            kvaser.StopMotor(motor_knee);
            std::cerr << "Tracking knee error too large! Emergency stop." << std::endl;
            break;
        }

        if (std::abs(target_angle_ankle - current_angle_ankle) > 40.0) { // 跟踪误差超过40度
            kvaser.StopMotor(motor_ankle);
            std::cerr << "Tracking ankle error too large! Emergency stop." << std::endl;
            break;
        }
        /*==========================================================================================*/

        num++;

        // ========== 高精度休眠到下一次循环时间点 ==========
        // 计算下一次循环的目标时间（第N次循环的目标时间 = N * 间隔）
        double nextTargetTime = num * interval;
        // 休眠到目标时间点（关键：避免累计误差）
        timer.sleepUntil(nextTargetTime);

        current_time = timer.elapsed();

        det_t = current_time - last_time;

        t = t + det_t;

    }

    timeEndPeriod(1);//关闭1ms粒度

	canManager.stop();//停止异步CAN管理器

    kvaser.SndPosCmd(motor_knee, 0);
    kvaser.SndPosCmd(motor_ankle, 0);

    if (kvaser.WaitForPosReached(motor_knee, 0)) {
        // 到位后停止电机
        kvaser.StopMotor(motor_knee);
        std::cout << "膝关节电机已停止" << std::endl;
    }
    else {
        std::cout << "响应超时" << std::endl;
    }

    if (kvaser.WaitForPosReached(motor_ankle, 0)) {
        // 到位后停止电机
        kvaser.StopMotor(motor_ankle);
        std::cout << "踝关节电机已停止" << std::endl;
    }
    else {
        std::cout << "响应超时" << std::endl;
    }

    fout1.close();
    fout2.close();
    fout3.close();
    fout4.close();
    fout5.close();
    fout6.close();
    fout7.close();
    fout8.close();

    // 停止服务器
    if (tcpServer) {
        tcpServer->stop();
    }
    if (udpServer) {
        udpServer->stop();
    }


    // 停止消费者，等待处理完剩余数据
    g_consumer->stop();


    // 关闭CSV文件
    if (g_csvFile.is_open()) {
        g_csvFile.close();
        cout << "数据已保存至: " << CSV_PATH << endl;
    }

    cout << "服务器已停止，程序退出" << endl;

    return 0;
}
