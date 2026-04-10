#include "KvaserLeg.h"

//KvaserForLeg
/*构造*/
KvaserLeg::KvaserLeg() :Kvaser() {
}
KvaserLeg::KvaserLeg(int channel_number, int canBitRate) : Kvaser(channel_number, canBitRate) {
}
KvaserLeg::KvaserLeg(const char* sSerialNumber, int canBitRate) : Kvaser(sSerialNumber, canBitRate) {
}

/*析构*/
KvaserLeg::~KvaserLeg() {
}


/*设置电机为停止模式*/
void KvaserLeg::StopMotor(uint8_t motornum) {
    Tx = { motornum,1,{0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    canSendQuick(Tx);
}
/*设置电机为速度模式，并设置目标速度（度每秒）*/
void KvaserLeg::SndVelCmd(uint8_t motornum, double Vel) {
    int32_t Target_Vel = (int32_t)((Vel * Gear_Ratio * 100) / 360);
    Tx = { motornum,5,{0x1D,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    Tx.int2byte(Target_Vel, 1);
    canSendQuick(Tx);
}
/*设置电机为位置模式，并设置目标位置（角度）*/
void KvaserLeg::SndPosCmd(uint8_t motornum, double Pos) {
    int32_t Target_Pos = (int32_t)((Pos / 360) * 262144);
    Tx = { motornum,5,{0x1E,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    Tx.int2byte(Target_Pos, 1);
    canSendQuick(Tx);
}
/*设置电机的位置偏移值，用于标零，单位为cnt*/
void KvaserLeg::SetPosOffset(uint8_t motornum, int32_t cnt) {
    Tx = { motornum,5,{0x53,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    Tx.int2byte(cnt, 1);
    canSendQuick(Tx);
}
/*设置电机为力矩模式，并设置目标力矩（牛米）*/
void KvaserLeg::SndTrqCmd(uint8_t motornum, double Trq) {
    int32_t Target_Current = (int32_t)(Trq * 1000 / (Torque_Constant * Gear_Ratio * Mechanical_Efficiency));
    Tx = { motornum,5,{0x1C,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    Tx.int2byte(Target_Current, 1);
    canSendQuick(Tx);
}
/*获取电机速度（度每秒）*/
void KvaserLeg::GetVel(uint8_t motornum, double* Vel) {
    Tx = { motornum,1,{0x06,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    canSendQuick(Tx);
    Rx.COB_ID = motornum; 
    Rx.DLC = 8;
    //等待接收消息
    while (canReceive(Rx) == EXIT_FAILURE);
    while (canReceive(Rx) == EXIT_SUCCESS);
    int32_t Current_Vel = Rx.byte2int(1);
    *Vel = ((double)Current_Vel / 100 / Gear_Ratio) * 360;
}
/*获取电机位置（角度）*/
void KvaserLeg::GetPos(uint8_t motornum, double* Pos) {
    Tx = { motornum,1,{0x08,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    canSendQuick(Tx);
    Rx.COB_ID = motornum;
    Rx.DLC = 8;
    //等待接收消息
    while (canReceive(Rx) == EXIT_FAILURE);
    while (canReceive(Rx) == EXIT_SUCCESS);
    int32_t Current_Pos = Rx.byte2int(1);
    *Pos = ((double)Current_Pos / 262144) * 360;
}
/*获取电机位置cnt*/
void KvaserLeg::GetPosCnt(uint8_t motornum, int32_t* cnt) {
    Tx = { motornum,1,{0x08,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    canSendQuick(Tx);
    Rx.COB_ID = motornum;
    Rx.DLC = 8;
    //等待接收消息
    while (canReceive(Rx) == EXIT_FAILURE);
    while (canReceive(Rx) == EXIT_SUCCESS);
    *cnt = Rx.byte2int(1);
}
/*获取电机当前位置偏移cnt*/
void KvaserLeg::GetPosOffset(uint8_t motornum, int32_t* cnt) {
    Tx = { motornum,1,{0x54,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    canSendQuick(Tx);
    Rx.COB_ID = motornum;
    Rx.DLC = 8;
    //等待接收消息
    while (canReceive(Rx) == EXIT_FAILURE);
    while (canReceive(Rx) == EXIT_SUCCESS);
    *cnt = Rx.byte2int(1);
}
/*获取电机力矩（牛米）*/
void KvaserLeg::GetTrq(uint8_t motornum, double* Trq) {
    Tx = { motornum,1,{0x04,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    canSendQuick(Tx);
    Rx.COB_ID = motornum;
    Rx.DLC = 8;
    //等待接收消息
    while (canReceive(Rx) == EXIT_FAILURE);
    while (canReceive(Rx) == EXIT_SUCCESS);
    int32_t Current_Trq = Rx.byte2int(1);
    *Trq = ((double)Current_Trq * Torque_Constant * Gear_Ratio * Mechanical_Efficiency) / 1000;
}
/*获取电机运行模式*/
void KvaserLeg::GetState(uint8_t motornum, int32_t* State) {
    Tx = { motornum,1,{0x03,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    canSendQuick(Tx);
    Rx.COB_ID = motornum;
    Rx.DLC = 8;
    //等待接收消息
    while (canReceive(Rx) == EXIT_FAILURE);
    while (canReceive(Rx) == EXIT_SUCCESS);
    *State = Rx.byte2int(1);
}
/*等待电机到位*/
bool KvaserLeg::WaitForPosReached(uint8_t motornum, int32_t target_cnt, int32_t tolerance, int timeout_ms) {
    auto start = std::chrono::steady_clock::now();
    while (true) {
        int32_t current_cnt;
        GetPosCnt(motornum, &current_cnt);
        if (abs(current_cnt - target_cnt) <= tolerance) {
            return true;
        }
        if (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() > timeout_ms) {
            return false; // 超时
        }
        Sleep(5); // 等待5毫秒再读
    }
}
/*保存参数到电机的flash中，注意需要在停止状态下执行*/
void KvaserLeg::StoreFlash(uint8_t motornum) {
    Tx = { motornum,1,{0x0E,0x00,0x00,0x00,0x00,0x00,0x00,0x00} };
    canSendQuick(Tx);
}