#ifndef KVASER_LEG_H
#define KVASER_LEG_H

#include "kvaser.h"
#include <chrono>

#define Torque_Constant 0.143           //扭矩常数
#define Gear_Ratio 101                  //传动比
#define Mechanical_Efficiency 0.95923   //机械效率

class KvaserLeg : public Kvaser {
public:

    KvaserLeg();
    KvaserLeg(int channel_number, int canBitRate = canBITRATE_1M);
    KvaserLeg(const char* sSerialNumber, int canBitRate = canBITRATE_1M);

    virtual ~KvaserLeg();


    void StopMotor(uint8_t motornum);
    void SndVelCmd(uint8_t motornum, double Vel);
    void SndPosCmd(uint8_t motornum, double Pos);
    void SetPosOffset(uint8_t motornum, int32_t cnt);
    void SndTrqCmd(uint8_t motornum, double Trq);

    void GetVel(uint8_t motornum, double* Vel);
    void GetPos(uint8_t motornum, double* Pos);
    void GetPosCnt(uint8_t motornum, int32_t* cnt);
    void GetPosOffset(uint8_t motornum, int32_t* cnt);
    void GetTrq(uint8_t motornum, double* Trq);
    void GetState(uint8_t motornum, int32_t* State);

    bool WaitForPosReached(uint8_t motornum, int32_t target_cnt, int32_t tolerance = 200, int timeout_ms = 5000);
    void StoreFlash(uint8_t motornum);
};
#endif