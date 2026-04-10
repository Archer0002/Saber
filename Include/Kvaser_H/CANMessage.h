#ifndef CAN_MESSAGE_H
#define CAN_MESSAGE_H

//C system headers

//C++ standard library headers

//other libraries' headers

//project's headers

struct CANMessage
{
    long COB_ID;
    unsigned int DLC;
    uint8_t Byte[8];

    //将32位整数转换为4字节小端序存储
    void int2byte(int32_t value, int offset = 0)
    {
        Byte[3 + offset] = value >> 24;
        Byte[2 + offset] = (value & 0x00FF0000) >> 16;
        Byte[1 + offset] = (value & 0x0000FF00) >> 8;
        Byte[0 + offset] = value & 0x000000FF;
    }
    //将16位整数转换为2字节小端序存储
    void short2byte(int16_t value, int offset = 0)
    {
        Byte[1 + offset] = value >> 8;
        Byte[0 + offset] = value & 0x00FF;
    }
    //将16位整数转换为2字节大端序存储
    void short2byteBigEndian(int16_t value, int offset = 0)
    {
        Byte[0 + offset] = value >> 8;
        Byte[1 + offset] = value & 0x00FF;
    }
    //将浮点数转换为4字节小端序存储（IEEE 754标准）
    void float2byte(float fValue, int offset = 0)
    {
        int32_t iValue = *(int32_t*)&fValue;
        Byte[3 + offset] = (iValue >> 24);
        Byte[2 + offset] = ((iValue << 8) >> 24);
        Byte[1 + offset] = ((iValue << 16) >> 24);
        Byte[0 + offset] = ((iValue << 24) >> 24);
    }
    //从字节数组中解析出32位整数（小端排序）
    int byte2int(int offset = 0)
    {
        return (Byte[3 + offset] << 24 | Byte[2 + offset] << 16 | Byte[1 + offset] << 8 | Byte[0 + offset]);
    }
    //从字节数组中解析出16位有符号整数（大端排序）
    int16_t byte2shortBigEndian(int offset = 0)
    {
        return (int16_t)((Byte[0 + offset] << 8) | (Byte[1 + offset]));
    }
    //从字节数组中解析出16位无符号整数（大端排序）
    uint16_t byte2ushortBigEndian(int offset = 0)
    {
        return (uint16_t)((Byte[0 + offset] << 8) | (Byte[1 + offset]));
    }
};

#endif // !CAN_MESSAGE_H