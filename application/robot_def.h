/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "stdint.h"


#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输

typedef enum
{
    CHASSIS_STOP = 0,
    CHASSIS_MOVE = 1,
}Chassis_Mode_e;

typedef struct 
{
    Chassis_Mode_e chassis_mode;
    float vx; // forward is positive
    float vy; // right is positive
    float wz; // clockwise is positive
}Chassis_Ctrl_Cmd_s;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H
