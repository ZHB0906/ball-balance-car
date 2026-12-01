#ifndef _CHASSIS_H
#define _CHASSIS_H

#include "stdint.h"
#include "stdbool.h"
#include "pid_control.h"

typedef enum 
{ 
    ROBOT_STOP = 0, 

    ROBOT_FORWARD, 
    ROBOT_BACKWARD, 

    ROBOT_LEFT, 
    ROBOT_RIGHT, 

    ROBOT_TRACK_BALL, 
    ROBOT_SAFE_APPROACH, 
    ROBOT_SELF_ALIGN 

}RobotMode_e; 


typedef struct 
{ 
    volatile RobotMode_e mode; 

    volatile float pos_x; 
    volatile float pos_y; 

    volatile uint8_t grip_action; 

    volatile BalanceState_e balance_state;  // 平衡控制状态机

}RobotCmd_t; 

extern RobotCmd_t g_robot_cmd; 

#endif
