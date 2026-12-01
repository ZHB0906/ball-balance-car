#ifndef __PID_H
#define __PID_H

#include "stm32f4xx_hal.h"
#include <math.h>



// PID结构体（位置式，带积分限幅和积分分离）
typedef struct {
    float Kp, Ki, Kd;           // 增益
    float target;               // 目标值
    float measure;              // 当前测量值
    float last_measure;         // 上一次测量值（用于微分）

    float err;                  // 当前误差
    float last_err;             // 上一次误差
    float integral;             // 积分累积值
    float integral_limit;       // 积分限幅
    float out_min, out_max;     // 输出限幅

    float dt;                   // 采样时间 (s)


    float output;               // 最终输出
} PID_t;

// 初始化
void PID_Init(PID_t *pid,float kp, float ki, float kd,float out_min, float out_max);



// PID计算
float PID_Calculate(PID_t *pid, float measure, float target);
float PID_Calculate_Separate(PID_t *pid, float measure, float target, float sep_threshold);
void PID_clear(PID_t *pid);
void PID_UpdateGains(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max);

#endif
