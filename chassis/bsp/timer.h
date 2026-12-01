/**
 * @file    timer.h
 * @brief   定时器初始化模块
 * @note    TIMER_0(TIMG0)=主控制周期, PWM_MOTOR1(TIMA1)=电机A/B PWM
 */
#ifndef __TIMER_H
#define __TIMER_H
#include "ti_msp_dl_config.h"

void Timer_Init(void);

#endif
