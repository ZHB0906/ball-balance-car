/**
 * @file    timer.c
 * @brief   定时器初始化
 * @note    TIMER_0(TIMG0)：主控制周期定时器，中断中执行控制逻辑
 *          PWM_MOTOR1(TIMA1)：电机 A/B 的 PWM 输出
 */
#include "ti_msp_dl_config.h"
#include "timer.h"

void Timer_Init(void)
{
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);     // 使能主定时器中断
    DL_TimerG_startCounter(TIMER_0_INST);       // 启动主控制定时器
    DL_TimerG_startCounter(PWM_MOTOR1_INST);    // 启动电机 A/B PWM
}
