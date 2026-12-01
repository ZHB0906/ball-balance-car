/**
 * @file    pid.h
 * @brief   位置式 PID 控制器（积分分离 + 测量值微分）
 * @note    微分项对测量值微分，避免设定值突变冲击
 *          积分分离：|error| > integral_sep_threshold 时清零积分防 windup
 *          Ki=0 时自动清零积分，防止 Watch 改参后残留
 */
#ifndef __pid_H__
#define __pid_H__

#include "ti_msp_dl_config.h"

/**
 * @brief PID 控制数据结构
 */
typedef struct
{
    float Kp;                       // 比例系数
    float Ki;                       // 积分系数
    float Kd;                       // 微分系数

    float out_min;                  // 输出下限
    float out_max;                  // 输出上限
    float integral_limit;           // 积分累加上限（init 时自动设为 out_max*0.8）
    float integral_sep_threshold;   // 积分分离阈值：|error| > 此值时清零积分
    float dt;                       // 控制周期（秒），默认 1.0 与旧版兼容

    float target;                   // 目标值
    float measure;                  // 当前测量值
    float last_measure;             // 上次测量值（微分用）

    float err;                      // 当前误差
    float last_err;                 // 上次误差

    float integral;                 // 积分累加值（未乘 Ki）
    float output;                   // 最终输出

    float Pout;                     // P 项输出（监控用）
    float Iout;                     // I 项输出（监控用）
    float Dout;                     // D 项输出（监控用）

    /* === 速度环互补滤波（pid_calc_speed 专用） === */
    float meas_alpha;               // 测量值滤波系数（0=无滤波, 0.3~0.5 推荐）
    float deriv_alpha;              // 微分支滤波系数（0=无滤波, 0.7~0.9 推荐）
    float meas_filtered;            // 测量值滤波状态
    float deriv_filtered;           // 微分支滤波状态

} pid_data_t;

 
extern pid_data_t pid;
extern void pid_init(pid_data_t *pid, float kp, float ki, float kd, float out_min, float out_max);
extern float pid_calc(pid_data_t *pid, float measure, float target);
extern float pid_calc_speed(pid_data_t *pid, float measure, float target);
extern void pid_clear(pid_data_t *pid);

#endif
