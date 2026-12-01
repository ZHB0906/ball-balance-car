/**
 * @file    motor.h
 * @brief   电机控制与底盘运动模块
 * @note    差速底盘：左后 + 右后两个驱动轮，配合 IMU + 灰度传感器 + 编码器实现闭环控制
 */
#ifndef __motor_H__
#define __motor_H__

#include "ti_msp_dl_config.h"
#include "pid.h"
#include "jy61p.h"

/**
 * @brief PID 参数全局配置（Watch 窗口可直接修改，无需重编译）
 * @note  左右轮共用同一套参数
 */
typedef struct
{
    /* 转向 PID */
    float turn_kp, turn_ki, turn_kd;
    float turn_out_min, turn_out_max;

    /* 灰度循迹 PID */
    float gray_kp, gray_ki, gray_kd;
    float gray_out_min, gray_out_max;

    /* 速度环 PID */
    float speed_kp, speed_ki, speed_kd;
    float speed_out_min, speed_out_max;

    /* 速度环互补滤波 */
    float speed_meas_alpha;         // 测量值低通系数（推荐 0.3~0.5）
    float speed_deriv_alpha;        // 微分支低通系数（推荐 0.7~0.9）

    /* 积分分离阈值（统一） */
    float integral_sep_threshold;   // |error| 超过此值冻结积分

} pid_config_t;

/**
 * @brief 单个电机控制数据结构
 * @note  每轮包含三类 PID：转向 PID / 灰度循迹 PID / 速度 PID
 */
typedef struct
{
    pid_data_t turn_pid;        // IMU 转向 PID
    pid_data_t gray_pid;        // 灰度循迹 PID
    pid_data_t speed_pid;       // 速度环 PID

    int ref_speed;              // 编码器反馈速度（脉冲/周期）
    float target_speed;         // 目标速度
    float turn_speed;           // 转向修正量
    int add_speed;              // 额外速度补偿（保留）
    int pid_output;             // 最终 PWM 输出值

} motor_data_t;

/**
 * @brief 底盘全局控制数据结构
 */
typedef struct
{
    motor_data_t chassis_left_behind;   // 左后轮
    motor_data_t chassis_right_behind;  // 右后轮

    uint32_t Mode;                      // 运行模式标识

    int gray_speed;                     // 灰度传感器计算的速度调整量
    float target_yaw;                   // 目标偏航角（°）

    const WIT_Data_t *IMU_data;         // IMU 数据指针（只读）
    
    float imu_offset_yaw;               // IMU 偏航零点偏移
    uint8_t current_laps;               // 当前已完成圈数（目标圈数见 empty.c ctrl.target_laps）
    float start_yaw;                    // 起跑时偏航角
    
    volatile int32_t total_distance;    // 累计行驶距离（脉冲数）
    int32_t one_lap_distance;           // 单圈距离（脉冲数，需实测校准）

    /* 软启动斜坡（防弹射起步 + 快速启动） */
    float ramp_speed_left;              // 左轮斜坡当前目标值
    float ramp_speed_right;             // 右轮斜坡当前目标值

} motor_t;

extern motor_t motor;
extern pid_config_t pid_cfg;        // PID 参数全局配置（Watch 调参用）
extern volatile int gray_error;     // 灰度传感器误差值（供灰度循迹使用）

float IMU_Pastzero(float yaw);
float abs_float(float a);
int abs_int(int a);
void Motor_PWM(int pwm1,int pwm2);
void pid_motor_init(void);
void IMU_control_Double(float speed_1, float speed_2, float Target_yaw);
void Motor_control_Singular(float speed_1, float speed_2);
void Gray_control_Double(float speed_1, float speed_2, int Direction);
void IMU_Reset(void);
void Reset_Laps(void);
uint8_t Update_Laps(void);
int Calculate_Gray_Error(void);

#endif
