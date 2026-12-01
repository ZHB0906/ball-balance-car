#ifndef __JY901S_H
#define __JY901S_H

#include "main.h"
#include "stm32f4xx_hal.h"

// JY901S数据结构体
typedef struct {
    // 角度（单位：度）
    float roll;   // 横滚角（X轴）
    float pitch;  // 俯仰角（Y轴）
    float yaw;    // 航向角（Z轴，我们主要用这个，范围-180~180）
    
    // 角速度（单位：度/秒）
    float gyro_x;
    float gyro_y;
    float gyro_z;
    
    // 加速度（单位：g）
    float acc_x;
    float acc_y;
    float acc_z;
} JY901S_Data_t;

// 对外函数声明
void jy901s_init(UART_HandleTypeDef *huart);
void jy901s_rx_handler(void);
void jy901s_init_polling(UART_HandleTypeDef *huart);
void jy901s_input_byte(uint8_t data);
float jy901s_get_yaw(void);
float jy901s_get_roll(void);
float jy901s_get_pitch(void);

// 配置和校准函数
void jy901s_unlock(void);          // 解锁配置
void jy901s_save(void);            // 保存配置
void jy901s_set_baudrate(uint8_t baud);  // 设置波特率
void jy901s_set_rate(uint8_t rate);      // 设置输出速率
void jy901s_calib_accel(void);     // 加速度计校准
void jy901s_calib_gyro(void);      // 陀螺仪校准
void jy901s_reset_yaw(void);       // 归零航向角

#endif
