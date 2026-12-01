/**
 * @file    jy61p.h
 * @brief   JY61P 六轴姿态传感器驱动
 * @note    通过 UART0 + DMA 接收数据，9600bps / 10Hz 输出
 *          数据协议：每帧 33 字节 = 3 包 × 11 字节（加速度/角速度/角度）
 */
#ifndef __JY61P_H
#define __JY61P_H

#include "ti_msp_dl_config.h"

/**
 * @brief JY61P IMU 数据包
 */
typedef struct {
    float pitch;        // 俯仰角 (°)
    float roll;         // 横滚角 (°)
    float yaw;          // 偏航角 (°)
    char sum;           // 校验和（保留）
    float temperature;  // 温度 (°C)
    int16_t ax, ay, az; // 加速度（mg）
    int16_t gx, gy, gz; // 角速度（°/s）
    int16_t version;    // 固件版本
} WIT_Data_t;

extern WIT_Data_t wit_data;  // 全局 IMU 数据

void IMU_Init(void);

/**
 * @brief  获取 IMU 最新测量数据的只读指针
 * @return 指向 wit_data 的常量指针
 */
extern const WIT_Data_t *get_imu_measure_point();

#endif
