#ifndef _IMU_H
#define _IMU_H

#include "stm32f4xx_hal.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "main.h"
#include "cmsis_os.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "mpu6050.h"
#include "IIC.h"
#include "stdio.h"



// 传感器数据结构体
typedef struct {
    // 陀螺仪数据
    short gyro_x;
    short gyro_y;
    short gyro_z;
    // 加速度计数据
    short aacx;
    short aacy;
    short aacz;
    // 姿态角数据
    float pitch;
    float roll;
    float yaw;
} gyro_param_t;

extern gyro_param_t gyro_param;


#endif

