#ifndef MONITOR_TASK_H
#define MONITOR_TASK_H

#include "stdint.h"
#include "stdbool.h"
#include "cmsis_os.h"

#define ERROR_LIST_LENGTH 10      // 设备数量
#define TASK_NUM 6               // 任务数量
#define MONITOR_TASK_INIT_TIME 50  // 初始化延时ms
#define TASK_TIMEOUT_MS 100         // 任务心跳超时ms

typedef void (*solve_fun_t)(void);
typedef bool (*data_check_fun_t)(void);

typedef struct
{
    uint8_t enable;           // 设备是否启用
    uint8_t is_lost;          // 离线标志
    uint8_t error_exist;      // 错误标志

    uint16_t set_offline_time;
    uint16_t set_online_time;
    uint8_t priority;

    uint32_t current_time;
    uint32_t last_time;
    uint32_t lost_time;
    uint32_t work_time;

    float frequency;

    uint8_t data_is_error;
    data_check_fun_t data_is_error_fun;

    solve_fun_t solve_lost_fun;
    solve_fun_t solve_data_error_fun;
} error_t;

// 设备心跳标识符
#define MONITOR_DEV_IMU 9
#define MONITOR_DEV_UART 10

// 设备心跳
void monitor_task(void const *pvParameters);
void monitor_init(uint32_t time);
void monitor_beat_hook(uint8_t device_num);
bool monitor_device_is_error(uint8_t device_num);
bool monitor_device_is_lost(uint8_t device_num);
const error_t* get_error_list_point(void);

// 任务心跳
typedef enum
{
    TASK_CHASSIS = 0,
    TASK_GIMBAL,
    TASK_SHOOT,
    TASK_MONITOR,
    TASK_MAIN,
    TASK_IMU
} task_id_e;

extern uint32_t task_heartbeat[TASK_NUM];
extern uint8_t task_error_flag[TASK_NUM];

#endif
