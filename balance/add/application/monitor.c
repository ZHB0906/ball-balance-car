//#include "monitor.h"
//#include "cmsis_os.h"
//#include "stdio.h"

//error_t error_list[ERROR_LIST_LENGTH + 1]; // 最后一项保存最高优先级
//uint32_t task_heartbeat[TASK_NUM];
//uint8_t task_error_flag[TASK_NUM];

//void monitor_init(uint32_t time)
//{
//    uint16_t set_monitor_state[ERROR_LIST_LENGTH][3] =
//    {
//        {70, 0, 15}, // RC
//        {20, 0, 14}, // IMU
//        {20, 0, 13}, // Gimbal Yaw
//        {20, 0, 12}, // Gimbal Pitch
//        {20, 0, 11}, // Shoot Left
//        {20, 0, 10}, // Shoot Right
//        {20, 0, 9 }, // Trigger
//        {20, 0, 8 }  // Referee
//    };

//    for(uint8_t i=0;i<ERROR_LIST_LENGTH;i++)
//    {
//        error_list[i].set_offline_time = set_monitor_state[i][0];
//        error_list[i].set_online_time  = set_monitor_state[i][1];
//        error_list[i].priority        = set_monitor_state[i][2];

//        error_list[i].solve_lost_fun  = NULL;
//        error_list[i].enable          = 1;
//        error_list[i].error_exist     = 0;
//        error_list[i].is_lost         = 1;
//        error_list[i].data_is_error   = 0;
//        error_list[i].frequency       = 0.0f;
//        error_list[i].current_time    = time;
//        error_list[i].last_time       = time;
//        error_list[i].lost_time       = time;
//        error_list[i].work_time       = time;
//        error_list[i].data_is_error_fun = NULL;
//        error_list[i].solve_data_error_fun = NULL;
//    }

//    for(uint8_t i=0;i<TASK_NUM;i++)
//    {
//        task_heartbeat[i] = time;
//        task_error_flag[i] = 0;
//    }
//}

////void monitor_task(void const *pvParameters)
////{
////    monitor_init(xTaskGetTickCount());
////    vTaskDelay(MONITOR_TASK_INIT_TIME);

////    while(1)
////    {
////        uint32_t now = xTaskGetTickCount();

////        // 重置最高优先级
////        error_list[ERROR_LIST_LENGTH].is_lost = 0;
////        error_list[ERROR_LIST_LENGTH].error_exist = 0;

////        // 设备心跳检测
////        for(int i=0;i<ERROR_LIST_LENGTH;i++)
////        {
////            if(!error_list[i].enable) continue;

////            if(now - error_list[i].current_time > error_list[i].set_offline_time)
////            {
////                if(!error_list[i].is_lost)
////                {
////                    error_list[i].lost_time = now;
////                }

////                error_list[i].is_lost = 1;
////                error_list[i].error_exist = 1;

////                if(error_list[i].solve_lost_fun)
////                    error_list[i].solve_lost_fun();

////                // 最高优先级记录
////                if(error_list[i].priority > error_list[ERROR_LIST_LENGTH].priority)
////                    error_list[ERROR_LIST_LENGTH].priority = error_list[i].priority;
////            }
////            else
////            {
////                error_list[i].is_lost = 0;

////                if(error_list[i].data_is_error_fun)
////                {
////                    error_list[i].data_is_error = error_list[i].data_is_error_fun();
////                    error_list[i].error_exist = error_list[i].data_is_error;

////                    if(error_list[i].data_is_error &&
////                       error_list[i].solve_data_error_fun)
////                        error_list[i].solve_data_error_fun();
////                }
////                else
////                {
////                    error_list[i].data_is_error = 0;
////                    error_list[i].error_exist = 0;
////                }

////                if(error_list[i].current_time > error_list[i].last_time)
////                    error_list[i].frequency = (float)configTICK_RATE_HZ /
////                        (float)(error_list[i].current_time - error_list[i].last_time);
////            }
////        }

////        // 任务心跳检测
////        for(int i=0;i<TASK_NUM;i++)
////        {
////            if(now - task_heartbeat[i] > pdMS_TO_TICKS(TASK_TIMEOUT_MS))
////                task_error_flag[i] = 1;
////            else
////                task_error_flag[i] = 0;
////        }

////        // 可选：打印提示
////        for(int i=0;i<TASK_NUM;i++)
////        {
////            if(task_error_flag[i])
////            {
////                switch(i)
////                {
////                    case TASK_CHASSIS: printf("CHASSIS TASK DEAD\r\n"); break;
////                    case TASK_GIMBAL:  printf("GIMBAL TASK DEAD\r\n"); break;
////                    case TASK_SHOOT:   printf("SHOOT TASK DEAD\r\n"); break;
////                    case TASK_MONITOR: printf("MONITOR TASK DEAD\r\n"); break;
////                }
////            }
////        }

////        vTaskDelay(pdMS_TO_TICKS(10));
////    }
////}

//void monitor_beat_hook(uint8_t device_num)
//{
//    if(device_num >= ERROR_LIST_LENGTH) return;

//    taskENTER_CRITICAL();
//    error_list[device_num].last_time = error_list[device_num].current_time;
//    error_list[device_num].current_time = xTaskGetTickCount();
//    if(error_list[device_num].is_lost)
//    {
//        error_list[device_num].is_lost = 0;
//        error_list[device_num].work_time = error_list[device_num].current_time;
//    }
//    taskEXIT_CRITICAL();
//}

//bool monitor_device_is_error(uint8_t device_num)
//{
//    if(device_num >= ERROR_LIST_LENGTH) return true;
//    return error_list[device_num].error_exist;
//}

//bool monitor_device_is_lost(uint8_t device_num)
//{
//    if(device_num >= ERROR_LIST_LENGTH) return true;
//    return error_list[device_num].is_lost;
//}

//const error_t* get_error_list_point(void)
//{
//    return error_list;
//}




///*创建 Monitor 任务：
//xTaskCreate(monitor_task, "MonitorTask", 512, NULL, osPriorityNormal, NULL);

//外设心跳：在 CAN/串口接收回调中调用：
//monitor_beat_hook(RC_BEAT);
//monitor_beat_hook(GIMBAL_IMU_BEAT);

//任务心跳：在各任务循环里更新：
//task_heartbeat[TASK_CHASSIS] = xTaskGetTickCount();
//task_heartbeat[TASK_GIMBAL]  = xTaskGetTickCount();

//查看状态：
//if(task_error_flag[TASK_SHOOT]) printf("SHOOT task DEAD\r\n");
//if(monitor_device_is_lost(RC_BEAT)) printf("RC offline\r\n");*/




