#include "test_task.h"
#include "main_task.h"
#include "main.h"
#include "task.h"

#define BUTTON_SCAN_PERIOD_MS  5U
#define BUTTON_DEBOUNCE_MS     20U

typedef struct
{
    uint8_t stable_level;
    uint8_t candidate_level;
    uint32_t candidate_since_tick;
} ButtonDebounce_t;

static void Button_InitState(ButtonDebounce_t *button,
                             uint8_t initial_level,
                             uint32_t now)
{
    /*
     * GPIO has already been initialized with a pull-up before the scheduler
     * starts.  Treat every key as released initially so a key held during
     * power-on still produces one press event after the debounce interval.
     */
    button->stable_level = 1U;
    button->candidate_level = initial_level;
    button->candidate_since_tick = now;
}

static void Button_Update(ButtonDebounce_t *button,
                          uint8_t raw_level,
                          uint32_t now,
                          volatile uint8_t *button_down,
                          volatile uint8_t *pressed_event)
{
    if (raw_level != button->candidate_level)
    {
        button->candidate_level = raw_level;
        button->candidate_since_tick = now;
        return;
    }

    if ((raw_level != button->stable_level) &&
        ((uint32_t)(now - button->candidate_since_tick) >=
         BUTTON_DEBOUNCE_MS))
    {
        button->stable_level = raw_level;
        *button_down = (raw_level == 0U) ? 1U : 0U;
        if (raw_level == 0U)
        {
            *pressed_event = 1U;
        }
    }
}

/*
 * 独立按键扫描任务：不受主任务中的电机串口和OLED I2C阻塞影响。
 * 三个输入均为内部上拉，按下时读取为0。
 */
void test_task(void const * argument)
{
    ButtonDebounce_t button_5cm;
    ButtonDebounce_t button_arbitrary;
    ButtonDebounce_t button_vision;
    uint32_t now;

    (void)argument;

    now = HAL_GetTick();
    g_button_5cm_raw =
        (uint8_t)HAL_GPIO_ReadPin(KEY_5CM_GPIO_Port, KEY_5CM_Pin);
    g_button_arbitrary_raw =
        (uint8_t)HAL_GPIO_ReadPin(KEY_ARBITRARY_GPIO_Port,
                                 KEY_ARBITRARY_Pin);
    g_button_vision_raw =
        (uint8_t)HAL_GPIO_ReadPin(KEY_VISION_TOGGLE_GPIO_Port,
                                 KEY_VISION_TOGGLE_Pin);

    Button_InitState(&button_5cm, g_button_5cm_raw, now);
    Button_InitState(&button_arbitrary, g_button_arbitrary_raw, now);
    Button_InitState(&button_vision, g_button_vision_raw, now);
    /* Button_Update() will publish a held-at-boot key after 20 ms. */
    g_button_5cm_down = 0U;
    g_button_arbitrary_down = 0U;
    g_button_vision_down = 0U;

    for (;;)
    {
        now = HAL_GetTick();
        g_button_5cm_raw =
            (uint8_t)HAL_GPIO_ReadPin(KEY_5CM_GPIO_Port, KEY_5CM_Pin);
        g_button_arbitrary_raw =
            (uint8_t)HAL_GPIO_ReadPin(KEY_ARBITRARY_GPIO_Port,
                                     KEY_ARBITRARY_Pin);
        g_button_vision_raw =
            (uint8_t)HAL_GPIO_ReadPin(KEY_VISION_TOGGLE_GPIO_Port,
                                     KEY_VISION_TOGGLE_Pin);

        Button_Update(&button_5cm,
                      g_button_5cm_raw,
                      now,
                      &g_button_5cm_down,
                      &g_button_5cm_pressed);
        Button_Update(&button_arbitrary,
                      g_button_arbitrary_raw,
                      now,
                      &g_button_arbitrary_down,
                      &g_button_arbitrary_pressed);
        Button_Update(&button_vision,
                      g_button_vision_raw,
                      now,
                      &g_button_vision_down,
                      &g_button_vision_pressed);

        osDelay(BUTTON_SCAN_PERIOD_MS);
    }
}
//#include "task.h"
//#include "pid_control.h"
//#include "chassis.h"
//#include "imu.h"

//#include <math.h>

//#define TEST_TASK_PERIOD_MS      10
//#define TEST_TARGET_YAW_DEG      90.0f
//#define TEST_YAW_TOLERANCE_DEG   2.0f
//#define TEST_STABLE_COUNT        20

//int g_test_mode = TEST_MODE_SPEED_PID;

//extern gyro_param_t gyro_param;

//static float Test_NormalizeYaw(float yaw)
//{
//    while (yaw > 180.0f)
//    {
//        yaw -= 360.0f;
//    }
//    while (yaw < -180.0f)
//    {
//        yaw += 360.0f;
//    }
//    return yaw;
//}

//void test_task(void const * argument)
//{
//    uint8_t turn_started = 0;
//    uint8_t stable_cnt = 0;

//    (void)argument;

//    osDelay(1000);

//    for (;;)
//    {
//        if (g_test_mode == TEST_MODE_SPEED_PID)
//        {
//            if (turn_started == 0)
//            {
//                Chassis_TurnAbsYawStart(TEST_TARGET_YAW_DEG);
//                g_robot_cmd.mode = ROBOT_SELF_ALIGN;
//                turn_started = 1;
//                stable_cnt = 0;
//            }
//            else
//            {
//                float yaw_err = Test_NormalizeYaw(TEST_TARGET_YAW_DEG - gyro_param.yaw);

//                if (fabsf(yaw_err) <= TEST_YAW_TOLERANCE_DEG)
//                {
//                    if (stable_cnt < TEST_STABLE_COUNT)
//                    {
//                        stable_cnt++;
//                    }
//                    else
//                    {
//                        g_robot_cmd.mode = ROBOT_STOP;
//                    }
//                }
//                else
//                {
//                    stable_cnt = 0;
//                }
//            }
//        }
//        else
//        {
//            g_robot_cmd.mode = ROBOT_STOP;
//            turn_started = 0;
//            stable_cnt = 0;
//        }

//        osDelay(TEST_TASK_PERIOD_MS);
//    }
//}
