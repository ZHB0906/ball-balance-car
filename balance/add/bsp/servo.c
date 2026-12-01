#include "servo.h"
 #include "tim.h"

float set_angle=0.0f;
void Servo_Init(void)
{
    // HAL库已在MX_TIM4_Init()中完成初始化
}

float Servo_SetAngle(float Angle)
{
    set_angle=Angle;
    uint16_t pulse = (uint16_t)(Angle / 180 * 2000 + 500);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pulse);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    return set_angle;
}



