#include "encoder.h"



// 读取编码器计数（10ms调用一次，读取后清零）
int Read_Speed(TIM_HandleTypeDef *htim)
{
    int temp;
    temp = (short)__HAL_TIM_GetCounter(htim);  // 读取带符号计数值
    __HAL_TIM_SetCounter(htim, 0);             // 清零，准备下一次计数
    return temp;
}



