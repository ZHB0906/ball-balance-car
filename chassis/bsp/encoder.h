#ifndef __Encoder_H
#define __Encoder_H			  	 
#include "ti_msp_dl_config.h"

extern volatile uint8_t Question;
extern volatile float Start_Yaw;

extern int Q2_state;

extern int Q3_state;

void Encoder_Init(void);
extern int32_t Encoder1_Get(void);//读取左前轮脉冲数
extern int32_t Encoder2_Get(void);//读取右前轮脉冲数
extern int32_t Encoder3_Get(void);//读取左后轮脉冲数
extern int32_t Encoder4_Get(void);//读取右后轮脉冲数
void GROUP1_IRQHandler(void);
void GROUP0_IRQHandler(void);   // GPIOA 中断处理（KEY1/2/3）


#endif
