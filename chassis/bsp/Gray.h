#ifndef __GRAY_H
#define __GRAY_H			  
#include "ti_msp_dl_config.h"

void Sensor_GetState(void);
void Get_Grayspeed(void);

extern uint32_t State;
extern uint8_t  gray_val[8];   /* 每路独立值：gray_val[0]=Gray1, ..., gray_val[7]=Gray8 */

#endif