#ifndef _MOTOR_H
#define _MOTOR_H

#include "stm32f4xx_hal.h"


void Load(int16_t moto1, int16_t moto2);
void Limit(int16_t *motoA, int16_t *motoB);

#endif
