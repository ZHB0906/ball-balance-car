#ifndef OLED_H
#define OLED_H

#include "ti_msp_dl_config.h"

void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t ch);
void OLED_ShowString(uint8_t x, uint8_t y, char *str);
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len);
void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t len, uint8_t decimals);
void OLED_Refresh(void);
void OLED_Refresh_Page(uint8_t page);

#endif