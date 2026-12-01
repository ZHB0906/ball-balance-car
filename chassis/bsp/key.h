/**
 * @file    key.h
 * @brief   按键输入模块（4 个独立按键）
 * @note    消抖策略：中断触发 + 计数延时（cnt=50）
 */
#ifndef __KEY_H__
#define __KEY_H__

#include "ti_msp_dl_config.h"

// 按键引脚定义
#define KEY1_PIN    DL_GPIO_PIN_7
#define KEY2_PIN    DL_GPIO_PIN_30
#define KEY3_PIN    DL_GPIO_PIN_27
#define KEY4_PIN    DL_GPIO_PIN_14

/**
 * @brief 按键状态结构体
 */
typedef struct {
    volatile uint8_t key1_pressed;   // 按下标志（上层读取后清零）
    volatile uint8_t key2_pressed;
    volatile uint8_t key3_pressed;
    volatile uint8_t key4_pressed;
    volatile uint16_t key1_cnt;      // 消抖计数（>0 表示消抖中，不允许新触发）
    volatile uint16_t key2_cnt;
    volatile uint16_t key3_cnt;
    volatile uint16_t key4_cnt;
} key_state_t;

extern key_state_t key_state;

void key_init(void);

/**
 * @brief  按键消抖计数递减（在定时中断中周期性调用）
 */
void key_scan(void);

#endif