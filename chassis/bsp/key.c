/**
 * @file    key.c
 * @brief   按键驱动实现
 * @note    按键检测在 encoder.c 的 GROUP1_IRQHandler 中完成（共享 GPIO 中断）
 *          key_scan() 在定时中断中周期调用，递减消抖计数器
 */
#include "ti_msp_dl_config.h"
#include "key.h"

key_state_t key_state = {0};

void key_init(void)
{
    // 按键 GPIO 初始化由 SysConfig 自动生成，此处无需额外配置
}

/**
 * @brief  按键消抖计数器递减 + 释放检测（每控制周期调用一次）
 * @note   cnt > 0 期间忽略新触发，cnt 归零后检测释放并清零 pressed 标志
 *         这样 keyX_pressed 在按键按住期间保持为 1，方便调试观察
 */
void key_scan(void)
{
    /* KEY1 */
    if (key_state.key1_cnt > 0) {
        key_state.key1_cnt--;
    }
    if (key_state.key1_cnt == 0 && key_state.key1_pressed) {
        if (DL_GPIO_readPins(KEY_KEY1_PORT, KEY_KEY1_PIN) != 0) {
            key_state.key1_pressed = 0;  // 按键已释放
        }
    }

    /* KEY2 */
    if (key_state.key2_cnt > 0) {
        key_state.key2_cnt--;
    }
    if (key_state.key2_cnt == 0 && key_state.key2_pressed) {
        if (DL_GPIO_readPins(KEY_KEY2_PORT, KEY_KEY2_PIN) != 0) {
            key_state.key2_pressed = 0;
        }
    }

    /* KEY3 */
    if (key_state.key3_cnt > 0) {
        key_state.key3_cnt--;
    }
    if (key_state.key3_cnt == 0 && key_state.key3_pressed) {
        if (DL_GPIO_readPins(KEY_KEY3_PORT, KEY_KEY3_PIN) != 0) {
            key_state.key3_pressed = 0;
        }
    }

    /* KEY4 */
    if (key_state.key4_cnt > 0) {
        key_state.key4_cnt--;
    }
    if (key_state.key4_cnt == 0 && key_state.key4_pressed) {
        if (DL_GPIO_readPins(KEY_KEY4_PORT, KEY_KEY4_PIN) != 0) {
            key_state.key4_pressed = 0;
        }
    }
}