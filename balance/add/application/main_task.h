#ifndef _MAIN_TASK_H
#define _MAIN_TASK_H

#include "stm32f4xx_hal.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "main.h"
#include <stdio.h>

extern volatile uint8_t g_button_5cm_pressed;
extern volatile uint8_t g_button_arbitrary_pressed;
extern volatile uint8_t g_button_vision_pressed;
extern volatile uint8_t g_button_5cm_raw;
extern volatile uint8_t g_button_arbitrary_raw;
extern volatile uint8_t g_button_vision_raw;
/* 消抖后的持续状态：1=正在按下，0=已释放。 */
extern volatile uint8_t g_button_5cm_down;
extern volatile uint8_t g_button_arbitrary_down;
extern volatile uint8_t g_button_vision_down;

/* One-shot 5 cm scoring sequence: O -> +5 cm -> -5 cm -> hold. */
typedef enum
{
    MOVE_5CM_PHASE_IDLE = 0,
    MOVE_5CM_PHASE_TO_POSITIVE,
    MOVE_5CM_PHASE_TO_NEGATIVE,
    MOVE_5CM_PHASE_HOLD_NEGATIVE
} Move5cmPhase_e;

extern volatile Move5cmPhase_e g_move_5cm_phase;
extern volatile uint8_t g_move_5cm_sequence_complete;
extern volatile uint8_t g_move_5cm_sequence_timeout;
extern volatile uint8_t g_move_5cm_within_1cm;
extern volatile uint32_t g_move_5cm_sequence_elapsed_ms;
extern volatile float g_move_5cm_position_error_cm;

/* PB11最近一次捕获结果，便于Keil Watch确认目标是否保存成功。 */
extern volatile uint8_t g_arbitrary_capture_valid;
extern volatile float g_arbitrary_capture_pos_px;

/* Button request/state diagnostics for Keil Watch. */
extern volatile uint32_t g_button_5cm_press_count;
extern volatile uint32_t g_button_arbitrary_press_count;
extern volatile uint32_t g_button_vision_press_count;
extern volatile uint8_t g_move_5cm_request_pending;
extern volatile uint8_t g_arbitrary_request_pending;
extern volatile uint8_t g_move_5cm_request_timeout;
extern volatile uint8_t g_arbitrary_request_timeout;
extern volatile uint32_t g_move_5cm_request_tick;
extern volatile uint32_t g_arbitrary_request_tick;
extern volatile uint32_t g_move_5cm_start_count;
extern volatile uint32_t g_arbitrary_capture_success_count;
extern volatile uint8_t g_move_5cm_abort_latched;
extern volatile uint8_t g_arbitrary_hold_active;
extern volatile uint8_t g_vision_data_valid;

void main_task(void const * argument);

#endif
