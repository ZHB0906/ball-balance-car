#ifndef _VISION_H
#define _VISION_H

#include "stm32f4xx_hal.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include <stdint.h>

#define VISION_FRAME_HEAD       0x55
#define VISION_FRAME_TAIL       0xAA
#define VISION_FRAME_LEN        13
#define VISION_FRAME_LEN_BYTE   0x0D

/*
 * K230 vision_H_V2.0.py sends X relative to PIPE_ROI left edge.
 * Raw calibration: ROI_X=1, center=372, +5cm=256, -5cm=496.
 * Therefore the values received by STM32 are 371, 255 and 495.
 */
#define VISION_ROI_WIDTH_PX             750U
#define VISION_POS_CENTER_PX            371.0f
#define VISION_POS_POSITIVE_5CM_PX      268.0f
#define VISION_POS_NEGATIVE_5CM_PX      485.0f

#define VISION_NONE             0
#define VISION_BALL_XY          1
#define VISION_SAFE_XY          2
#define VISION_SAFE_ANGLE       3

#define CMD_STOP                0
#define CMD_FORWARD             1
#define CMD_BACKWARD            2
#define CMD_TURN_LEFT           3
#define CMD_TURN_RIGHT          4

#define GRIP_GRAB               1
#define GRIP_RELEASE            2

/*
 * 【现场确认】视觉失联保护时间。
 * 必须大于正常视觉帧间隔及偶发抖动，但不能大到失联后小球长时间失控。
 */
#define VISION_TIMEOUT_MS       200

typedef struct
{
    uint16_t sign;
    uint16_t angle;
    uint16_t pos_x;
    uint16_t pos_y;

    uint8_t vision_mode;
    uint8_t cmd;
    uint8_t grip_action;

    uint8_t align_flag;

    uint8_t is_valid;
    uint32_t last_update_tick;
} VisionPacket_t;

uint16_t Vision_CRC16_Modbus(uint8_t *data, uint8_t len);
uint8_t Vision_ParseFrame(uint8_t *frame, VisionPacket_t *pkt);
void Vision_UpdateFromUart(void);
uint8_t Vision_GetLatestPacket(VisionPacket_t *pkt);
uint8_t Vision_IsTimeout(void);
void vision_task(void const * argument);

#endif
