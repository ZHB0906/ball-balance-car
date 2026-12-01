/**
 * @file    uart.h
 * @brief   串口收发模块（Gimbal_ur = UART1，用于上位机通信）
 * @note    发送：中断逐字节发送，tx_busy 防冲突
 *          接收：中断逐字节写入环形缓冲区，主循环解析指令
 *          指令协议：13 字节固定帧（0x55 | len | data[8B] | CRC16 | 0xAA）
 */
#ifndef __UART_H
#define __UART_H
#include "ti_msp_dl_config.h"
#include <stdint.h>

/*===========================================================================
 * 环形缓冲区常量
 *===========================================================================*/
#define UART_RX_BUFFER_SIZE     128     // 环形缓冲区大小
#define UART_COMMAND_LENGTH     13      // 完整指令帧长度（字节）
#define UART_CRC_START_IDX      0       // CRC 计算起始偏移
#define UART_CRC_END_IDX        9       // CRC 计算结束偏移（含）

/*===========================================================================
 * 上位机控制指令包结构体（13 字节，紧凑对齐）
 *===========================================================================*/
#pragma pack(push, 1)
typedef struct {
    uint8_t  header;        // 帧头 0x55       (offset 0)
    uint8_t  length_byte;   // 帧长度（= 13）  (offset 1)
    uint8_t  data1_high;    // 数据1 高字节    (offset 2)
    uint8_t  data1_low;     // 数据1 低字节    (offset 3)
    uint8_t  data2_high;    // 数据2 高字节    (offset 4)
    uint8_t  data2_low;     // 数据2 低字节    (offset 5)
    uint8_t  data3_high;    // 数据3 高字节    (offset 6)
    uint8_t  data3_low;     // 数据3 低字节    (offset 7)
    uint8_t  data4_high;    // 数据4 高字节    (offset 8)
    uint8_t  data4_low;     // 数据4 低字节    (offset 9)
    uint8_t  crc_low;       // CRC16 低字节    (offset 10)
    uint8_t  crc_high;      // CRC16 高字节    (offset 11)
    uint8_t  footer;        // 帧尾 0xAA       (offset 12)
} DeviceControlPacket;
#pragma pack(pop)

/*===========================================================================
 * 解析后的设备控制值
 *===========================================================================*/
typedef struct {
    uint16_t sign;          // value1：控制模式
    uint16_t angle;         // value2：角度
    uint16_t pos_x;         // value3：像素点 X
    uint16_t pos_y;         // value4：像素点 Y
} DeviceValues;

/*===========================================================================
 * 视觉通信协议常量（13 字节固定帧）
 *===========================================================================*/
#define VISION_FRAME_HEAD       0x55    // 帧头标识
#define VISION_FRAME_LEN        13      // 完整帧长度（字节）
#define VISION_FRAME_TAIL       0xAA    // 帧尾标识
#define VISION_TIMEOUT_TICKS    100     // 超时阈值（定时器 ISR 周期数，需根据实际周期调整）

/*===========================================================================
 * 全局系统时钟（在 TIMG0 ISR 中递增，供超时检测用）
 *===========================================================================*/
extern volatile uint32_t g_sys_tick;

/*===========================================================================
 * 视觉数据包（解析后的完整业务字段）
 *===========================================================================*/
typedef struct {
    uint16_t sign;              // 综合标志位（模式×100 + 命令×10 + 动作）
    uint16_t angle;             // 角度值 / 对齐状态
    uint16_t pos_x;             // 目标 X 坐标
    uint16_t pos_y;             // 目标 Y 坐标

    uint8_t  vision_mode;       // 视觉工作模式 = sign / 100
    uint8_t  cmd;               // 命令类型       = (sign % 100) / 10
    uint8_t  grip_action;       // 夹爪动作       = sign % 10
    uint8_t  align_flag;        // 对齐标志       = (angle == 1) ? 1 : 0

    uint8_t  is_valid;          // 数据有效标志（1=有效）
    uint32_t last_update_tick;  // 最后更新时的系统时钟值
} VisionPacket_t;

/*===========================================================================
 * TX 发送接口
 *===========================================================================*/
void uart_send_byte(uint8_t ch);
void uart_tx_init(void);

void uart_send_imu_data(void);
void uart_send_yaw_data(uint32_t timer_ms, uint8_t current_laps, int32_t distance);

/*===========================================================================
 * RX 环形缓冲区接口
 *===========================================================================*/

/**
 * @brief  向环形缓冲区写入数据（ISR 中调用）
 * @param  data   数据指针
 * @param  length 数据长度
 * @return 实际写入长度
 */
uint8_t uart_rx_write(uint8_t *data, uint8_t length);

/**
 * @brief  从环形缓冲区尝试提取一条完整指令
 * @param  command  输出缓冲区
 * @param  max_len  输出缓冲区最大长度
 * @return 提取到的指令长度，0 表示没有完整指令
 * @note   自动进行帧头/帧尾/CRC16 校验，校验失败会丢弃并继续搜索
 */
uint8_t uart_get_command(uint8_t *command, uint8_t max_len);

/**
 * @brief  处理并解析控制指令包
 * @param  data 指向 13 字节指令帧的指针
 * @note   校验通过后更新全局 value1~value4
 */
void uart_process_packet(uint8_t *data);

/**
 * @brief  获取已解析的设备控制值
 * @return DeviceValues 结构体
 */
DeviceValues uart_get_values(void);

/*===========================================================================
 * 视觉通信解析接口（替代 FreeRTOS 队列方案）
 *===========================================================================*/

/**
 * @brief  解析单帧视觉数据（校验帧格式 + CRC + 提取业务字段）
 * @param  frame 原始 13 字节帧数据
 * @param  pkt   输出解析后的 VisionPacket_t
 * @return 1=解析成功, 0=格式/CRC 错误
 */
uint8_t Vision_ParseFrame(uint8_t *frame, VisionPacket_t *pkt);

/**
 * @brief  从环形缓冲区提取并解析所有待处理帧，更新全局最新数据包
 * @note   主循环中周期性调用，一次性处理所有缓冲数据
 */
void Vision_UpdateFromUart(void);

/**
 * @brief  获取最新有效视觉数据包
 * @param  pkt 输出缓冲区
 * @return 1=数据有效, 0=无效或空指针
 */
uint8_t Vision_GetLatestPacket(VisionPacket_t *pkt);

/**
 * @brief  检测视觉数据是否超时
 * @return 1=超时/无有效数据, 0=数据有效且未超时
 */
uint8_t Vision_IsTimeout(void);

#endif
