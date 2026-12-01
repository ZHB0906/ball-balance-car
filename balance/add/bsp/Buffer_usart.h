#ifndef __UART_H
#define __UART_H

#include "main.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "queue.h"

// 队列消息结构，用于在中断和任务间传递接收到的数据块
typedef struct {
    uint8_t data[50];   // 最大50字节，与received_data一致
    uint16_t len;       // 实际接收到的字节数
} RxQueueMsg_t;

extern QueueHandle_t xUartRxQueue;   // 队列句柄，供其他文件使用

#pragma pack(1)
typedef struct {
    uint8_t header;         // 包头 0x55
    uint8_t length_byte;    // 数据包长度，固定为 13
    uint8_t data1_high;     // 第1个数据的高字节
    uint8_t data1_low;      // 第1个数据的低字节
    uint8_t data2_high;     // 第2个数据的高字节
    uint8_t data2_low;      // 第2个数据的低字节
    uint8_t data3_high;     // 第3个数据的高字节
    uint8_t data3_low;      // 第3个数据的低字节
    uint8_t data4_high;     // 第4个数据的高字节
    uint8_t data4_low;      // 第4个数据的低字节
    uint16_t crc16;         // CRC16校验（小端，低字节在前）
    uint8_t footer;         // 包尾 0xAA
} DeviceControlPacket;
#pragma pack()

typedef struct {
    int sign;
    int angle;
    int pos_x;
    int pos_y;

} DeviceValues;

//TX->PB10
//RX->PB11
#define UART huart1
void Process_Control_Packet(uint8_t *data);
void UART_Init(void);
DeviceValues Get_Values(void);

uint8_t Command_Write(uint8_t *data, uint8_t length);
uint8_t Command_GetCommand(uint8_t *command,uint8_t cmd_length);

#endif
