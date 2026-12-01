//只有串口通信指令才需要缓冲区

#include "Buffer_usart.h"
#include "string.h"
#include <stdio.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "queue.h"

uint8_t received_data[50];
extern uint8_t command[50];
//uint16_t received_length = 0;

extern DMA_HandleTypeDef hdma_usart1_rx;
QueueHandle_t xUartRxQueue = NULL;

void UART_Init(void){
	// 创建队列，最多存放10条消息，每条消息大小为 RxQueueMsg_t 
	xUartRxQueue = xQueueCreate(50, sizeof(RxQueueMsg_t));
    
	if (xUartRxQueue == NULL) {
		// 队列创建失败，错误处理（例如死循环或LED闪烁）
		while(1);
	}
	
//	HAL_UART_Receive_DMA(&UART, received_data, sizeof(received_data)); 
	HAL_UARTEx_ReceiveToIdle_DMA(&UART, received_data, sizeof(received_data)); 
	__HAL_DMA_DISABLE_IT(&hdma_usart1_rx,DMA_IT_HT);
}
//用于发送的数据
char transmitData[100]={0};
char transmitData1[50]={0};

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart == &UART)
    {
        RxQueueMsg_t msg;

        if ((Size <= sizeof(msg.data)) &&
            (Size > 0) &&
            (xUartRxQueue != NULL))
        {
            memcpy(msg.data, received_data, Size);
            msg.len = Size;

            BaseType_t xHigherPriorityTaskWoken = pdFALSE;

            BaseType_t ret =
                xQueueSendFromISR(
                    xUartRxQueue,
                    &msg,
                    &xHigherPriorityTaskWoken);

            if(ret != pdPASS)
            {
                RxQueueMsg_t dump;

                xQueueReceiveFromISR(
                    xUartRxQueue,
                    &dump,
                    &xHigherPriorityTaskWoken);

                xQueueSendFromISR(
                    xUartRxQueue,
                    &msg,
                    &xHigherPriorityTaskWoken);
            }

            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }

        HAL_UARTEx_ReceiveToIdle_DMA(
            &UART,
            received_data,
            sizeof(received_data));

        __HAL_DMA_DISABLE_IT(
            &hdma_usart1_rx,
            DMA_IT_HT);
    }
}

/**
 * @brief 计算数据的CRC16校验值（Modbus标准）
 * @param data 数据指针
 * @param length 数据长度（字节数）
 * @return 计算得到的CRC16值
 */
uint16_t Calculate_CRC16(const uint8_t *data, uint8_t start_byte, uint8_t end_byte) {
    /* 计算指定字节范围的CRC16 */
    uint16_t crc = 0xFFFF;

    // 计算指定字节范围
    for(uint8_t i = start_byte; i <= end_byte; i++) {
        crc ^= data[i];
        for(uint8_t j = 0; j < 8; j++) {
            if(crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
            else crc >>= 1;
        }
    }
    
    return crc;
}




uint16_t value1=0;
uint16_t value2=0;
uint16_t value3=0;
uint16_t value4=0;




// 解包指令
bool Debug=false;//调试模式
//获取数据
void Process_Control_Packet(uint8_t *data){

    DeviceControlPacket *packet = (DeviceControlPacket *)data;
    
    // 校验包头包尾
    if(packet->header != 0x55 || packet->footer != 0xAA) {

        return;
    }
    // 校验长度位是否匹配
    if(packet->length_byte != sizeof(DeviceControlPacket)) {

        return;
    }

    // 校验CRC16
//	uint16_t calculated_crc = Calculate_CRC16(&data[0],2,9);
    	uint16_t calculated_crc = Calculate_CRC16(&data[0],0,9);

    if(calculated_crc != packet->crc16) {

        return;
    }
//    // 合并数据字节
//    uint16_t angle1 = ((uint16_t)packet->angle1_high << 8) | packet->angle1_low;
//	uint16_t angle2 = ((uint16_t)packet->angle2_high << 8) | packet->angle2_low;
//    
//	motor1_target_speed=((uint16_t)packet->speed1_high << 8) | packet->speed1_low;
//	motor2_target_speed=((uint16_t)packet->speed2_high << 8) | packet->speed2_low;
//	
//	servo1_target_angle = angle1;
//	servo2_target_angle = angle2;
    
/*
    控制模式
    角度    
    像素点X
    像素点Y

*/    
 value1 = ((uint16_t)packet->data1_high << 8) | packet->data1_low;
 value2 = ((uint16_t)packet->data2_high << 8) | packet->data2_low;
 value3 = ((uint16_t)packet->data3_high << 8) | packet->data3_low;
 value4 = ((uint16_t)packet->data4_high << 8) | packet->data4_low;
}

/**
 * @brief 获取设备当前目标值
 * @return 包含所有值的结构体（按值返回，安全）
 */
DeviceValues Get_Values(void)
{
    DeviceValues values;
    values.sign =   value1;
    values.angle =  value2;  
    values.pos_x =  value3;
    values.pos_y =  value4;

    return values;
}


/********************************************
 * 循环缓冲区
********************************************/

// 指令的最小长度
#define COMMAND_MIN_LENGTH 4 

// 循环缓冲区大小
#define BUFFER_SIZE 128
// 循环缓冲区
uint8_t buffer[BUFFER_SIZE];
// 循环缓冲区读索引
uint16_t readIndex = 0;
// 循环缓冲区写索引
uint16_t writeIndex = 0;

/**
* @brief 增加读索引
* @param length 要增加的长度
*/
void Command_AddReadIndex(uint16_t length) {
    readIndex += length;
    readIndex %= BUFFER_SIZE;
}

/**
* @brief 读取第i位数据 超过缓存区长度自动循环
* @param i 要读取的数据索引
*/

uint8_t Command_Read(uint16_t i) {
    uint16_t index = i % BUFFER_SIZE;
    return buffer[index];
}

/**
* @brief 计算未处理的数据长度
* @return 未处理的数据长度
* @retval 0 缓冲区为空
* @retval 1~BUFFER_SIZE-1 未处理的数据长度
* @retval BUFFER_SIZE 缓冲区已满
*/
//uint8_t Command_GetLength() {
//  // 读索引等于写索引时，缓冲区为空
//  if (readIndex == writeIndex) {
//    return 0;
//  }
//  // 如果缓冲区已满,返回BUFFER_SIZE
//  if (writeIndex + 1 == readIndex || (writeIndex == BUFFER_SIZE - 1 && readIndex == 0)) {
//    return BUFFER_SIZE;
//  }
//  // 如果缓冲区未满,返回未处理的数据长度
//  if (readIndex <= writeIndex) {
//    return writeIndex - readIndex;
//  } else {
//    return BUFFER_SIZE - readIndex + writeIndex;
//  }
//}

//uint8_t Command_GetLength() {
//    return (writeIndex + BUFFER_SIZE - readIndex) % BUFFER_SIZE;
//}

// 判断满的条件： (writeIndex + 1) % BUFFER_SIZE == readIndex
uint8_t Command_IsFull(void) {
    return ((writeIndex + 1) % BUFFER_SIZE) == readIndex;
}
uint16_t Command_GetLength(void) {
    return (writeIndex + BUFFER_SIZE - readIndex) % BUFFER_SIZE;
}
uint16_t Command_GetRemain(void) {
    return BUFFER_SIZE - 1 - Command_GetLength(); // 牺牲一个字节
}
/**
* @brief 计算缓冲区剩余空间
* @return 剩余空间
* @retval 0 缓冲区已满
* @retval 1~BUFFER_SIZE-1 剩余空间
* @retval BUFFER_SIZE 缓冲区为空
*/
//uint8_t Command_GetRemain() {
//    return BUFFER_SIZE - Command_GetLength();
//}

/**
* @brief 向缓冲区写入数据
* @param data 要写入的数据指针
* @param length 要写入的数据长度
* @return 写入的数据长度
*/
uint8_t Command_Write(uint8_t *data, uint8_t length)
{
    if(length >= BUFFER_SIZE)
    {
        return 0;
    }

    if(Command_GetRemain() < length)
    {
        uint16_t need =
            length - Command_GetRemain();

        Command_AddReadIndex(need);
    }
    // 使用memcpy函数将数据写入缓冲区
    if (writeIndex + length < BUFFER_SIZE) {
        memcpy(buffer + writeIndex, data, length);
        writeIndex += length;
    } else {
        uint8_t firstLength = BUFFER_SIZE - writeIndex;
        memcpy(buffer + writeIndex, data, firstLength);
        memcpy(buffer, data + firstLength, length - firstLength);
        writeIndex = length - firstLength;
    }
    writeIndex %= BUFFER_SIZE;
    return length;
}

/**
* @brief 尝试获取一条指令
* @param command 指令存放指针
* @return 获取的指令长度
* @retval 0 没有获取到指令
*/
#define COMMAND_LENGTH 13
#define CRC_START_IDX  0
#define CRC_END_IDX    9   // 10个字节: 0~9

uint8_t Command_GetCommand(uint8_t *command, uint8_t cmd_length) {
    // 确保目标缓冲区足够大
    if (cmd_length < COMMAND_LENGTH) return 0;

    while (1) {
        uint16_t available = Command_GetLength();
        if (available < COMMAND_MIN_LENGTH) {
            return 0;
        }

        // 查找包头
        if (Command_Read(readIndex) != 0x55) {
            Command_AddReadIndex(1);
            continue;
        }

        // 缓冲区是否有足够数据容纳完整指令
        if (available < COMMAND_LENGTH) {
            return 0;
        }

        // 检查包尾
        if (Command_Read(readIndex + COMMAND_LENGTH - 1) != 0xAA) {
            Command_AddReadIndex(1);
            continue;
        }

        // ------ CRC 校验 ------
        // 1. 从缓冲区读取 CRC 字段（两个字节）
        uint8_t crc_low  = Command_Read(readIndex + 10);
        uint8_t crc_high = Command_Read(readIndex + 11);
        uint16_t packet_crc = ((uint16_t)crc_high << 8) | crc_low;

        // 2. 计算数据的 CRC（偏移 0~9）
        // 为了计算，需要将这部分数据复制到临时数组，或者直接循环读取
        uint8_t data_for_crc[10];
        for (uint8_t i = 0; i < 10; i++) {
            data_for_crc[i] = Command_Read(readIndex + i);
        }
        uint16_t calc_crc = Calculate_CRC16(data_for_crc, 0, 9); // 使用已有的函数

        // 3. 比较
        if (calc_crc != packet_crc) {
            // CRC 错误，跳过当前包头（0x55），继续搜索
            Command_AddReadIndex(1);
            continue;
        }
        // ------ CRC 校验通过 ------

        // 拷贝整个指令到用户缓冲区
        memset(command, 0, cmd_length);
        for (uint8_t i = 0; i < COMMAND_LENGTH; i++) {
            command[i] = Command_Read(readIndex + i);
        }
        Command_AddReadIndex(COMMAND_LENGTH);
        return COMMAND_LENGTH;
    }
}





