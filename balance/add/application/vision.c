
/**
  ******************************************************************************
  * @file    vision.c
  * @brief   视觉通信解析模块
  *          实现串口数据接收、Modbus CRC16校验、视觉帧解析、数据缓存与超时检测
  *          基于FreeRTOS队列与串口环形缓冲，实现视觉数据的稳定接收与解析
  ******************************************************************************
  */

#include "vision.h"          // 视觉模块头文件，包含类型定义、帧格式宏定义
#include "Buffer_usart.h"    // 串口缓冲模块头文件，提供环形缓冲读写接口
#include "task.h"
#include <string.h>          // 标准库字符串头文件，提供memset等内存操作函数

#define VISION_QUEUE_BUDGET_PER_RUN  4U
#define VISION_TASK_PERIOD_MS         2U

uint8_t command[50];                // 通用命令数据缓存数组
DeviceValues values = {0};          // 设备数值结构体，存储解析后的核心视觉字段

VisionPacket_t g_latest_vision_packet = {0};  // 全局最新视觉数据包，保存解析完成的有效数据
uint8_t g_uart_is_initialized = 0;            // 串口初始化标志位：0=未初始化，1=已初始化

/**
  * @brief  确保串口已初始化（懒加载机制）
  * @note   首次调用时执行串口初始化，后续调用直接跳过，避免重复初始化
  * @param  无
  * @retval 无
  */
static void Vision_EnsureUartInit(void)
{
    if (g_uart_is_initialized == 0)  // 检测串口是否未初始化
    {
        UART_Init();                 // 调用底层串口初始化函数
        g_uart_is_initialized = 1;   // 标记串口已完成初始化
    }
}

/**
  * @brief  计算Modbus协议标准CRC16校验值
  * @param  data: 待校验数据的起始指针
  * @param  len:  待校验数据的长度（单位：字节）
  * @retval 计算得到的16位CRC校验结果
  */
uint16_t Vision_CRC16_Modbus(uint8_t *data, uint8_t len)
{
    uint16_t crc = 0xFFFF;  // CRC寄存器初始值，Modbus CRC16固定为0xFFFF
    uint8_t i;
    uint8_t j;

    if (data == NULL)       // 空指针入参防护
    {
        return 0;
    }

    for (i = 0; i < len; i++)      // 逐字节遍历待校验数据
    {
        crc ^= data[i];            // 当前数据字节与CRC寄存器低8位异或
        for (j = 0; j < 8; j++)    // 逐位处理当前字节的8个bit
        {
            if ((crc & 0x0001) != 0)  // 判断CRC最低位是否为1
            {
                // 最低位为1：右移1位后，异或Modbus标准多项式0xA001
                crc = (crc >> 1) ^ 0xA001;
            }
            else
            {
                crc >>= 1;  // 最低位为0：直接右移1位
            }
        }
    }

    return crc;  // 返回最终CRC计算值
}

/**
  * @brief  解析单帧视觉数据，校验帧格式与CRC，提取业务字段
  * @param  frame: 输入原始帧数据的起始指针
  * @param  pkt:   输出解析结果的数据包结构体指针
  * @retval 1 = 解析成功，数据有效；0 = 解析失败（格式错误/CRC错误/空指针）
  */
uint8_t Vision_ParseFrame(uint8_t *frame, VisionPacket_t *pkt)
{
    uint16_t crc_calc;  // 本地计算得到的CRC值
    uint16_t crc_recv;  // 从帧中读取到的CRC值

    if ((frame == NULL) || (pkt == NULL))  // 入参空指针校验
    {
        return 0;
    }

    // 帧格式合法性校验：帧头、固定帧长、帧尾
    if ((frame[0] != VISION_FRAME_HEAD) ||     // 字节0：帧头标识
        (frame[1] != VISION_FRAME_LEN_BYTE) || // 字节1：帧长度固定值
        (frame[12] != VISION_FRAME_TAIL))      // 字节12：帧尾标识
    {
        return 0;
    }

    // CRC校验：对前10字节数据计算CRC，与帧内第10、11字节的CRC字段对比
    crc_calc = Vision_CRC16_Modbus(frame, 10);
    // CRC存储格式：低字节在前，高字节在后（小端）
    crc_recv = (uint16_t)frame[10] | ((uint16_t)frame[11] << 8);
    if (crc_calc != crc_recv)
    {
        return 0;  // CRC校验不通过，判定为无效帧
    }

    memset(pkt, 0, sizeof(VisionPacket_t));  // 清空输出结构体
    // 按大端格式解析16位业务字段（高字节在前，低字节在后）
    pkt->sign  = ((uint16_t)frame[2] << 8) | frame[3];  // 综合标志位：模式+命令+动作
    pkt->angle = ((uint16_t)frame[4] << 8) | frame[5];  // 角度值/对齐状态
    pkt->pos_x = ((uint16_t)frame[6] << 8) | frame[7];  // 目标X坐标
    pkt->pos_y = ((uint16_t)frame[8] << 8) | frame[9];  // 目标Y坐标

    // 拆解sign字段，细分业务状态
    pkt->vision_mode  = pkt->sign / 100;        // 视觉工作模式（百位）
    pkt->cmd          = (pkt->sign % 100) / 10; // 命令类型（十位）
    pkt->grip_action  = pkt->sign % 10;         // 夹爪动作指令（个位）
    pkt->align_flag   = (pkt->angle == 1) ? 1 : 0;  // 对齐标志：angle=1表示已对齐

    pkt->is_valid = 1;                          // 标记当前数据包为有效数据
    pkt->last_update_tick = HAL_GetTick();      // 记录本次数据更新的系统时间戳

    return 1;  // 帧解析成功
}

/**
  * @brief  从串口接收队列读取数据，组帧解析并更新全局视觉数据
  * @note   从FreeRTOS串口接收队列取出数据写入环形缓冲，
  *         再从缓冲中提取完整帧进行解析，更新全局最新数据包
  * @param  无
  * @retval 无
  */
void Vision_UpdateFromUart(void)
{
    RxQueueMsg_t msg;               // 串口接收队列的消息结构体
    uint8_t cmd[VISION_FRAME_LEN];  // 单帧数据缓存数组
    VisionPacket_t pkt;             // 临时解析结果结构体
    uint8_t processed_messages = 0U;

    Vision_EnsureUartInit();  // 确保串口已完成初始化

    if (xUartRxQueue == NULL)  // 接收队列为空指针防护
    {
        return;
    }

    /*
     * 每次只处理固定数量的队列消息，防止视觉数据持续到达时
     * 本任务一直不让出CPU。未处理消息留到下一个2ms周期。
     */
    while ((processed_messages < VISION_QUEUE_BUDGET_PER_RUN) &&
           (xQueueReceive(xUartRxQueue, &msg, 0) == pdTRUE))
    {
        processed_messages++;

        // 将队列中的串口数据写入环形缓冲，用于后续组帧
        Command_Write(msg.data, (uint8_t)msg.len);

        // 循环从环形缓冲中提取完整帧，直到不足一帧长度
        while (Command_GetCommand(cmd, sizeof(cmd)) == VISION_FRAME_LEN)
        {
            if (Vision_ParseFrame(cmd, &pkt) != 0)  // 帧解析成功
            {
                taskENTER_CRITICAL();
                g_latest_vision_packet = pkt;  // 更新全局最新数据包

                // 同步更新设备数值结构体，供外部模块快速读取核心字段
                values.sign  = pkt.sign;
                values.angle = pkt.angle;
                values.pos_x = pkt.pos_x;
                values.pos_y = pkt.pos_y;
                taskEXIT_CRITICAL();
            }
        }
    }
}

/**
  * @brief  获取最新的有效视觉数据包
  * @param  pkt: 输出参数，用于拷贝最新数据包内容
  * @retval 1 = 数据包有效；0 = 数据包无效或入参空指针
  */
uint8_t Vision_GetLatestPacket(VisionPacket_t *pkt)
{
    uint8_t is_valid;

    if (pkt == NULL)  // 空指针入参防护
    {
        return 0;
    }

    taskENTER_CRITICAL();
    *pkt = g_latest_vision_packet;  // 拷贝全局最新数据包到输出地址
    is_valid = g_latest_vision_packet.is_valid;
    taskEXIT_CRITICAL();

    return is_valid;  // 返回数据包的有效性状态
}

/**
  * @brief  检测视觉数据是否超时
  * @param  无
  * @retval 1 = 超时/无有效数据；0 = 数据有效且未超时
  */
uint8_t Vision_IsTimeout(void)
{
    uint8_t is_valid;
    uint32_t last_update_tick;

    taskENTER_CRITICAL();
    is_valid = g_latest_vision_packet.is_valid;
    last_update_tick = g_latest_vision_packet.last_update_tick;
    taskEXIT_CRITICAL();

    if (is_valid == 0U)  // 无有效数据，直接判定为超时
    {
        return 1;
    }

    // 计算当前时间与上次更新时间的差值，超过阈值则判定超时
    return ((HAL_GetTick() - last_update_tick) > VISION_TIMEOUT_MS) ? 1U : 0U;
}

/**
  * @brief  FreeRTOS视觉任务入口函数
  * @note   串口队列和环形缓冲只由本任务消费；主任务只读取带临界区保护的最新包
  * @param  argument: 任务入参（未使用）
  * @retval 无
  */
void vision_task(void const * argument)
{
    (void)argument;               // 消除未使用参数的编译警告
    Vision_EnsureUartInit();      // 任务启动时提前完成串口初始化

    for (;;)
    {
        Vision_UpdateFromUart();
        osDelay(VISION_TASK_PERIOD_MS);
    }
}

