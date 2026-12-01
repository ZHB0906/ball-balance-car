/**
 * @file    jy61p.c
 * @brief   JY61P IMU 驱动实现
 * @note    使用 UART0 DMA 接收 33 字节数据帧，在 UART 空闲中断中解析
 *          数据帧格式：3 包 × 11B = 0x55 + type + data[8] + checksum
 *          type: 0x51=加速度, 0x52=角速度, 0x53=欧拉角
 */
#include "jy61p.h"

WIT_Data_t wit_data;        // 全局 IMU 解析结果
char rxBuffer[33];           // DMA 接收缓冲区（33 字节 = 3 包 × 11B）
uint8_t packCnt = 0;         // 当前处理的包序号（0/1/2 循环）
char checkSum = 0;           // 校验和计算

/**
 * @brief  IMU UART DMA 初始化
 * @note   配置 DMA 通道从 UART0 RX FIFO 搬运 33 字节到 rxBuffer
 */
void IMU_Init(void)
{
    DL_DMA_setSrcAddr(DMA, DMA_IMU_CHAN_ID, (uint32_t)(&IMU_INST->RXDATA));
    DL_DMA_setDestAddr(DMA, DMA_IMU_CHAN_ID, (uint32_t) &rxBuffer[0]);
    DL_DMA_setTransferSize(DMA, DMA_IMU_CHAN_ID, 33);
    DL_DMA_enableChannel(DMA, DMA_IMU_CHAN_ID);
    NVIC_EnableIRQ(IMU_INST_INT_IRQN);
}

const  WIT_Data_t*get_imu_measure_point()
{
    return&wit_data;
}

uint8_t rxSize = 0;  // 已接收字节数

/**
 * @brief  UART0 中断处理（IMU 数据接收完成）
 * @note   1. 停 DMA，补收 FIFO 残余 → 2. 按 11B 帧解析 → 3. 重新启动 DMA
 *         每收到 11 字节校验通过后解析一包数据
 */
void IMU_INST_IRQHandler(void)
{

    // ① 暂停 DMA，读取已传输字节数
    DL_DMA_disableChannel(DMA, DMA_IMU_CHAN_ID);
    rxSize = 33 - DL_DMA_getTransferSize(DMA, DMA_IMU_CHAN_ID);
    
    // ② 补收 FIFO 中残余数据
    if(DL_UART_isRXFIFOEmpty(IMU_INST) == false)
        rxBuffer[rxSize++] = DL_UART_receiveData(IMU_INST);

    // ③ 逐包解析（每包 11 字节）
    while(rxSize >= 11)
    {
        checkSum = 0;

        // 计算校验和（前 10 字节累加）
        for(int i = packCnt * 11; i < (packCnt + 1) * 11 - 1; i++)
        {
            checkSum += rxBuffer[i];
        }

    // ④ 校验帧头与校验和
    if((rxBuffer[packCnt * 11] == 0x55) && (checkSum == rxBuffer[packCnt * 11 + 10]))
        {
            if(rxBuffer[packCnt*11+1] == 0x51)
            {
                wit_data.ax = (int16_t)((rxBuffer[packCnt*11+3]<<8)|rxBuffer[packCnt*11+2]) / 2.048; //mg
                wit_data.ay = (int16_t)((rxBuffer[packCnt*11+5]<<8)|rxBuffer[packCnt*11+4]) / 2.048; //mg
                wit_data.az = (int16_t)((rxBuffer[packCnt*11+7]<<8)|rxBuffer[packCnt*11+6]) / 2.048; //mg
                wit_data.temperature =  (int16_t)((rxBuffer[packCnt*11+9]<<8)|rxBuffer[packCnt*11+8]) / 100.0; //°C
            }
            else if(rxBuffer[packCnt*11+1] == 0x52)
            {
                wit_data.gx = (int16_t)((rxBuffer[packCnt*11+3]<<8)|rxBuffer[packCnt*11+2]) / 16.384; //°/S
                wit_data.gy = (int16_t)((rxBuffer[packCnt*11+5]<<8)|rxBuffer[packCnt*11+4]) / 16.384; //°/S
                wit_data.gz = (int16_t)((rxBuffer[packCnt*11+7]<<8)|rxBuffer[packCnt*11+6]) / 16.384; //°/S
            }
            else if(rxBuffer[packCnt*11+1] == 0x53)
            {
                wit_data.roll  = (int16_t)((rxBuffer[packCnt*11+3]<<8)|rxBuffer[packCnt*11+2]) / 32768.0 * 180.0; //°
                wit_data.pitch = (int16_t)((rxBuffer[packCnt*11+5]<<8)|rxBuffer[packCnt*11+4]) / 32768.0 * 180.0; //°
                wit_data.yaw   = (int16_t)((rxBuffer[packCnt*11+7]<<8)|rxBuffer[packCnt*11+6]) / 32768.0 * 180.0; //°
                wit_data.version = (int16_t)((rxBuffer[packCnt*11+9]<<8)|rxBuffer[packCnt*11+8]);
            }
        }

    
    packCnt++;
    packCnt %= 3;       // 3 包一轮回
    rxSize -= 11;        // 已处理 11 字节
    }
    
    // ⑤ 清除 FIFO 残余，重启 DMA 等待下一帧
    uint8_t dummy[4];
    DL_UART_drainRXFIFO(IMU_INST, dummy, 4);

    DL_DMA_setDestAddr(DMA, DMA_IMU_CHAN_ID, (uint32_t)&rxBuffer[0]);
    DL_DMA_setTransferSize(DMA, DMA_IMU_CHAN_ID, 33);
    DL_DMA_enableChannel(DMA, DMA_IMU_CHAN_ID);
}
