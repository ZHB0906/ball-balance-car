/**
 * @file    uart.c
 * @brief   串口收发驱动实现（UART1 中断发送 + 环形缓冲区接收）
 * @note    发送：中断逐字节发送，tx_busy 防止发送冲突
 *          接收：中断逐字节写入环形缓冲区，主循环调用 uart_get_command() 提取指令
 *          指令协议：13 字节固定帧，含帧头/帧尾/CRC16 校验
 */
#include "ti_msp_dl_config.h"
#include "uart.h"
#include "jy61p.h"
#include <string.h>

/*===========================================================================
 * TX 发送相关
 *===========================================================================*/
volatile uint8_t tx_busy = 0;   // 发送忙标志（1=正在发送）
uint8_t tx_buffer[64];           // 发送缓冲区
volatile uint8_t tx_len = 0;    // 待发送总长度
volatile uint8_t tx_idx = 0;    // 当前发送索引

/*===========================================================================
 * RX 环形缓冲区
 *===========================================================================*/
static uint8_t  rx_ringbuf[UART_RX_BUFFER_SIZE];
static uint16_t rx_read_idx  = 0;   // 读索引（主循环消费）
static uint16_t rx_write_idx = 0;   // 写索引（ISR 生产）

/*===========================================================================
 * 解析后的设备控制值（全局，供其他模块读取）
 *===========================================================================*/
static uint16_t g_value1 = 0;
static uint16_t g_value2 = 0;
static uint16_t g_value3 = 0;
static uint16_t g_value4 = 0;

/*===========================================================================
 * 环形缓冲区内部辅助函数
 *===========================================================================*/

/**
 * @brief  获取环形缓冲区中可读数据长度
 */
static uint16_t ringbuf_get_length(void)
{
    return (rx_write_idx + UART_RX_BUFFER_SIZE - rx_read_idx) % UART_RX_BUFFER_SIZE;
}

/**
 * @brief  获取环形缓冲区剩余空间（牺牲 1 字节防溢出）
 */
static uint16_t ringbuf_get_remain(void)
{
    return UART_RX_BUFFER_SIZE - 1 - ringbuf_get_length();
}

/**
 * @brief  从读索引偏移 i 处读取一个字节（不移动读指针）
 */
static uint8_t ringbuf_peek(uint16_t offset)
{
    uint16_t index = (rx_read_idx + offset) % UART_RX_BUFFER_SIZE;
    return rx_ringbuf[index];
}

/**
 * @brief  读指针前进 n 字节（丢弃数据）
 */
static void ringbuf_skip(uint16_t n)
{
    rx_read_idx = (rx_read_idx + n) % UART_RX_BUFFER_SIZE;
}

/**
 * @brief  向环形缓冲区写入数据（ISR 中调用）
 * @note   缓冲区满时覆盖旧数据（丢弃最老的数据腾出空间）
 */
static uint8_t ringbuf_write(uint8_t *data, uint8_t length)
{
    if (length >= UART_RX_BUFFER_SIZE) return 0;

    /* 空间不足时丢弃旧数据 */
    if (ringbuf_get_remain() < length) {
        uint16_t need = length - ringbuf_get_remain();
        ringbuf_skip(need);
    }

    if (rx_write_idx + length < UART_RX_BUFFER_SIZE) {
        memcpy(rx_ringbuf + rx_write_idx, data, length);
        rx_write_idx += length;
    } else {
        uint8_t first = UART_RX_BUFFER_SIZE - rx_write_idx;
        memcpy(rx_ringbuf + rx_write_idx, data, first);
        memcpy(rx_ringbuf, data + first, length - first);
        rx_write_idx = length - first;
    }
    rx_write_idx %= UART_RX_BUFFER_SIZE;
    return length;
}

/*===========================================================================
 * CRC16 校验（Modbus 标准）
 *===========================================================================*/

/**
 * @brief  计算 CRC16（Modbus 多项式 0xA001）
 * @param  data       数据指针
 * @param  start_byte 起始字节索引（含）
 * @param  end_byte   结束字节索引（含）
 * @return 16 位 CRC 值
 */
uint16_t uart_calc_crc16(const uint8_t *data, uint8_t start_byte, uint8_t end_byte)
{
    uint16_t crc = 0xFFFF;
    for (uint8_t i = start_byte; i <= end_byte; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc >>= 1;
        }
    }
    return crc;
}

/*===========================================================================
 * RX 公共接口
 *===========================================================================*/

/**
 * @brief  向环形缓冲区写入数据（ISR 中调用）
 */
uint8_t uart_rx_write(uint8_t *data, uint8_t length)
{
    return ringbuf_write(data, length);
}

/**
 * @brief  从环形缓冲区提取一条完整指令
 * @note   协议：0x55 | len(1B) | data[8B] | crc16(2B) | 0xAA，共 13 字节
 *         自动搜索帧头、校验帧尾和 CRC16，校验失败则丢弃并继续搜索
 * @return 提取到的指令长度（13），0 表示无完整指令或缓冲区数据不足
 */
uint8_t uart_get_command(uint8_t *command, uint8_t max_len)
{
    if (max_len < UART_COMMAND_LENGTH) return 0;

    while (1) {
        uint16_t available = ringbuf_get_length();
        if (available < 4) {
            return 0;  // 不足最小帧长（帧头+长度+CRC低字节或帧尾）
        }

        /* 搜索帧头 0x55 */
        if (ringbuf_peek(0) != 0x55) {
            ringbuf_skip(1);
            continue;
        }

        /* 检查是否有足够数据容纳完整一帧 */
        if (available < UART_COMMAND_LENGTH) {
            return 0;
        }

        /* 检查帧尾 0xAA */
        if (ringbuf_peek(UART_COMMAND_LENGTH - 1) != 0xAA) {
            ringbuf_skip(1);
            continue;
        }

        /* 提取 CRC 字段（第 10、11 字节） */
        uint8_t crc_low  = ringbuf_peek(10);
        uint8_t crc_high = ringbuf_peek(11);
        uint16_t packet_crc = ((uint16_t)crc_high << 8) | crc_low;

        /* 计算 CRC（覆盖字节 0~9） */
        uint8_t data_for_crc[10];
        for (uint8_t i = 0; i < 10; i++) {
            data_for_crc[i] = ringbuf_peek(i);
        }
        uint16_t calc_crc = uart_calc_crc16(data_for_crc, 0, 9);

        /* CRC 校验失败，丢弃帧头，继续搜索 */
        if (calc_crc != packet_crc) {
            ringbuf_skip(1);
            continue;
        }

        /* 校验通过，拷贝整帧并移动读指针 */
        memset(command, 0, max_len);
        for (uint8_t i = 0; i < UART_COMMAND_LENGTH; i++) {
            command[i] = ringbuf_peek(i);
        }
        ringbuf_skip(UART_COMMAND_LENGTH);
        return UART_COMMAND_LENGTH;
    }
}

/**
 * @brief  处理并解析控制指令包
 */
void uart_process_packet(uint8_t *data)
{
    DeviceControlPacket *packet = (DeviceControlPacket *)data;

    /* 校验包头包尾 */
    if (packet->header != 0x55 || packet->footer != 0xAA) {
        return;
    }

    /* 校验长度位 */
    if (packet->length_byte != sizeof(DeviceControlPacket)) {
        return;
    }

    /* 校验 CRC16（手动组合，避免 M0+ 非对齐 16 位访问） */
    uint16_t calc_crc = uart_calc_crc16(data, UART_CRC_START_IDX, UART_CRC_END_IDX);
    uint16_t pkt_crc = ((uint16_t)packet->crc_high << 8) | packet->crc_low;
    if (calc_crc != pkt_crc) {
        return;
    }

    /* 解析数据字段 */
    g_value1 = ((uint16_t)packet->data1_high << 8) | packet->data1_low;
    g_value2 = ((uint16_t)packet->data2_high << 8) | packet->data2_low;
    g_value3 = ((uint16_t)packet->data3_high << 8) | packet->data3_low;
    g_value4 = ((uint16_t)packet->data4_high << 8) | packet->data4_low;
}

/**
 * @brief  获取已解析的设备控制值
 */
DeviceValues uart_get_values(void)
{
    DeviceValues values;
    values.sign  = g_value1;
    values.angle = g_value2;
    values.pos_x = g_value3;
    values.pos_y = g_value4;
    return values;
}

/*===========================================================================
 * 视觉通信解析
 *===========================================================================*/

volatile uint32_t g_sys_tick = 0;               // 系统时钟（TIMG0 ISR 递增）
static VisionPacket_t g_latest_vision_packet;   // 全局最新视觉数据包

/**
 * @brief  计算 Modbus CRC16（与 uart_calc_crc16 相同算法，简化入参）
 */
static uint16_t Vision_CRC16_Modbus(uint8_t *data, uint8_t len)
{
    uint16_t crc = 0xFFFF;
    if (data == NULL) return 0;

    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc >>= 1;
        }
    }
    return crc;
}

/**
 * @brief  解析单帧视觉数据（校验帧格式 + CRC + 提取业务字段）
 * @note   帧格式（13 字节）：
 *         [0]=0x55 [1]=13 [2-9]=4×uint16(大端) [10-11]=CRC16(小端) [12]=0xAA
 */
uint8_t Vision_ParseFrame(uint8_t *frame, VisionPacket_t *pkt)
{
    if ((frame == NULL) || (pkt == NULL)) return 0;

    /* 帧格式校验 */
    if ((frame[0] != VISION_FRAME_HEAD) ||
        (frame[1] != VISION_FRAME_LEN) ||
        (frame[12] != VISION_FRAME_TAIL)) {
        return 0;
    }

    /* CRC 校验（前 10 字节） */
    uint16_t crc_calc = Vision_CRC16_Modbus(frame, 10);
    uint16_t crc_recv = (uint16_t)frame[10] | ((uint16_t)frame[11] << 8);
    if (crc_calc != crc_recv) {
        return 0;
    }

    memset(pkt, 0, sizeof(VisionPacket_t));

    /* 解析 4 个 uint16 字段（大端：高字节在前） */
    pkt->sign  = ((uint16_t)frame[2] << 8) | frame[3];
    pkt->angle = ((uint16_t)frame[4] << 8) | frame[5];
    pkt->pos_x = ((uint16_t)frame[6] << 8) | frame[7];
    pkt->pos_y = ((uint16_t)frame[8] << 8) | frame[9];

    /* 拆解 sign 字段 */
    pkt->vision_mode = pkt->sign / 100;
    pkt->cmd         = (pkt->sign % 100) / 10;
    pkt->grip_action = pkt->sign % 10;

    /* 对齐标志 */
    pkt->align_flag = (pkt->angle == 1) ? 1 : 0;

    pkt->is_valid = 1;
    pkt->last_update_tick = g_sys_tick;

    /* 同步更新 DeviceValues（兼容旧接口） */
    g_value1 = pkt->sign;
    g_value2 = pkt->angle;
    g_value3 = pkt->pos_x;
    g_value4 = pkt->pos_y;

    return 1;
}

/**
 * @brief  从环形缓冲区提取并解析所有待处理帧
 * @note   主循环中周期性调用，一次性消费全部缓冲数据
 *         无双缓冲/无队列——ISR 写环形缓冲，主循环读环形缓冲
 */
void Vision_UpdateFromUart(void)
{
    uint8_t cmd[VISION_FRAME_LEN];
    VisionPacket_t pkt;

    /* 循环提取，直到缓冲区无完整帧 */
    while (uart_get_command(cmd, sizeof(cmd)) == VISION_FRAME_LEN) {
        if (Vision_ParseFrame(cmd, &pkt)) {
            g_latest_vision_packet = pkt;
        }
    }
}

/**
 * @brief  获取最新有效视觉数据包
 */
uint8_t Vision_GetLatestPacket(VisionPacket_t *pkt)
{
    if (pkt == NULL) return 0;
    *pkt = g_latest_vision_packet;
    return g_latest_vision_packet.is_valid;
}

/**
 * @brief  检测视觉数据是否超时
 */
uint8_t Vision_IsTimeout(void)
{
    if (g_latest_vision_packet.is_valid == 0) {
        return 1;
    }
    return ((g_sys_tick - g_latest_vision_packet.last_update_tick) > VISION_TIMEOUT_TICKS) ? 1 : 0;
}

/*===========================================================================
 * TX 发送函数（保持不变）
 *===========================================================================*/

/**
 * @brief  发送 IMU 原始数据帧（二进制协议）
 * @note   帧结构（~32B）:
 *         0xAA 0x55 | pitch(4B float) | roll(4B float) | yaw(4B float)
 *         | ax(2B int16) | ay(2B) | az(2B) | checksum(1B) | 0x55 0xAA
 */
void uart_send_imu_data(void)
{
    if(tx_busy) return;
    
    const WIT_Data_t *data = get_imu_measure_point();
    
    uint8_t *buf = (uint8_t *)tx_buffer;
    int idx = 0;
    
    buf[idx++] = 0xAA;
    buf[idx++] = 0x55;
    
    float pitch = data->pitch;
    float roll = data->roll;
    float yaw = data->yaw;
    
    uint8_t *p_pitch = (uint8_t *)&pitch;
    uint8_t *p_roll = (uint8_t *)&roll;
    uint8_t *p_yaw = (uint8_t *)&yaw;
    
    for(int i=0; i<4; i++) buf[idx++] = p_pitch[i];
    for(int i=0; i<4; i++) buf[idx++] = p_roll[i];
    for(int i=0; i<4; i++) buf[idx++] = p_yaw[i];
    
    int16_t ax = data->ax;
    int16_t ay = data->ay;
    int16_t az = data->az;
    
    buf[idx++] = ax >> 8;
    buf[idx++] = ax & 0xFF;
    buf[idx++] = ay >> 8;
    buf[idx++] = ay & 0xFF;
    buf[idx++] = az >> 8;
    buf[idx++] = az & 0xFF;
    
    uint8_t checksum = 0;
    for(int i=2; i<idx; i++) checksum += buf[i];
    buf[idx++] = checksum;
    
    buf[idx++] = 0x55;
    buf[idx++] = 0xAA;
    
    tx_len = idx;
    tx_idx = 0;
    tx_busy = 1;
    
    DL_UART_Main_transmitData(Gimbal_ur_INST, buf[tx_idx++]);
}

/**
 * @brief  有符号整数转字符串
 */
static void int_to_str(char *str, int32_t val)
{
    char temp[12];
    int i = 0;
    
    // 处理负数
    if (val < 0)
    {
        *str++ = '-';
        val = -val;
    }
    
    if (val == 0)
        temp[i++] = '0';
    else
    {
        while (val > 0)
        {
            temp[i++] = (val % 10) + '0';
            val /= 10;
        }
    }
    
    while (i > 0)
        *str++ = temp[--i];
    
    *str = '\0';
}

/**
 * @brief  发送格式化调试信息（文本格式）
 * @param  timer_ms     圈速计时（毫秒）
 * @param  current_laps 当前圈数
 * @param  distance     累计距离（脉冲数）
 * @note   输出示例: "T:18432 L:0 D:12345\r\n"
 */
void uart_send_yaw_data(uint32_t timer_ms, uint8_t current_laps, int32_t distance)
{
    if(tx_busy) return;
    
    char str_buf[64];
    char *ptr = str_buf;
    
    *ptr++ = 'T';
    *ptr++ = ':';
    
    int_to_str(ptr, (int32_t)timer_ms);
    while (*ptr) ptr++;
    
    *ptr++ = ' ';
    *ptr++ = 'L';
    *ptr++ = ':';
    *ptr++ = current_laps + '0';
    
    *ptr++ = ' ';
    *ptr++ = 'D';
    *ptr++ = ':';
    
    int_to_str(ptr, distance);
    while (*ptr) ptr++;
    
    *ptr++ = '\r';
    *ptr++ = '\n';
    *ptr = '\0';
    
    // 复制到tx_buffer
    uint8_t *buf = (uint8_t *)tx_buffer;
    int idx = 0;
    while (idx < 64 && str_buf[idx])
    {
        buf[idx] = str_buf[idx];
        idx++;
    }
    
    tx_len = idx;
    tx_idx = 0;
    tx_busy = 1;
    
    DL_UART_Main_transmitData(Gimbal_ur_INST, buf[tx_idx++]);
}

/**
 * @brief  UART1 发送中断初始化（使能 NVIC）
 */
void uart_tx_init(void)
{
    NVIC_EnableIRQ(Gimbal_ur_INST_INT_IRQN);
}

/**
 * @brief  UART1 中断处理（TX 逐字节发送 + RX 写入环形缓冲区）
 * @note   在 SysConfig 中配置为 UART1_IRQHandler
 */
void Gimbal_ur_INST_IRQHandler(void)
{
    uint32_t intStatus = DL_UART_Main_getEnabledInterruptStatus(Gimbal_ur_INST,
        DL_UART_MAIN_INTERRUPT_TX | DL_UART_MAIN_INTERRUPT_RX);

    /* TX 中断：发送下一字节或完成 */
    if (intStatus & DL_UART_MAIN_INTERRUPT_TX)
    {
        if (tx_idx < tx_len)
        {
            DL_UART_Main_transmitData(Gimbal_ur_INST, tx_buffer[tx_idx++]);
        }
        else
        {
            tx_busy = 0;  // 发送完成，释放忙标志
        }
        DL_UART_Main_clearInterruptStatus(Gimbal_ur_INST, DL_UART_MAIN_INTERRUPT_TX);
    }

    /* RX 中断：逐字节写入环形缓冲区 */
    if (intStatus & DL_UART_MAIN_INTERRUPT_RX)
    {
        uint8_t rx_byte = DL_UART_Main_receiveData(Gimbal_ur_INST);
        uart_rx_write(&rx_byte, 1);
        DL_UART_Main_clearInterruptStatus(Gimbal_ur_INST, DL_UART_MAIN_INTERRUPT_RX);
    }
}