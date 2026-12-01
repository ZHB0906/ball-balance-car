#include "jy901s.h"
#include "string.h"

// 内部变量用static修饰，只在本文件内可见
 UART_HandleTypeDef *jy901s_huart;
 uint8_t rx_buf[1];          // 单字节接收缓冲区
 uint8_t frame_buf[11];      // 数据帧缓冲区，11字节
 uint8_t frame_index = 0;    // 帧缓冲区索引
 JY901S_Data_t jy901s_data;  // 解析后的数据

// 维特智能指令定义
#define JY901S_CMD_UNLOCK       {0xFF, 0xAA, 0x69, 0x88, 0xB5}  // 解锁
#define JY901S_CMD_SAVE         {0xFF, 0xAA, 0x00, 0x00, 0x00}  // 保存
#define JY901S_CMD_CALIB_GYRO   {0xFF, 0xAA, 0x01, 0x01, 0x00}  // 陀螺仪校准
#define JY901S_CMD_CALIB_ACCEL  {0xFF, 0xAA, 0x01, 0x00, 0x00}  // 加速度计校准
#define JY901S_CMD_RESET_YAW    {0xFF, 0xAA, 0x01, 0x04, 0x00}  // 航向角归零
#define JY901S_CMD_SET_RATE     {0xFF, 0xAA, 0x03, 0x00, 0x00}  // 设置输出速率（需补充参数）
#define JY901S_CMD_SET_BAUD     {0xFF, 0xAA, 0x04, 0x00, 0x00}  // 设置波特率（需补充参数）

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    jy901s_rx_handler();
  }
}

/**
 * @brief  JY901S初始化函数
 * @param  huart: 串口句柄，如&huart6
 * @retval 无
 */
void jy901s_init(UART_HandleTypeDef *huart)
{
    jy901s_huart = huart;
    memset(&jy901s_data, 0, sizeof(JY901S_Data_t));
    frame_index = 0;

    HAL_UART_Receive_IT(jy901s_huart, rx_buf, 1);
}

/**
 * @brief  发送指令到JY901S
 * @param  cmd: 指令数据指针
 * @param  len: 指令长度
 * @retval 无
 */
static void jy901s_send_cmd(uint8_t *cmd, uint16_t len)
{
    HAL_UART_Transmit(jy901s_huart, cmd, len, 100);
}

/**
 * @brief  解锁配置（修改配置前必须先解锁）
 * @retval 无
 */
void jy901s_unlock(void)
{
    uint8_t cmd[] = JY901S_CMD_UNLOCK;
    jy901s_send_cmd(cmd, sizeof(cmd));
    HAL_Delay(10);
}

/**
 * @brief  保存配置（修改配置后必须保存）
 * @retval 无
 */
void jy901s_save(void)
{
    uint8_t cmd[] = JY901S_CMD_SAVE;
    jy901s_send_cmd(cmd, sizeof(cmd));
    HAL_Delay(100);
}

/**
 * @brief  设置波特率
 * @param  baud: 0-9600, 1-19200, 2-38400, 3-57600, 4-115200, 5-230400, 6-460800
 * @retval 无
 */
void jy901s_set_baudrate(uint8_t baud)
{
    uint8_t cmd[] = JY901S_CMD_SET_BAUD;
    cmd[3] = baud;
    jy901s_unlock();
    jy901s_send_cmd(cmd, sizeof(cmd));
    HAL_Delay(10);
    jy901s_save();
}

/**
 * @brief  设置输出速率
 * @param  rate: 0-0.1Hz, 1-0.5Hz, 2-1Hz, 3-2Hz, 4-5Hz, 5-10Hz, 6-20Hz, 7-50Hz, 8-100Hz, 9-200Hz
 * @retval 无
 */
void jy901s_set_rate(uint8_t rate)
{
    uint8_t cmd[] = JY901S_CMD_SET_RATE;
    cmd[3] = rate;
    jy901s_unlock();
    jy901s_send_cmd(cmd, sizeof(cmd));
    HAL_Delay(10);
    jy901s_save();
}

/**
 * @brief  加速度计校准（需要保持模块静止水平）
 * @retval 无
 */
void jy901s_calib_accel(void)
{
    uint8_t cmd[] = JY901S_CMD_CALIB_ACCEL;
    jy901s_unlock();
    jy901s_send_cmd(cmd, sizeof(cmd));
    HAL_Delay(10);
    jy901s_save();
}

/**
 * @brief  陀螺仪校准（需要保持模块静止）
 * @retval 无
 */
void jy901s_calib_gyro(void)
{
    uint8_t cmd[] = JY901S_CMD_CALIB_GYRO;
    jy901s_unlock();
    jy901s_send_cmd(cmd, sizeof(cmd));
    HAL_Delay(10);
    jy901s_save();
}

/**
 * @brief  归零航向角
 * @retval 无
 */
void jy901s_reset_yaw(void)
{
    uint8_t cmd[] = JY901S_CMD_RESET_YAW;
    jy901s_unlock();
    jy901s_send_cmd(cmd, sizeof(cmd));
    HAL_Delay(10);
    jy901s_save();
}

/**
 * @brief  JY901S串口接收中断处理函数，在HAL_UART_RxCpltCallback中调用
 * @retval 无
 */
void jy901s_rx_handler(void)
{
    uint8_t data = rx_buf[0];
    
    // 接收帧头
    if (frame_index == 0)
    {
        if (data == 0x55)
        {
            frame_buf[frame_index++] = data;
        }
    }
    else
    {
        frame_buf[frame_index++] = data;
        
        // 收满11字节进行校验和解析
        if (frame_index >= 11)
        {
            // 计算校验和：SUMCRC=0x55+TYPE+DATA1L+DATA1H+DATA2L+DATA2H+DATA3L+DATA3H+DATA4L+DATA4H
            uint8_t checksum = 0;
            for (uint8_t i = 0; i < 10; i++)
            {
                checksum += frame_buf[i];
            }
            
            // 校验和验证
            if (checksum == frame_buf[10])
            {
                switch (frame_buf[1])
                {
                    case 0x51: // 加速度帧
                    {
                        // Ax = ((AxH<<8)|AxL)/32768*16g
                        int16_t raw_x = (short)((short)frame_buf[3] << 8 | frame_buf[2]);
                        int16_t raw_y = (short)((short)frame_buf[5] << 8 | frame_buf[4]);
                        int16_t raw_z = (short)((short)frame_buf[7] << 8 | frame_buf[6]);
                        jy901s_data.acc_x = (float)raw_x / 32768.0f * 16.0f;
                        jy901s_data.acc_y = (float)raw_y / 32768.0f * 16.0f;
                        jy901s_data.acc_z = (float)raw_z / 32768.0f * 16.0f;
                        break;
                    }
                    case 0x52: // 角速度帧
                    {
                        // Wx = ((WxH<<8)|WxL)/32768*2000°/s
                        int16_t raw_x = (short)((short)frame_buf[3] << 8 | frame_buf[2]);
                        int16_t raw_y = (short)((short)frame_buf[5] << 8 | frame_buf[4]);
                        int16_t raw_z = (short)((short)frame_buf[7] << 8 | frame_buf[6]);
                        jy901s_data.gyro_x = (float)raw_x / 32768.0f * 2000.0f;
                        jy901s_data.gyro_y = (float)raw_y / 32768.0f * 2000.0f;
                        jy901s_data.gyro_z = (float)raw_z / 32768.0f * 2000.0f;
                        break;
                    }
                    case 0x53: // 角度帧
                    {
                        // Roll = ((RollH<<8)|RollL)/32768*180°
                        int16_t raw_roll = (short)((short)frame_buf[3] << 8 | frame_buf[2]);
                        int16_t raw_pitch = (short)((short)frame_buf[5] << 8 | frame_buf[4]);
                        int16_t raw_yaw = (short)((short)frame_buf[7] << 8 | frame_buf[6]);
                        
                        jy901s_data.roll = (float)raw_roll / 32768.0f * 180.0f;
                        jy901s_data.pitch = (float)raw_pitch / 32768.0f * 180.0f;
                        jy901s_data.yaw = (float)raw_yaw / 32768.0f * 180.0f;
                        break;
                    }
                }
            }
            
            // 重置索引，准备接收下一帧
            frame_index = 0;
        }
    }
    
    // 重新开启接收中断
    HAL_UART_Receive_IT(jy901s_huart, rx_buf, 1);
}

/**
 * @brief  获取航向角（Z轴角度）
 * @retval 航向角，0-360度
 */
float jy901s_get_yaw(void)
{
    return jy901s_data.yaw;
}

/**
 * @brief  获取横滚角（X轴角度）
 * @retval 横滚角，-180-180度
 */
float jy901s_get_roll(void)
{
    return jy901s_data.roll;
}

/**
 * @brief  获取俯仰角（Y轴角度）
 * @retval 俯仰角，-90-90度
 */
float jy901s_get_pitch(void)
{
    return jy901s_data.pitch;
}

