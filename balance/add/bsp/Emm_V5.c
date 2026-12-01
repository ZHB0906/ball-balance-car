#include "Emm_V5.h"
//#include "user_lib.h"   // DWT_Delay_us 等工具函数


 /* ===================== DWT 微秒级延时 ===================== */

 /**
  * @brief  初始化 DWT 周期计数器
  * @note   使能 DWT->CYCCNT，用于微秒级精确延时
  *         需在 SystemClock_Config() 之后调用一次
  */
 void DWT_Init(void)
 {
     CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  // 使能 DWT 跟踪
     DWT->CYCCNT = 0;                                   // 清零计数器
     DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;              // 使能 CYCCNT
 }

 /**
  * @brief  微秒级阻塞延时
  * @param  us : 延时微秒数
  * @note   基于 DWT->CYCCNT 实现，精度取决于 SystemCoreClock
  *         STM32F407 @168MHz: 1us = 168 个周期
  */
 void DWT_Delay_us(uint32_t us)
 {
     uint32_t start = DWT->CYCCNT;
     uint32_t ticks = us * (SystemCoreClock / 1000000U);
     while ((DWT->CYCCNT - start) < ticks) { }
 }
/**
 * @brief  串口发送命令帧（私有函数）
 * @param  cmd : 命令字节数组
 * @param  len : 命令字节长度
 * @note   每条命令帧末尾固定校验字节 0x6B
 *         帧间 DWT 延时 5ms 防止粘连（驱动器要求帧间空闲 ≥ 5ms）
 */
void usart_SendCmd(uint8_t *cmd, uint8_t len)
{
    HAL_UART_Transmit(&stepping_uart, cmd, len, 100);
    DWT_Delay_us(5000);   // 5ms 帧间间隔，DWT 微秒级精度
}

/**
 * @brief  清除步进电机串口中尚未读取的旧应答
 * @note   控制命令默认会返回4字节确认帧，而旧版驱动函数只发送不接收。
 *         查询前必须清掉这些旧字节，否则会把旧应答误当成查询结果。
 */
static void Emm_V5_Clear_Rx_Data(void)
{
    volatile uint32_t discarded_data = 0U;

    if (__HAL_UART_GET_FLAG(&stepping_uart, UART_FLAG_ORE) != RESET)
    {
        __HAL_UART_CLEAR_OREFLAG(&stepping_uart);
    }

    while (__HAL_UART_GET_FLAG(&stepping_uart, UART_FLAG_RXNE) != RESET)
    {
        discarded_data = stepping_uart.Instance->DR;
    }

    (void)discarded_data;
}

/**
 * @brief  发送一个参数查询命令并立即接收固定长度返回帧
 * @note   这里不能调用usart_SendCmd()。该函数发送后会阻塞5ms，查询返回帧
 *         可能在阻塞期间填满UART接收寄存器并产生ORE。
 */
static bool Emm_V5_Query_Param(uint8_t addr,
                               uint8_t command_code,
                               uint8_t *response,
                               uint16_t response_length)
{
    uint8_t command[3];
    HAL_StatusTypeDef status;

    if ((response == NULL) || (response_length == 0U))
    {
        return false;
    }

    command[0] = addr;
    command[1] = command_code;
    command[2] = 0x6B;

    Emm_V5_Clear_Rx_Data();

    status = HAL_UART_Transmit(&stepping_uart,
                               command,
                               (uint16_t)sizeof(command),
                               20U);
    if (status == HAL_OK)
    {
        status = HAL_UART_Receive(&stepping_uart,
                                  response,
                                  response_length,
                                  20U);
    }

    /* 查询结束后也保持协议要求的帧间空闲时间。 */
    DWT_Delay_us(5000U);
    return (status == HAL_OK);
}

/**
 * @brief  读取线性化后的单圈编码器值
 * @note   协议0x31，返回0~65535；转过一整圈后该值会回绕，不能单独用来
 *         表示丝杆机构的多圈绝对位置。
 */
bool Emm_V5_Read_Encoder_Value(uint8_t addr, uint16_t *encoder_value)
{
    uint8_t response[5];

    if (encoder_value == NULL)
    {
        return false;
    }

    if (!Emm_V5_Query_Param(addr,
                            0x31U,
                            response,
                            (uint16_t)sizeof(response)))
    {
        return false;
    }

    if ((response[0] != addr) ||
        (response[1] != 0x31U) ||
        (response[4] != 0x6BU))
    {
        return false;
    }

    *encoder_value =
        (uint16_t)(((uint16_t)response[2] << 8) |
                   (uint16_t)response[3]);
    return true;
}

/**
 * @brief  读取电机带符号的多圈实时位置
 * @note   协议0x36；response[2]为符号(0=正，1=负)，后4字节为绝对值，
 *         位置单位为65536/电机一圈。int64_t可容纳完整协议范围。
 */
bool Emm_V5_Read_Current_Position(uint8_t addr, int64_t *position_value)
{
    uint8_t response[8];
    uint32_t magnitude;
    int64_t signed_position;

    if (position_value == NULL)
    {
        return false;
    }

    if (!Emm_V5_Query_Param(addr,
                            0x36U,
                            response,
                            (uint16_t)sizeof(response)))
    {
        return false;
    }

    if ((response[0] != addr) ||
        (response[1] != 0x36U) ||
        (response[2] > 1U) ||
        (response[7] != 0x6BU))
    {
        return false;
    }

    magnitude =
        ((uint32_t)response[3] << 24) |
        ((uint32_t)response[4] << 16) |
        ((uint32_t)response[5] << 8) |
        (uint32_t)response[6];

    signed_position = (int64_t)magnitude;
    if (response[2] != 0U)
    {
        signed_position = -signed_position;
    }

    *position_value = signed_position;
    return true;
}

/**
 * @brief  将当前位置角度、位置误差、脉冲数等全部清零
 * @note   协议命令: 地址 + 0x0A + 0x6D + 0x6B
 * @param  addr : 电机地址 (1~255)
 */
void Emm_V5_Reset_CurPos_To_Zero(uint8_t addr)
{
    uint8_t cmd[4];
    cmd[0] = addr;
    cmd[1] = 0x0A;
    cmd[2] = 0x6D;
    cmd[3] = 0x6B;
    usart_SendCmd(cmd, 4);
}

/**
 * @brief  解除堵转保护
 * @note   协议命令: 地址 + 0x0E + 0x52 + 0x6B
 *         条件不满足: 当前未触发堵转保护时返回 E2
 * @param  addr : 电机地址
 */
void Emm_V5_Reset_Clog_Pro(uint8_t addr)
{
    uint8_t cmd[4];
    cmd[0] = addr;
    cmd[1] = 0x0E;
    cmd[2] = 0x52;
    cmd[3] = 0x6B;
    usart_SendCmd(cmd, 4);
}

/**
 * @brief  读取系统参数（版本/电压/电流/编码器/位置/转速/状态等）
 * @note   协议命令格式: 地址 + 命令码 + [子命令] + 0x6B
 *         各参数对应的命令码参见 SysParams_t 枚举注释
 * @param  addr : 电机地址
 * @param  s    : 要读取的参数类型，见 SysParams_t 枚举
 */
void Emm_V5_Read_Sys_Params(uint8_t addr, SysParams_t s)
{
    uint8_t cmd[4] = {0}; 
    uint8_t i = 0;
    cmd[i] = addr; ++i;

    switch(s)
    {
        case S_VER  : cmd[i] = 0x1F; ++i; break;
        case S_RL   : cmd[i] = 0x20; ++i; break;
        case S_PID  : cmd[i] = 0x21; ++i; break;
        case S_VBUS : cmd[i] = 0x24; ++i; break;
        case S_CPHA : cmd[i] = 0x27; ++i; break;
        case S_ENCL : cmd[i] = 0x31; ++i; break;
        case S_TPOS : cmd[i] = 0x33; ++i; break;
        case S_VEL  : cmd[i] = 0x35; ++i; break;
        case S_CPOS : cmd[i] = 0x36; ++i; break;
        case S_PERR : cmd[i] = 0x37; ++i; break;
        case S_FLAG : cmd[i] = 0x3A; ++i; break;
        case S_ORG  : cmd[i] = 0x3B; ++i; break;
        case S_Conf : cmd[i] = 0x42; ++i; cmd[i] = 0x6C; ++i; break;
        case S_State: cmd[i] = 0x43; ++i; cmd[i] = 0x7A; ++i; break;
        default: break;
    }
    cmd[i] = 0x6B; ++i;
    usart_SendCmd(cmd, i);
}

/**
 * @brief  切换开环/闭环控制模式（对应屏幕 P_Pul 菜单）
 * @note   协议命令: 地址 + 0x46 + 0x69 + 存储标志 + 模式 + 0x6B
 * @param  addr      : 电机地址
 * @param  svF       : 是否存储到芯片 (true=保存, false=掉电丢失)
 * @param  ctrl_mode : 控制模式 (1=开环CR_OPEN, 2=闭环FOC矢量CR_CLOSE)
 */
void Emm_V5_Modify_Ctrl_Mode(uint8_t addr, bool svF, uint8_t ctrl_mode)
{
    uint8_t cmd[6];
    cmd[0] = addr;
    cmd[1] = 0x46;
    cmd[2] = 0x69;
    cmd[3] = svF;
    cmd[4] = ctrl_mode;
    cmd[5] = 0x6B;
    usart_SendCmd(cmd, 6);
}

/**
 * @brief  电机使能/失能控制
 * @note   协议命令: 地址 + 0xF3 + 0xAB + 使能状态 + 多机同步标志 + 0x6B
 *         正确返回: 地址 0xF3 0x02 0x6B
 * @param  addr  : 电机地址
 * @param  state : 使能状态 (true=使能, false=失能)
 * @param  snF   : 多机同步标志 (true=启用多机同步, false=不启用)
 */
void Emm_V5_En_Control(uint8_t addr, bool state, bool snF)
{
    uint8_t cmd[6];
    cmd[0] = addr;
    cmd[1] = 0xF3;
    cmd[2] = 0xAB;
    cmd[3] = (uint8_t)state;
    cmd[4] = snF;
    cmd[5] = 0x6B;
    usart_SendCmd(cmd, 6);
}

/**
 * @brief  速度模式控制 — 电机以设定速度连续旋转
 * @note   协议命令: 地址 + 0xF6 + 方向 + 速度(H) + 速度(L) + 加速度 + 同步标志 + 0x6B
 *         加速度档位 0 表示不使用曲线加减速，直接按设定速度运行
 *         曲线加减速: t2-t1 = (256-acc)*50us, Vt2 = Vt1+1RPM
 * @param  addr : 电机地址
 * @param  dir  : 旋转方向 (DIR_CCW=1=逆时针, DIR_CW=0=顺时针)
 * @param  vel  : 目标速度 (RPM)
 * @param  acc  : 加速度档位 (0=直接到位, 1~255 数值越小加速越快)
 * @param  snF  : 多机同步标志 (true=启用, false=不启用)
 */
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF)
{
    uint8_t cmd[8];
    cmd[0] = addr;
    cmd[1] = 0xF6;
    cmd[2] = dir;
    cmd[3] = (uint8_t)(vel >> 8);
    cmd[4] = (uint8_t)(vel >> 0);
    cmd[5] = acc;
    cmd[6] = snF;
    cmd[7] = 0x6B;
    usart_SendCmd(cmd, 8);
}

/**
 * @brief  位置模式控制 — 电机转动指定脉冲数后停止
 * @note   协议命令: 地址 + 0xFD + 方向 + 速度(H/L) + 加速度 + 脉冲数(4B) + 相对/绝对标志 + 同步标志 + 0x6B
 *         16细分下 3200 个脉冲 = 1 圈
 * @param  addr : 电机地址
 * @param  dir  : 旋转方向 (DIR_CCW=1, DIR_CW=0)
 * @param  vel  : 目标速度 (RPM)
 * @param  acc  : 加速度档位 (0=直接到位)
 * @param  clk  : 脉冲数 (16细分下 3200/圈)
 * @param  raF  : 相对/绝对模式 (false=相对位置, true=绝对位置)
 * @param  snF  : 多机同步标志
 */
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool raF, bool snF)
{
    uint8_t cmd[13];
    cmd[0]  = addr;
    cmd[1]  = 0xFD;
    cmd[2]  = dir;
    cmd[3]  = (uint8_t)(vel >> 8);
    cmd[4]  = (uint8_t)(vel >> 0);
    cmd[5]  = acc;
    cmd[6]  = (uint8_t)(clk >> 24);
    cmd[7]  = (uint8_t)(clk >> 16);
    cmd[8]  = (uint8_t)(clk >> 8);
    cmd[9]  = (uint8_t)(clk >> 0);
    cmd[10] = raF;
    cmd[11] = snF;
    cmd[12] = 0x6B;
    usart_SendCmd(cmd, 13);
}

/**
 * @brief  立即停止（紧急刹车），速度模式和位置模式均可用
 * @note   协议命令: 地址 + 0xFE + 0x98 + 多机同步标志 + 0x6B
 * @param  addr : 电机地址
 * @param  snF  : 多机同步标志
 */
void Emm_V5_Stop_Now(uint8_t addr, bool snF)
{
    uint8_t cmd[5];
    cmd[0] = addr;
    cmd[1] = 0xFE;
    cmd[2] = 0x98;
    cmd[3] = snF;
    cmd[4] = 0x6B;
    usart_SendCmd(cmd, 5);
}

/**
 * @brief  触发多机同步开始运动
 * @note   协议命令: 地址 + 0xFF + 0x66 + 0x6B
 *         配合速度/位置模式中的多机同步标志使用,
 *         先将各电机命令发出(snF=1), 再发此命令统一启动
 * @param  addr : 电机地址（支持广播地址 0x00）
 */
void Emm_V5_Synchronous_motion(uint8_t addr)
{
    uint8_t cmd[4];
    cmd[0] = addr;
    cmd[1] = 0xFF;
    cmd[2] = 0x66;
    cmd[3] = 0x6B;
    usart_SendCmd(cmd, 4);
}

/**
 * @brief  设置单圈回零的零点位置
 * @note   协议命令: 地址 + 0x93 + 0x88 + 是否存储标志 + 0x6B
 *         先将电机转到期望零点位置，再发送此命令
 * @param  addr : 电机地址
 * @param  svF  : 是否存储到芯片 (true=保存, false=掉电丢失)
 */
void Emm_V5_Origin_Set_O(uint8_t addr, bool svF)
{
    uint8_t cmd[5];
    cmd[0] = addr;
    cmd[1] = 0x93;
    cmd[2] = 0x88;
    cmd[3] = svF;
    cmd[4] = 0x6B;
    usart_SendCmd(cmd, 5);
}

/**
 * @brief  修改原点回零参数
 * @note   协议命令: 地址 + 0x4C + 0xAE + 存储标志 + 回零参数(13B) + 0x6B
 *         参数排列: o_mode(1B) o_dir(1B) o_vel(2B) o_tm(4B) sl_vel(2B) sl_ma(2B) sl_ms(2B) potF(1B)
 * @param  addr   : 电机地址
 * @param  svF    : 是否存储到芯片
 * @param  o_mode : 回零模式 (0=单圈就近, 1=单圈方向, 2=多圈无限位碰撞, 3=多圈有限位开关)
 * @param  o_dir  : 回零方向 (DIR_CW=0, DIR_CCW=1)
 * @param  o_vel  : 回零转速 (RPM)
 * @param  o_tm   : 回零超时时间 (ms)
 * @param  sl_vel : 无限位碰撞回零检测转速 (RPM), 判定: 实际转速 < sl_vel
 * @param  sl_ma  : 无限位碰撞回零检测电流 (mA), 判定: 相电流 > sl_ma
 * @param  sl_ms  : 无限位碰撞回零检测时间 (ms), 判定: 持续时间 > sl_ms
 * @param  potF   : 是否使能上电自动触发回零
 */
void Emm_V5_Origin_Modify_Params(uint8_t addr, bool svF, uint8_t o_mode, uint8_t o_dir, uint16_t o_vel, uint32_t o_tm, uint16_t sl_vel, uint16_t sl_ma, uint16_t sl_ms, bool potF)
{
    uint8_t cmd[20];
    cmd[0] = addr;
    cmd[1] = 0x4C;
    cmd[2] = 0xAE;
    cmd[3] = svF;
    cmd[4] = o_mode;
    cmd[5] = o_dir;
    cmd[6] = (uint8_t)(o_vel >> 8);
    cmd[7] = (uint8_t)(o_vel >> 0);
    cmd[8] = (uint8_t)(o_tm >> 24);
    cmd[9] = (uint8_t)(o_tm >> 16);
    cmd[10] = (uint8_t)(o_tm >> 8);
    cmd[11] = (uint8_t)(o_tm >> 0);
    cmd[12] = (uint8_t)(sl_vel >> 8);
    cmd[13] = (uint8_t)(sl_vel >> 0);
    cmd[14] = (uint8_t)(sl_ma >> 8);
    cmd[15] = (uint8_t)(sl_ma >> 0);
    cmd[16] = (uint8_t)(sl_ms >> 8);
    cmd[17] = (uint8_t)(sl_ms >> 0);
    cmd[18] = potF;
    cmd[19] = 0x6B;
    usart_SendCmd(cmd, 20);
}

/**
 * @brief  触发原点回零功能
 * @note   协议命令: 地址 + 0x9A + 回零模式 + 多机同步标志 + 0x6B
 *         条件不满足: 堵转保护触发 / 电机未使能 / 单圈回零零点无效
 * @param  addr   : 电机地址
 * @param  o_mode : 回零模式 (0=单圈就近, 1=单圈方向, 2=多圈无限位碰撞, 3=多圈有限位开关)
 * @param  snF    : 多机同步标志
 */
void Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF)
{
    uint8_t cmd[5];
    cmd[0] = addr;
    cmd[1] = 0x9A;
    cmd[2] = o_mode;
    cmd[3] = snF;
    cmd[4] = 0x6B;
    usart_SendCmd(cmd, 5);
}

/**
 * @brief  强制中断并退出回零操作
 * @note   协议命令: 地址 + 0x9C + 0x48 + 0x6B
 *         条件不满足: 当前没有触发回零操作时返回 E2
 * @param  addr : 电机地址
 */
void Emm_V5_Origin_Interrupt(uint8_t addr)
{
    uint8_t cmd[4];
    cmd[0] = addr;
    cmd[1] = 0x9C;
    cmd[2] = 0x48;
    cmd[3] = 0x6B;
    usart_SendCmd(cmd, 4);
}
