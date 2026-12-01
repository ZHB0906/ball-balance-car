/**
 * @file    empty.c
 * @brief   智能车底盘主程序 —— 状态机多模式控制
 * @note    控制架构：
 *          1. 定时器 ISR：编码器测速 → 按当前模式执行控制 → PWM 输出
 *          2. 主循环：按键扫描 + OLED 分页刷新 + 串口数据发送
 *          3. 模式切换：KEY2 循环切换，KEY3 启停，KEY1 校零，KEY4 调参
 *          4. 所有控制变量集中在全局结构体中，方便 IDE Watch 窗口调试
 */

#include "ti_msp_dl_config.h"
#include "bsp/OLED.h"
#include "bsp/motor.h"
#include "bsp/encoder.h"
#include "bsp/timer.h"
#include "bsp/key.h"
#include "bsp/Gray.h"
#include "bsp/uart.h"

/*===========================================================================
 * 控制模式枚举（状态机）
 *===========================================================================*/
typedef enum {
    MODE_STOP       = 0,    // 停止：电机不转
    MODE_PID_SPEED  = 1,    // 纯速度 PID 闭环
    MODE_GRAY_TRACK = 2,    // 灰度传感器循迹
    MODE_IMU_TURN   = 3,    // IMU 偏航角转向控制
    MODE_COUNT
} Control_Mode_t;

/*===========================================================================
 * 全局控制状态结构体（调试时 Watch 窗口添加 ctrl 即可查看/修改）
 *===========================================================================*/
typedef struct {
    Control_Mode_t  mode;               // 当前控制模式
    volatile uint8_t running;           // 启停标志：0=停止, 1=运行
    volatile int32_t target_distance;   // 目标里程（脉冲数），到位自动停车
    volatile float  target_speed_left;  // 左轮目标速度（脉冲/周期）
    volatile float  target_speed_right; // 右轮目标速度（脉冲/周期）
    volatile float  target_yaw;         // 目标偏航角（°）
} Control_State_t;

Control_State_t ctrl = {
    .mode               = MODE_STOP,
    .running            = 0,
    .target_distance    = 40000,
    .target_speed_left  = 130.0f,
    .target_speed_right = 130.0f,
    .target_yaw         = 0.0f,
};

/*=========================================================================== * PID 降采样系数：编码器低线数时，累积 N 个周期再运行 PID，增大脉冲范围
 * N=10 → PID 周期 = 5ms×10 = 50ms，脉冲范围从 ±5 扩大到 ±50
 *===========================================================================*/
#define PID_DECIMATE  10

/*=========================================================================== * 速度滤波系数（一阶低通 EMA：越小越平滑，范围 0~1，1=无滤波）
 *===========================================================================*/
#define SPEED_FILTER_ALPHA  0.25f

/*===========================================================================
 * 全局计数器（ISR 与主循环共享）
 *===========================================================================*/
static volatile uint16_t g_oled_cnt   = 0;    // OLED 刷新分频计数
static volatile uint16_t g_serial_cnt = 0;    // 串口发送分频计数
static volatile uint8_t  g_serial_flag = 0;   // 串口发送请求标志
static volatile uint8_t  g_oled_flag   = 0;   // OLED 刷新请求标志（ISR 置 1，主循环清 0）
static volatile uint8_t  g_oled_page   = 0;   // OLED 当前刷新页（0~7 轮转）

/*===========================================================================
 * 圈速计时器（ISR 中递增，主循环中读取显示）
 *===========================================================================*/
static volatile uint32_t g_lap_timer_ms = 0;      // 已跑毫秒数
static volatile uint8_t  g_lap_timer_run = 0;     // 计时运行标志

/*===========================================================================
 * 累计里程（只增不减，供停车判断用 — 区别于 motor.total_distance 会每圈归零）
 *===========================================================================*/
static volatile int32_t g_cumul_distance = 0;     // 本次启动后的累计脉冲数

/*===========================================================================
 * 运行模式标签（按键启动时设置，OLED 显示用）
 *===========================================================================*/
static const char *g_mode_label = "FAST";  // 当前运行模式名

/*===========================================================================
 * 辅助函数：毫秒 → MM:SS.s 格式化（OLED 显示用）
 *===========================================================================*/
static void format_timer(uint32_t ms, char *buf)
{
    uint16_t total_sec = ms / 1000;
    uint8_t  minutes   = total_sec / 60;
    uint8_t  seconds   = total_sec % 60;
    uint8_t  tenths    = (ms % 1000) / 100;
    buf[0] = '0' + (minutes / 10);
    buf[1] = '0' + (minutes % 10);
    buf[2] = ':';
    buf[3] = '0' + (seconds / 10);
    buf[4] = '0' + (seconds % 10);
    buf[5] = '.';
    buf[6] = '0' + tenths;
    buf[7] = '\0';
}

/*===========================================================================
 * 辅助函数：OLED 分页刷新（比全屏刷新效率高 8 倍）
 * @note   仅在第 0 页时清屏并重绘全部内容，然后每周期刷一页
 *===========================================================================*/
static void oled_update_page(void)
{
    /* 第 0 页：清屏 + 重绘全部内容 */
    if (g_oled_page == 0) {
        OLED_Clear();

        /* 第 0 行：模式名 */
        OLED_ShowString(0, 0, "M:");
        OLED_ShowString(18, 0, (char *)g_mode_label);

        /* 第 2 行：圈速计时 T:MM:SS.s */
        char tbuf[9];
        format_timer(g_lap_timer_ms, tbuf);
        OLED_ShowString(0, 2, "T:");
        OLED_ShowString(12, 2, tbuf);

        /* 第 4 行：运行状态 */
        OLED_ShowString(0, 4, "STA:");
        OLED_ShowString(24, 4, ctrl.running ? "RUN " : "STOP");
    }

    /* 分页刷新：每次只刷一页，8 个周期完成全屏 */
    OLED_Refresh_Page(g_oled_page);
    g_oled_page++;
    if (g_oled_page >= 8) g_oled_page = 0;
}

/*===========================================================================
 * 辅助函数：按键处理（边沿触发，按住期间不重复执行）
 * @note   keyX_pressed 在按键按住期间保持 1（由 key_scan 释放检测清零）
 *         使用静态 prev 变量实现上升沿检测，避免按住时反复触发
 *===========================================================================*/
static void handle_keys(void)
{
    static uint8_t prev_key1 = 0, prev_key2 = 0, prev_key3 = 0, prev_key4 = 0;

    /* KEY1：长缓档 — 速度91（130-30%），跑一整圈 */
    if (key_state.key1_pressed && !prev_key1) {
        if (ctrl.running) {
            ctrl.running = 0;
            g_lap_timer_run = 0;
            Motor_PWM(0, 0);
            motor.ramp_speed_left  = 0.0f;
            motor.ramp_speed_right = 0.0f;
            pid_clear(&motor.chassis_left_behind.speed_pid);
            pid_clear(&motor.chassis_right_behind.speed_pid);
            pid_clear(&motor.chassis_left_behind.turn_pid);
            pid_clear(&motor.chassis_right_behind.turn_pid);
            pid_clear(&motor.chassis_left_behind.gray_pid);
            pid_clear(&motor.chassis_right_behind.gray_pid);
        } else {
            g_mode_label = "SLOW";
            ctrl.mode = MODE_GRAY_TRACK;
            ctrl.target_speed_left  = 78.0f;
            ctrl.target_speed_right = 78.0f;
            ctrl.target_distance = 40000;
            ctrl.running = 1;
            g_lap_timer_ms = 0;
            g_lap_timer_run = 1;
            g_cumul_distance = 0;
            Reset_Laps();
            motor.ramp_speed_left  = 0.0f;
            motor.ramp_speed_right = 0.0f;
            pid_clear(&motor.chassis_left_behind.speed_pid);
            pid_clear(&motor.chassis_right_behind.speed_pid);
            pid_clear(&motor.chassis_left_behind.turn_pid);
            pid_clear(&motor.chassis_right_behind.turn_pid);
            pid_clear(&motor.chassis_left_behind.gray_pid);
            pid_clear(&motor.chassis_right_behind.gray_pid);
        }
    }
    prev_key1 = key_state.key1_pressed;

    /* KEY2：循环切换控制模式（上升沿触发） */
    if (key_state.key2_pressed && !prev_key2) {
        ctrl.running = 0;                       // 切换模式时先停车
        Motor_PWM(0, 0);
        ctrl.mode = (Control_Mode_t)((ctrl.mode + 1) % MODE_COUNT);
        /* 模式切换后复位所有 PID 积分，防止旧模式积分残留 */
        pid_clear(&motor.chassis_left_behind.speed_pid);
        pid_clear(&motor.chassis_right_behind.speed_pid);
        pid_clear(&motor.chassis_left_behind.turn_pid);
        pid_clear(&motor.chassis_right_behind.turn_pid);
        pid_clear(&motor.chassis_left_behind.gray_pid);
        pid_clear(&motor.chassis_right_behind.gray_pid);
    }
    prev_key2 = key_state.key2_pressed;

    /* KEY3：长速档 — 速度130，跑一整圈（~19s） */
    if (key_state.key3_pressed && !prev_key3) {
        if (ctrl.running) {
            ctrl.running = 0;
            g_lap_timer_run = 0;
            Motor_PWM(0, 0);
            motor.ramp_speed_left  = 0.0f;
            motor.ramp_speed_right = 0.0f;
            pid_clear(&motor.chassis_left_behind.speed_pid);
            pid_clear(&motor.chassis_right_behind.speed_pid);
            pid_clear(&motor.chassis_left_behind.turn_pid);
            pid_clear(&motor.chassis_right_behind.turn_pid);
            pid_clear(&motor.chassis_left_behind.gray_pid);
            pid_clear(&motor.chassis_right_behind.gray_pid);
        } else {
            g_mode_label = "FAST";
            ctrl.mode = MODE_GRAY_TRACK;
            ctrl.target_speed_left  = 130.0f;
            ctrl.target_speed_right = 130.0f;
            ctrl.target_distance = 40000;
            ctrl.running = 1;
            g_lap_timer_ms = 0;
            g_lap_timer_run = 1;
            g_cumul_distance = 0;
            Reset_Laps();
            motor.ramp_speed_left  = 0.0f;
            motor.ramp_speed_right = 0.0f;
            pid_clear(&motor.chassis_left_behind.speed_pid);
            pid_clear(&motor.chassis_right_behind.speed_pid);
            pid_clear(&motor.chassis_left_behind.turn_pid);
            pid_clear(&motor.chassis_right_behind.turn_pid);
            pid_clear(&motor.chassis_left_behind.gray_pid);
            pid_clear(&motor.chassis_right_behind.gray_pid);
        }
    }
    prev_key3 = key_state.key3_pressed;

    /* KEY4：短缓档 — 速度104（130×0.8），跑25%里程（~6.5s） */
    if (key_state.key4_pressed && !prev_key4) {
        if (ctrl.running) {
            ctrl.running = 0;
            g_lap_timer_run = 0;
            Motor_PWM(0, 0);
            motor.ramp_speed_left  = 0.0f;
            motor.ramp_speed_right = 0.0f;
            pid_clear(&motor.chassis_left_behind.speed_pid);
            pid_clear(&motor.chassis_right_behind.speed_pid);
            pid_clear(&motor.chassis_left_behind.turn_pid);
            pid_clear(&motor.chassis_right_behind.turn_pid);
            pid_clear(&motor.chassis_left_behind.gray_pid);
            pid_clear(&motor.chassis_right_behind.gray_pid);
        } else {
            g_mode_label = "SHRT";
            ctrl.mode = MODE_GRAY_TRACK;
            ctrl.target_speed_left  = 96.0f;
            ctrl.target_speed_right = 96.0f;
            ctrl.target_distance = 9000;
            ctrl.running = 1;
            g_lap_timer_ms = 0;
            g_lap_timer_run = 1;
            g_cumul_distance = 0;
            Reset_Laps();
            motor.ramp_speed_left  = 0.0f;
            motor.ramp_speed_right = 0.0f;
            pid_clear(&motor.chassis_left_behind.speed_pid);
            pid_clear(&motor.chassis_right_behind.speed_pid);
            pid_clear(&motor.chassis_left_behind.turn_pid);
            pid_clear(&motor.chassis_right_behind.turn_pid);
            pid_clear(&motor.chassis_left_behind.gray_pid);
            pid_clear(&motor.chassis_right_behind.gray_pid);
        }
    }
    prev_key4 = key_state.key4_pressed;
}

/*===========================================================================
 * 辅助函数：视觉串口指令处理（上位机远程控制）
 * @note   从环形缓冲区提取并解析视觉帧，更新 ctrl 控制状态
 *         指令协议（13 字节）：0x55 | len | sign(2B) | angle(2B)
 *         | pos_x(2B) | pos_y(2B) | CRC16(2B) | 0xAA
 *         sign = 模式×100 + 命令×10 + 动作
 *===========================================================================*/
static void handle_vision_command(void)
{
    Vision_UpdateFromUart();  // 一次性消费缓冲区中所有帧

    VisionPacket_t pkt;
    if (!Vision_GetLatestPacket(&pkt) || !pkt.is_valid)
        return;

    uint8_t new_mode = pkt.vision_mode;

    /* 模式变化或从停止 → 启动时，复位所有 PID 积分 */
    if (new_mode != (uint8_t)ctrl.mode || (new_mode != MODE_STOP && !ctrl.running)) {
        pid_clear(&motor.chassis_left_behind.speed_pid);
        pid_clear(&motor.chassis_right_behind.speed_pid);
        pid_clear(&motor.chassis_left_behind.turn_pid);
        pid_clear(&motor.chassis_right_behind.turn_pid);
        pid_clear(&motor.chassis_left_behind.gray_pid);
        pid_clear(&motor.chassis_right_behind.gray_pid);
    }

    /* 根据 vision_mode 设置控制模式 */
    if (new_mode <= MODE_IMU_TURN) {
        ctrl.mode = (Control_Mode_t)new_mode;
    }

    /* angle 字段作为目标偏航角 × 10 */
    ctrl.target_yaw = (float)((int16_t)pkt.angle) / 10.0f;

    /* pos_x / pos_y 作为左右轮目标速度 */
    ctrl.target_speed_left  = (float)pkt.pos_x;
    ctrl.target_speed_right = (float)pkt.pos_y;

    /* 根据模式决定启停 */
    if (new_mode == MODE_STOP) {
        ctrl.running = 0;
        Motor_PWM(0, 0);
        motor.ramp_speed_left  = 0.0f;
        motor.ramp_speed_right = 0.0f;
    } else {
        ctrl.running = 1;
        Reset_Laps();
        motor.ramp_speed_left  = 0.0f;
        motor.ramp_speed_right = 0.0f;
    }
}

/*===========================================================================
 * 主函数
 *===========================================================================*/
int main(void)
{
    /*---- 硬件初始化 ----*/
    SYSCFG_DL_init();       // SysConfig 生成的时钟/GPIO/外设初始化
    OLED_Init();            // OLED 初始化（I2C 软件模拟）
    Encoder_Init();         // 编码器 + 按键 GPIO 中断使能
    pid_motor_init();       // PID 参数 + motor 全局结构体初始化
    Timer_Init();           // 启动 TIMG0 控制定时器 + 电机 PWM
    uart_tx_init();         // UART1 发送中断使能（上位机通信）

    /*---- 上电显示初始画面 ----*/
    OLED_Clear();
    OLED_ShowString(0, 0, "MSPM0 Chassis");
    OLED_ShowString(0, 2, "1:SLOW 3:FAST");
    OLED_ShowString(0, 4, "4:SHRT 2:Mode");
    OLED_ShowString(0, 6, "Press to Start");
    OLED_Refresh();

    /*---- 主循环：按键 + OLED + 串口（非实时任务）----*/
    while (1) {

        /* 按键消抖计数递减 */
        key_scan();

        /* 按键事件处理 */
        handle_keys();

        /* 视觉串口指令处理（上位机远程控制） */
        handle_vision_command();

        /* 停车时强制关闭电机 + 复位软启动斜坡 */
        if (!ctrl.running) {
            Motor_PWM(0, 0);
            motor.ramp_speed_left  = 0.0f;
            motor.ramp_speed_right = 0.0f;
        }

        /* 串口数据发送（上位机通信：计时+圈数+里程） */
        if (g_serial_flag) {
            g_serial_flag = 0;
            uart_send_yaw_data(g_lap_timer_ms, motor.current_laps, motor.total_distance);
        }

        /* OLED 分页刷新（flag 由 ISR 置位，主循环消费后清零，无竞争） */
        if (g_oled_flag) {
            g_oled_flag = 0;
            oled_update_page();
        }
    }
}

/*===========================================================================
 * 定时器中断：主控制周期（TIMG0）
 * @note  每周期执行：编码器测速 → 按模式控制 → PWM 输出
 *===========================================================================*/
void TIMG0_IRQHandler(void)
{
    /* 仅处理定时器零事件（匹配参考代码的 IIDX_ZERO 检查） */
    if (DL_TimerG_getPendingInterrupt(TIMER_0_INST) != DL_TIMER_IIDX_ZERO)
        return;

    /*---- 1. 累积编码器脉冲（每 5ms 累加，每 50ms 消费一次） ----*/
    static int32_t  acc_left  = 0, acc_right = 0;
    static uint8_t  pid_div   = 0;

    /* 圈速计时：每 5ms 递增 */
    if (g_lap_timer_run) {
        g_lap_timer_ms += 5;
    }

    /* 编码器累加：两个轮子机械安装方向相反，左轮正向=编码器正数，右轮需取反 */
    acc_right  += +Encoder1_Get();
    acc_left += -Encoder2_Get();

    if (++pid_div >= PID_DECIMATE) {
        pid_div = 0;

        /* 低通滤波后赋值 ref_speed（单位：脉冲/50ms） */
        {
            static float filt_left = 0.0f, filt_right = 0.0f;
            float raw_left  = (float)acc_left;
            float raw_right = (float)acc_right;
            acc_left  = 0;
            acc_right = 0;

            if (!ctrl.running) {
                filt_left  = raw_left;
                filt_right = raw_right;
            } else {
                filt_left  += SPEED_FILTER_ALPHA * (raw_left  - filt_left);
                filt_right += SPEED_FILTER_ALPHA * (raw_right - filt_right);
            }
            motor.chassis_left_behind.ref_speed  = (int)filt_left;
            motor.chassis_right_behind.ref_speed = (int)filt_right;
        }

    /*---- 2. 按当前模式执行控制（每 50ms 一次） ----*/
    if (ctrl.running) {
        /* 累计里程：只增不减（total_distance 会被 Update_Laps 每圈归零） */
        {
            int32_t left  = motor.chassis_left_behind.ref_speed;
            int32_t right = motor.chassis_right_behind.ref_speed;
            if (left > 0 && right > 0) {
                g_cumul_distance += (left + right) / 2;
            }
        }
        Update_Laps();

        /* 到达目标里程自动停车 + 停表 + 复位斜坡 */
        if (g_cumul_distance >= ctrl.target_distance) {
            ctrl.running = 0;
            g_lap_timer_run = 0;
            Motor_PWM(0, 0);
            motor.ramp_speed_left  = 0.0f;
            motor.ramp_speed_right = 0.0f;
        } else {
            switch (ctrl.mode) {
            case MODE_PID_SPEED:
                /* 纯速度 PID 闭环 */
                Motor_control_Singular(ctrl.target_speed_left,
                                       ctrl.target_speed_right);
                break;

            case MODE_GRAY_TRACK:
                Gray_control_Double(ctrl.target_speed_left,
                                    ctrl.target_speed_right, 1);
                break;
            case MODE_IMU_TURN:
                IMU_control_Double(ctrl.target_speed_left,
                                   ctrl.target_speed_right,
                                   ctrl.target_yaw);
                break;
            default:
                Motor_PWM(0, 0);
                break;
            }
        }
    }
    } /* pid_div >= PID_DECIMATE */

    /*---- 4. 串口发送分频计数 ----*/
    g_serial_cnt++;
    if (g_serial_cnt >= 100) {
        g_serial_cnt = 0;
        g_serial_flag = 1;
    }

    /*---- 5. OLED 刷新分频计数 ----*/
    if (++g_oled_cnt >= 50) {
        g_oled_cnt = 0;
        g_oled_flag = 1;    // 通知主循环刷新一页
    }

    /*---- 6. 系统时钟递增（供视觉超时检测） ----*/
    g_sys_tick++;

    /*---- 7. 清除定时器中断标志 ----*/
    DL_TimerG_clearInterruptStatus(TIMER_0_INST, DL_TIMER_IIDX_ZERO);
}
