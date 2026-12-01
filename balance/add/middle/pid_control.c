#include "pid_control.h"
#include "Emm_V5.h"
#include "vision.h"
#include "oled.h"
#include "cmsis_os.h"
#include <limits.h>
#include <math.h>
#include <stdio.h>

/*
 * 模块总体工作流程
 * ================
 *
 * 一、上电
 *   Balance_Init()
 *     -> 初始化钢球PD、视觉滤波、电机和倾角标定表；
 *     -> 水平位置在控制坐标中固定为motor_zero_pulse=0；
 *     -> 倾角查表默认关闭，等待现场完成全部标定点。
 *
 *   Balance_MotorStartupAndHome()
 *     -> 停止电机；
 *     -> 设置闭环FOC模式；
 *     -> 使能电机；
 *     -> 触发驱动器单圈就近回零（当前BALANCE_MOTOR_HOME_MODE=0）；
 *     -> 固定等待3秒后停止回零；
 *     -> 将motor_ready置1并命令绝对位置0。
 *
 * 二、正常控制
 *   每收到一个新的视觉帧：
 *     1. 对钢球X像素坐标进行一阶低通滤波；
 *     2. 按视觉帧时间差计算钢球速度（px/s）；
 *     3. 计算位置误差 target_pos-current_pos；
 *     4. 使用 theta=Kp*误差-Kd*速度+近目标慢积分 计算目标倾角；
 *     5. 对倾角执行限幅和小角度死区；
 *     6. 在实测倾角-电机位置表中分段线性插值；
 *     7. 向闭环步进驱动器发送绝对位置命令。
 *
 * 三、停止和失联
 *   上层将状态设为BALANCE_STOP，Balance_Run()命令摆杆回水平0度。
 *
 * 四、Watch调试
 *   - g_debug_mode：唯一调试模式（自动/释放/主动脉冲/手动角度）；
 *   - g_debug_zero_command：保存零点或不保存退出释放模式；
 *   - g_debug_angle_map：在线填写实测倾角-电机位置表；
 *   - g_debug_manual_delta_pulse：主动脉冲模式的目标位置；
 *   - g_debug_manual_angle_deg：手动角度模式的查表目标。
 *   - g_debug_angle_trim_*：调节/观察近目标慢积分补偿。
 *   - g_debug_ball_stable：位置和速度持续达标后的稳定到达标志。
 */

BalanceCtrl_t g_balance_ctrl;

/*
 * 参数标记说明
 * ============
 * 【现场标定】：必须根据实际机构/视觉测量后写回，不能直接使用占位值。
 * 【现场必调】：初值仅用于安全上板，必须结合小球响应逐项整定。
 * 【安全参数】：先按最保守值设置，确认不会撞机械限位后才能逐步放宽。
 * 【一般不调】：协议、硬件固定量或只读观测量，现场不要随意修改。
 *
 * 推荐顺序：确认电机方向和行程 -> 完成倾角表 -> 调Kp/Kd和滤波
 * -> 最后开启/调节慢积分 -> 最后确定“稳定到达”判据。
 */

volatile int32_t g_debug_zero_pulse = 0;
volatile uint8_t g_debug_zero_command = BALANCE_DEBUG_ZERO_CMD_NONE;
volatile uint8_t g_debug_zero_result = BALANCE_DEBUG_ZERO_IDLE;
volatile BalanceDebugMode_e g_debug_mode = BALANCE_DEBUG_MODE_AUTO;
volatile uint8_t g_debug_mode_valid = 1U;

/*
 * 手动释放状态下的电机反馈，均可直接加入Keil Watch。
 * 0x31仅表示单圈编码器；0x36表示带符号多圈位置。
 * g_debug_hand_position_delta_pulse把0x36换算成位置命令使用的脉冲单位，
 * 用于填写倾角查表，默认按驱动器16细分的3200脉冲/圈换算。
 */
volatile uint32_t g_debug_feedback_poll_period_ms = 100U; /* 【一般不调】反馈轮询周期 */
volatile uint32_t g_debug_motor_command_pulses_per_rev = 3200U; /* 【现场标定】必须与驱动器细分一致 */
volatile uint8_t g_debug_encoder_valid = 0U;
volatile uint8_t g_debug_position_valid = 0U;
volatile uint8_t g_debug_position_scale_valid = 0U;
volatile uint16_t g_debug_encoder_single_turn = 0U;

volatile float g_debug_encoder_single_turn_deg = 0.0f;
volatile int64_t g_debug_motor_position_raw = 0;
volatile float g_debug_motor_position_deg = 0.0f;
volatile int32_t g_debug_hand_position_delta_pulse = 0;
volatile uint32_t g_debug_feedback_update_count = 0U;
volatile uint32_t g_debug_feedback_error_count = 0U;

/*
 * 【现场标定】倾角-电机位置查表。
 * 默认关闭且所有非零角度点均未标定，防止占位数据引发误动作。
 * g_debug_motor_min/max_delta_pulse是最终机械行程保护，必须先保守设置。
 * g_debug_manual_delta_pulse和g_debug_manual_angle_deg只是标定操作量，
 * 不属于自动控制增益。
 */
volatile uint8_t g_debug_angle_map_enable = 1U; /* 【现场标定】全表完成后才置1 */
volatile uint8_t g_debug_angle_map_valid = 0U;  /* 【只读观察】1表示整表检查通过 */
volatile int32_t g_debug_motor_min_delta_pulse = -500; /* 【安全参数】负向行程 */
volatile int32_t g_debug_motor_max_delta_pulse = 500;   /* 【安全参数】正向行程 */
volatile float g_debug_max_position_error_px = 40.0f;   /* 【安全参数】PD位置误差限幅，防超调 */
volatile int32_t g_debug_manual_delta_pulse = 0; /* 【标定操作】主动到位脉冲 */
volatile float g_debug_manual_angle_deg = 0.0f;  /* 【标定操作】查表验证角度 */

/*
 * 表项在水平附近加密，因为稳定控制主要工作在±1度以内。
 * 本表根据2026-08现场脉冲-roll数据，在每个目标角度两侧选取最接近的
 * 实测点线性插值。roll=0度对应约20.51脉冲，以该点为水平基准重新归零；
 * 写入值均为相对水平零点的整数脉冲。按当前机构的物理方向定义，
 * 负倾角对应负相对脉冲，正倾角对应正相对脉冲，因此表值严格单调增加。
 * 当前查表对称覆盖-6度至+6度，并增加可形成严格单调整数脉冲的中间点；
 * 自动控制最大倾角仍限制为3.5度，防止仅因扩展查表而扩大正常动作范围。
 */
volatile BalanceAngleMapPoint_t
    g_debug_angle_map[BALANCE_ANGLE_MAP_SIZE] =
{
    {-6.0f, -113, 1U},
    {-5.0f,  -94, 1U},
    {-4.0f,  -75, 1U},
    {-3.5f,  -65, 1U},
    {-3.0f,  -56, 1U},
    {-2.5f,  -46, 1U},
    {-2.0f,  -38, 1U},
    {-1.5f,  -28, 1U},
    {-1.0f,  -16, 1U},
    {-0.75f, -12, 1U},
    {-0.5f,   -9, 1U},
    {-0.25f,  -3, 1U},
    {-0.15f,  -2, 1U},
    {-0.10f,  -1, 1U},
    { 0.0f,    0, 1U},
    { 0.10f,    3, 1U},
    { 0.15f,    6, 1U},
    { 0.25f,    7, 1U},
    { 0.5f,    10, 1U},
    { 0.75f,   17, 1U},
    { 1.0f,    23, 1U},
    { 1.5f,    27, 1U},
    { 2.0f,    42, 1U},
    { 2.5f,    51, 1U},
    { 3.0f,    61, 1U},
    { 3.5f,    72, 1U},
    { 4.0f,    82, 1U},
    { 5.0f,   105, 1U},
    { 6.0f,   126, 1U}
};

/*
 * 【现场必调】近目标慢积分的安全上板初值。
 * 它不是全程位置积分：只有球已接近目标且速度较低时才缓慢学习平衡倾角，
 * 以避免远距离运动时积分饱和。实际参数仍需现场逐步整定。
 *
 * 调参顺序：
 * 1. 先置g_debug_angle_trim_enable=0，只调好Kp/Kd；
 * 2. 再置1，从小到大增加position_ki，直到静差能缓慢消除；
 * 3. 若远离目标时也在积分，缩小position/velocity窗口；
 * 4. 若长期顶在限幅，先检查水平零点和查表，不要直接增大limit。
 */
volatile uint8_t g_debug_angle_trim_enable = 1U;
volatile uint8_t g_debug_angle_trim_reset_command = 0U;
volatile float g_debug_position_ki = 0.002f; /* 【现场必调】慢积分速度，先小后大 */
volatile float g_debug_integral_position_window_px = 20.0f; /* 【现场必调】位置积分窗口 */
volatile float g_debug_integral_velocity_window_px_s = 30.0f; /* 【现场必调】速度积分窗口 */
volatile float g_debug_angle_trim_limit_deg = 0.30f; /* 【安全参数】最大积分倾角 */
volatile float g_debug_angle_trim_deg = 0.0f; /* 【只读观察】当前学习到的补偿 */
volatile uint8_t g_debug_angle_trim_active = 0U; /* 【只读观察】本帧是否正在积分 */
volatile uint8_t g_debug_angle_trim_param_valid = 1U; /* 【只读观察】参数是否合法 */

/*
 * 【现场必调】稳定到达判据。
 * 这三个量应按题目允许的位置误差、现场视觉抖动和规定稳定时间设置。
 * 容差太小会永远不到达；容差太大会在小球仍运动时提前判定完成。
 */
volatile float g_debug_stable_position_tolerance_px = 5.0f; /* 【现场必调】允许位置误差 */
volatile float g_debug_stable_velocity_tolerance_px_s = 10.0f; /* 【现场必调】允许球速 */
volatile uint32_t g_debug_stable_hold_ms = 500U; /* 【现场必调】连续满足的最短时间 */
volatile uint8_t g_debug_stable_param_valid = 1U; /* 【只读观察】 */
volatile uint8_t g_debug_ball_stable = 0U; /* 【只读观察】1=稳定到达 */
volatile uint32_t g_debug_stable_start_tick = 0U; /* 【只读观察】 */
volatile uint32_t g_debug_stable_elapsed_ms = 0U; /* 【只读观察】连续达标时间 */

volatile float g_debug_table_delta_pulse = 0.0f;
volatile uint8_t g_debug_table_lookup_valid = 0U;
volatile int32_t g_debug_target_delta_pulse = 0;
volatile uint8_t g_debug_angle_map_segment = 0xFFU;

#define BALANCE_MOTOR_CLOSED_LOOP_MODE   2U    /* 【一般不调】驱动器闭环位置模式 */
#define BALANCE_MOTOR_HOME_MODE          0U    /* 【硬件确认】必须匹配实际回零方案 */
#define BALANCE_MOTOR_CMD_GAP_MS         20U   /* 【一般不调】串口命令间隔 */
#define BALANCE_MOTOR_HOME_WAIT_MS       3000U /* 【现场确认】固定回零等待时间 */
#define BALANCE_BOOT_ZERO_WAIT_MS        500U  /* 【现场确认】回水平等待时间 */
#define BALANCE_FEEDBACK_POLL_MIN_MS     20U
#define BALANCE_ENCODER_COUNT_PER_REV    65536LL
#define BALANCE_MAX_COMMAND_PULSE_PER_REV 1000000U

#define BALANCE_SAMPLE_DT_MIN_MS         5U
#define BALANCE_SAMPLE_DT_MAX_MS         200U

typedef enum
{
    BALANCE_STARTUP_IDLE = 0,
    BALANCE_STARTUP_WAIT_STOP,
    BALANCE_STARTUP_WAIT_MODE,
    BALANCE_STARTUP_WAIT_ENABLE,
    BALANCE_STARTUP_WAIT_HOME,
    BALANCE_STARTUP_WAIT_ZERO,
    BALANCE_STARTUP_DONE
} BalanceMotorStartupState_e;

static BalanceMotorStartupState_e g_motor_startup_state =
    BALANCE_STARTUP_IDLE;
static uint32_t g_motor_startup_state_tick = 0U;

/**
 * @brief 限幅函数 —— 将 value 钳制在 [min, max] 区间内
 * @param value     输入值
 * @param min_value 下限
 * @param max_value 上限
 * @return 限幅后的值
 *
 * @note 同时处理 NaN：若 value 为 NaN，所有比较均返回 false，
 *       最终返回 value 本身（NaN），上层调用者应自行检查。
 */
static float Balance_Clamp(float value, float min_value, float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }
    if (value < min_value)
    {
        return min_value;
    }
    return value;
}

/**
 * @brief 浮点数四舍五入转整数
 * @param value 待转换的浮点数
 * @return 最接近的 int32_t 整数值
 */
static int32_t Balance_RoundToInt(float value)
{
    if (value >= 0.0f)
    {
        return (int32_t)(value + 0.5f);
    }
    return (int32_t)(value - 0.5f);
}

/**
 * @brief 把驱动器0x36多圈位置换算成Emm_V5_Pos_Control使用的脉冲坐标
 * @note 0x36单位固定为65536/圈，而位置命令单位取决于驱动器细分。
 *       motor_positive_dir=1时，控制层正方向与驱动器返回值正方向相反，
 *       因此这里统一转换为倾角查表所使用的控制坐标。
 */
static uint8_t Balance_RawPositionToCommandPulse(const BalanceCtrl_t *b,
                                                  int64_t raw_position,
                                                  int32_t *command_pulse)
{
    uint32_t pulse_per_revolution =
        g_debug_motor_command_pulses_per_rev;
    int64_t control_position = raw_position;
    int64_t scaled_numerator;
    int64_t scaled_pulse;

    if ((command_pulse == NULL) ||
        (pulse_per_revolution == 0U) ||
        (pulse_per_revolution > BALANCE_MAX_COMMAND_PULSE_PER_REV))
    {
        return 0U;
    }

    if (b->motor_positive_dir != 0U)
    {
        control_position = -control_position;
    }

    /*
     * 0x36协议幅值最多为uint32，乘以最多1000000脉冲/圈仍在int64范围内。
     * 加减半圈编码器计数，实现有符号四舍五入。
     */
    scaled_numerator =
        control_position * (int64_t)pulse_per_revolution;
    if (scaled_numerator >= 0)
    {
        scaled_numerator += BALANCE_ENCODER_COUNT_PER_REV / 2LL;
    }
    else
    {
        scaled_numerator -= BALANCE_ENCODER_COUNT_PER_REV / 2LL;
    }
    scaled_pulse = scaled_numerator / BALANCE_ENCODER_COUNT_PER_REV;

    if ((scaled_pulse > INT32_MAX) || (scaled_pulse < INT32_MIN))
    {
        return 0U;
    }

    *command_pulse = (int32_t)scaled_pulse;
    return 1U;
}

/**
 * @brief 电机失能手调期间，按固定周期读取单圈编码器和多圈实时位置
 * @note 只在manual_adjust_active状态调用，不与自动位置命令同时访问USART3。
 */
static void Balance_UpdateManualMotorFeedback(BalanceCtrl_t *b)
{
    static uint32_t last_poll_tick = 0U;
    static uint8_t query_position_next = 0U;
    uint32_t now = HAL_GetTick();
    uint32_t poll_period = g_debug_feedback_poll_period_ms;
    uint16_t encoder_value;
    int64_t motor_position;
    int32_t command_pulse;
    uint8_t query_ok;

    /* Watch可将周期设为0，完全关闭手调反馈查询。 */
    if (poll_period == 0U)
    {
        return;
    }

    if (poll_period < BALANCE_FEEDBACK_POLL_MIN_MS)
    {
        poll_period = BALANCE_FEEDBACK_POLL_MIN_MS;
    }

    if ((last_poll_tick != 0U) &&
        ((uint32_t)(now - last_poll_tick) < poll_period))
    {
        return;
    }
    last_poll_tick = now;

    /*
     * 每个轮询周期只执行一次阻塞式查询，0x31和0x36交替进行。
     * 这样即使驱动器没有回复，主控单次也只承受一次接收超时。
     */
    if (query_position_next == 0U)
    {
        query_ok =
            (uint8_t)Emm_V5_Read_Encoder_Value(b->motor_addr,
                                               &encoder_value);
        g_debug_encoder_valid = query_ok;

        if (query_ok != 0U)
        {
            g_debug_encoder_single_turn = encoder_value;
            g_debug_encoder_single_turn_deg =
                (float)encoder_value * (360.0f / 65536.0f);
        }
    }
    else
    {
        query_ok =
            (uint8_t)Emm_V5_Read_Current_Position(b->motor_addr,
                                                  &motor_position);
        g_debug_position_valid = query_ok;
        g_debug_position_scale_valid = 0U;

        if (query_ok != 0U)
        {
            g_debug_motor_position_raw = motor_position;
            g_debug_motor_position_deg =
                (float)motor_position * (360.0f / 65536.0f);

            if (Balance_RawPositionToCommandPulse(b,
                                                   motor_position,
                                                   &command_pulse) != 0U)
            {
                g_debug_hand_position_delta_pulse = command_pulse;
                g_debug_position_scale_valid = 1U;
            }
        }
    }
    query_position_next ^= 1U;

    if (query_ok != 0U)
    {
        g_debug_feedback_update_count++;
    }
    else
    {
        g_debug_feedback_error_count++;
    }
}

/**
 * @brief 检查整张倾角-电机位置表是否可以安全用于控制
 * @note 只有全部29个点都标定完成且满足单调性时才返回有效。
 */
static uint8_t Balance_ValidateAngleMap(const BalanceCtrl_t *b)
{
    uint32_t i;
    int8_t pulse_direction = 0;
    int64_t pulse_difference;
    int32_t min_delta_pulse;
    int32_t max_delta_pulse;

    if (b == NULL)
    {
        return 0U;
    }

    min_delta_pulse = g_debug_motor_min_delta_pulse;
    max_delta_pulse = g_debug_motor_max_delta_pulse;

    if ((min_delta_pulse > 0) ||
        (max_delta_pulse < 0) ||
        (min_delta_pulse > max_delta_pulse))
    {
        return 0U;
    }

    if ((g_debug_angle_map[BALANCE_ANGLE_MAP_ZERO_INDEX].valid == 0U) ||
        (fabsf(g_debug_angle_map[BALANCE_ANGLE_MAP_ZERO_INDEX].angle_deg)
            > 0.0001f) ||
        (g_debug_angle_map[BALANCE_ANGLE_MAP_ZERO_INDEX].delta_pulse != 0))
    {
        return 0U;
    }

    if (!(g_debug_angle_map[0].angle_deg <= -b->max_pipe_angle_deg) ||
        !(g_debug_angle_map[BALANCE_ANGLE_MAP_SIZE - 1U].angle_deg
            >= b->max_pipe_angle_deg))
    {
        return 0U;
    }

    for (i = 0U; i < BALANCE_ANGLE_MAP_SIZE; i++)
    {
        if ((g_debug_angle_map[i].valid == 0U) ||
            (g_debug_angle_map[i].delta_pulse < min_delta_pulse) ||
            (g_debug_angle_map[i].delta_pulse > max_delta_pulse))
        {
            return 0U;
        }
    }

    for (i = 0U; i < (BALANCE_ANGLE_MAP_SIZE - 1U); i++)
    {
        if (!(g_debug_angle_map[i + 1U].angle_deg
              > g_debug_angle_map[i].angle_deg))
        {
            return 0U;
        }

        pulse_difference =
            (int64_t)g_debug_angle_map[i + 1U].delta_pulse
            - (int64_t)g_debug_angle_map[i].delta_pulse;

        if (pulse_difference == 0)
        {
            return 0U;
        }

        if (pulse_direction == 0)
        {
            pulse_direction = (pulse_difference > 0) ? 1 : -1;
        }
        else if (((pulse_difference > 0) && (pulse_direction < 0)) ||
                 ((pulse_difference < 0) && (pulse_direction > 0)))
        {
            return 0U;
        }
    }

    return 1U;
}

/**
 * @brief 在目标附近、低速度时缓慢学习静态平衡倾角
 * @param position_error 小球目标位置减当前位置，单位px
 * @param ball_velocity  小球速度，单位px/s
 * @param dt_s           两个有效视觉帧之间的时间，单位s
 * @return 本周期应叠加到PD输出上的倾角补偿，单位deg
 *
 * @note 查表只负责提供“目标倾角到电机位置”的静态前馈。最终闭环仍由
 *       视觉小球位置完成，因此允许慢积分学习很小的非零倾角，补偿机械
 *       零点、安装水平和查表误差。
 */
static float Balance_UpdateAngleTrim(const BalanceCtrl_t *b,
                                     float position_error,
                                     float ball_velocity,
                                     float dt_s)
{
    float ki = g_debug_position_ki;
    float position_window =
        g_debug_integral_position_window_px;
    float velocity_window =
        g_debug_integral_velocity_window_px_s;
    float trim_limit = g_debug_angle_trim_limit_deg;
    float trim = g_debug_angle_trim_deg;

    /*
     * 使用 !(value >= 0) 或 !(value > 0) 的形式同时拒绝非法负值和NaN。
     * 查表无效时禁止积分，避免标定期间悄悄积累一个旧补偿量。
     */
    if (!(ki >= 0.0f) ||
        !(position_window > 0.0f) ||
        !(velocity_window > 0.0f) ||
        !(trim_limit >= 0.0f))
    {
        g_debug_angle_trim_param_valid = 0U;
        g_debug_angle_trim_active = 0U;
        return 0.0f;
    }
    g_debug_angle_trim_param_valid = 1U;

    if (trim != trim)
    {
        trim = 0.0f;
    }
    trim = Balance_Clamp(trim, -trim_limit, trim_limit);
    g_debug_angle_trim_deg = trim;

    if ((g_debug_angle_trim_enable == 0U) ||
        (g_debug_angle_map_enable == 0U) ||
        (Balance_ValidateAngleMap(b) == 0U))
    {
        g_debug_angle_trim_active = 0U;
        return 0.0f;
    }

    if ((dt_s > 0.0f) &&
        (fabsf(position_error) <= position_window) &&
        (fabsf(ball_velocity) <= velocity_window))
    {
        trim += ki * position_error * dt_s;
        trim = Balance_Clamp(trim, -trim_limit, trim_limit);
        g_debug_angle_trim_deg = trim;
        g_debug_angle_trim_active = 1U;
    }
    else
    {
        g_debug_angle_trim_active = 0U;
    }

    return trim;
}

/** @brief 清除“稳定到达”计时和结果。 */
static void Balance_ResetStableState(void)
{
    g_debug_ball_stable = 0U;
    g_debug_stable_start_tick = 0U;
    g_debug_stable_elapsed_ms = 0U;
}

/**
 * @brief 使用连续有效视觉帧判断小球是否稳定到达目标
 * @note 必须同时满足位置误差、速度容差并持续hold_ms；任一条件破坏就
 *       立即重新计时。这样不会因为某一帧速度恰好为0而误判完成。
 */
static void Balance_UpdateStableState(float position_error,
                                      float ball_velocity,
                                      uint32_t sample_tick,
                                      uint8_t motion_sample_valid)
{
    float position_tolerance =
        g_debug_stable_position_tolerance_px;
    float velocity_tolerance =
        g_debug_stable_velocity_tolerance_px_s;
    uint32_t hold_ms = g_debug_stable_hold_ms;

    if (!(position_tolerance >= 0.0f) ||
        !(velocity_tolerance >= 0.0f) ||
        (hold_ms == 0U))
    {
        g_debug_stable_param_valid = 0U;
        Balance_ResetStableState();
        return;
    }
    g_debug_stable_param_valid = 1U;

    if ((motion_sample_valid == 0U) ||
        !(fabsf(position_error) <= position_tolerance) ||
        !(fabsf(ball_velocity) <= velocity_tolerance))
    {
        Balance_ResetStableState();
        return;
    }

    if (g_debug_stable_start_tick == 0U)
    {
        g_debug_stable_start_tick = sample_tick;
        g_debug_stable_elapsed_ms = 0U;
        g_debug_ball_stable = 0U;
        return;
    }

    g_debug_stable_elapsed_ms =
        (uint32_t)(sample_tick - g_debug_stable_start_tick);
    if (g_debug_stable_elapsed_ms >= hold_ms)
    {
        g_debug_stable_elapsed_ms = hold_ms;
        g_debug_ball_stable = 1U;
    }
}

/**
 * @brief 在完整标定表中查找目标倾角并进行分段线性插值
 * @retval 1=插值成功；0=表无效
 */
static uint8_t Balance_LookupDeltaPulse(const BalanceCtrl_t *b,
                                        float pipe_angle_deg,
                                        float *delta_pulse)
{
    uint32_t i;
    float angle0;
    float angle1;
    float ratio;
    int32_t pulse0;
    int32_t pulse1;

    if ((delta_pulse == NULL) ||
        (Balance_ValidateAngleMap(b) == 0U))
    {
        return 0U;
    }

    if (pipe_angle_deg <= g_debug_angle_map[0].angle_deg)
    {
        *delta_pulse = (float)g_debug_angle_map[0].delta_pulse;
        g_debug_angle_map_segment = 0U;
        return 1U;
    }

    if (pipe_angle_deg >=
        g_debug_angle_map[BALANCE_ANGLE_MAP_SIZE - 1U].angle_deg)
    {
        *delta_pulse =
            (float)g_debug_angle_map[BALANCE_ANGLE_MAP_SIZE - 1U].delta_pulse;
        g_debug_angle_map_segment =
            (uint8_t)(BALANCE_ANGLE_MAP_SIZE - 2U);
        return 1U;
    }

    for (i = 0U; i < (BALANCE_ANGLE_MAP_SIZE - 1U); i++)
    {
        angle0 = g_debug_angle_map[i].angle_deg;
        angle1 = g_debug_angle_map[i + 1U].angle_deg;

        if ((pipe_angle_deg >= angle0) &&
            (pipe_angle_deg <= angle1))
        {
            pulse0 = g_debug_angle_map[i].delta_pulse;
            pulse1 = g_debug_angle_map[i + 1U].delta_pulse;
            ratio =
                (pipe_angle_deg - angle0) / (angle1 - angle0);
            *delta_pulse =
                (float)pulse0
                + ratio * ((float)pulse1 - (float)pulse0);
            g_debug_angle_map_segment = (uint8_t)i;
            return 1U;
        }
    }

    return 0U;
}

/**
 * @brief 倾角 → 电机绝对脉冲 转换（控制链的最后一步）
 *
 * 流程：
 *   1. 查表未启用 → 直接返回水平零点 motor_zero_pulse（电机不动）
 *   2. 查表已启用 → 在29点标定表中分段线性插值
 *   3. 插值结果做机械行程保护（min/max_delta_pulse 限幅）
 *   4. delta_pulse + motor_zero_pulse → 绝对脉冲位置
 *
 * @param pipe_angle_deg 目标摆杆倾角（度），由 PD+慢积分 计算得出
 * @return 发给 Emm_V5_Pos_Control 的绝对脉冲值
 *
 * @warning 查表未启用时，无论 pipe_angle_deg 是多少，永远返回 0。
 *          这就是为什么必须先完成标定再调 PD。
 */
static int32_t Balance_AngleToPulse(const BalanceCtrl_t *b,
                                    float pipe_angle_deg)
{
    float table_delta_pulse = 0.0f;  /* 查表插值得到的相对脉冲 */
    uint8_t table_valid;             /* 查表是否成功 */
    int32_t min_delta_pulse;         /* 负向机械行程保护 */
    int32_t max_delta_pulse;         /* 正向机械行程保护 */
    int32_t delta_pulse;             /* 限幅后的相对脉冲（四舍五入整数） */
    int64_t target_pulse;            /* 绝对脉冲 = 零点 + 相对脉冲 */

    /*
     * 查表未启用或整张表不合格时只返回水平零点。
     * 不使用机械公式，也不提供任何公式回退路径。
     */
    if (g_debug_angle_map_enable == 0U)
    {
        g_debug_angle_map_valid = 0U;
        g_debug_table_lookup_valid = 0U;
        g_debug_table_delta_pulse = 0.0f;
        g_debug_target_delta_pulse = 0;
        g_debug_angle_map_segment = 0xFFU;
        return b->motor_zero_pulse;
    }

    min_delta_pulse = g_debug_motor_min_delta_pulse;
    max_delta_pulse = g_debug_motor_max_delta_pulse;
    table_valid =
        Balance_LookupDeltaPulse(b,
                                 pipe_angle_deg,
                                 &table_delta_pulse);

    g_debug_angle_map_valid = table_valid;
    g_debug_table_lookup_valid = table_valid;
    g_debug_table_delta_pulse = table_delta_pulse;

    if (table_valid == 0U)
    {
        g_debug_target_delta_pulse = 0;
        g_debug_angle_map_segment = 0xFFU;
        return b->motor_zero_pulse;
    }

    /* 插值结果仍执行最终机械行程保护。 */
    if (table_delta_pulse > (float)max_delta_pulse)
    {
        table_delta_pulse = (float)max_delta_pulse;
    }
    else if (table_delta_pulse < (float)min_delta_pulse)
    {
        table_delta_pulse = (float)min_delta_pulse;
    }

    delta_pulse = Balance_RoundToInt(table_delta_pulse);
    target_pulse = (int64_t)b->motor_zero_pulse + (int64_t)delta_pulse;

    if (target_pulse > INT32_MAX)
    {
        target_pulse = INT32_MAX;
    }
    else if (target_pulse < INT32_MIN)
    {
        target_pulse = INT32_MIN;
    }

    g_debug_target_delta_pulse = delta_pulse;
    return (int32_t)target_pulse;
}

/**
 * @brief 向闭环步进电机发送绝对位置命令
 * @note  raF=true 使用 Emm_V5 驱动层定义的绝对位置模式。
 */
static void Balance_CommandMotorPulse(BalanceCtrl_t *b, int32_t target_pulse)
{
    uint8_t dir;
    uint32_t pulse_abs;

    if (target_pulse >= 0)
    {
        dir = b->motor_positive_dir;
        pulse_abs = (uint32_t)target_pulse;
    }
    else
    {
        dir = (uint8_t)(b->motor_positive_dir == 0U ? 1U : 0U);
        pulse_abs = (uint32_t)(-target_pulse);
    }

    Emm_V5_Pos_Control(b->motor_addr,
                       dir,
                       b->motor_pos_vel,
                       b->motor_acc,
                       pulse_abs,
                       true,
                       false);

    b->last_command_pulse = target_pulse;
    b->command_valid = 1U;
}

/**
 * @brief 空载标定时直接命令相对水平零点的电机脉冲
 * @note 该路径绕过倾角查表，但仍执行脉冲行程和重复命令保护。
 */
static void Balance_CommandManualDeltaPulse(BalanceCtrl_t *b,
                                            int32_t requested_delta_pulse)
{
    int32_t min_delta_pulse = g_debug_motor_min_delta_pulse;
    int32_t max_delta_pulse = g_debug_motor_max_delta_pulse;
    int32_t delta_pulse = requested_delta_pulse;
    int64_t target_pulse;
    uint32_t pulse_change;

    if ((min_delta_pulse > 0) ||
        (max_delta_pulse < 0) ||
        (min_delta_pulse > max_delta_pulse))
    {
        delta_pulse = 0;
    }
    else if (delta_pulse > max_delta_pulse)
    {
        delta_pulse = max_delta_pulse;
    }
    else if (delta_pulse < min_delta_pulse)
    {
        delta_pulse = min_delta_pulse;
    }

    target_pulse =
        (int64_t)b->motor_zero_pulse + (int64_t)delta_pulse;
    if (target_pulse > INT32_MAX)
    {
        target_pulse = INT32_MAX;
    }
    else if (target_pulse < INT32_MIN)
    {
        target_pulse = INT32_MIN;
    }

    b->target_motor_pulse = (int32_t)target_pulse;
    g_debug_target_delta_pulse = delta_pulse;

    if (b->command_valid != 0U)
    {
        if (b->target_motor_pulse >= b->last_command_pulse)
        {
            pulse_change =
                (uint32_t)(b->target_motor_pulse - b->last_command_pulse);
        }
        else
        {
            pulse_change =
                (uint32_t)(b->last_command_pulse - b->target_motor_pulse);
        }

        if (pulse_change < b->min_command_pulse)
        {
            return;
        }
    }

    Balance_CommandMotorPulse(b, b->target_motor_pulse);
}

/**
 * @brief 目标倾角 → 电机位置命令（角度限幅 + 死区 + 查表 + 重复命令抑制）
 *
 * 处理流程：
 *   1. 限幅：将倾角钳制在 ±max_pipe_angle_deg 以内（安全保护）
 *   2. 死区：|倾角| < angle_dead_zone 时强制归零（避免电机在水平附近抖动）
 *   3. 查表：调用 Balance_AngleToPulse 将倾角转为绝对脉冲
 *   4. 去抖：若本次脉冲与上次相差 < min_command_pulse，不重复发命令
 *   5. 发送：调用 Balance_CommandMotorPulse 向驱动器发送位置命令
 *
 * @param b              平衡控制结构体指针
 * @param pipe_angle_deg 由 PD+慢积分 计算出的原始目标倾角（度）
 */
static void Balance_CommandPipeAngle(BalanceCtrl_t *b, float pipe_angle_deg)
{
    int32_t target_pulse;    /* 查表换算后的目标绝对脉冲 */
    uint32_t pulse_change;   /* 本次目标与上次命令之间的脉冲差 */

    /* 第1步：安全限幅，绝对不能超出机械允许范围 */
    pipe_angle_deg = Balance_Clamp(pipe_angle_deg,
                                   -b->max_pipe_angle_deg,
                                   b->max_pipe_angle_deg);

    /* 第2步：小角度死区，|倾角| < 0.02° 时视为水平，避免电机微振 */
    if (fabsf(pipe_angle_deg) < b->angle_dead_zone_deg)
    {
        pipe_angle_deg = 0.0f;
    }

    /* 第3步：倾角 → 脉冲（查表线性插值，表未启用则永远返回0） */
    target_pulse = Balance_AngleToPulse(b, pipe_angle_deg);

    /* 第4步：重复命令抑制 —— 脉冲变化太小就不发，减少串口负载 */
    if (b->command_valid != 0U)
    {
        if (target_pulse >= b->last_command_pulse)
        {
            pulse_change = (uint32_t)(target_pulse - b->last_command_pulse);
        }
        else
        {
            pulse_change = (uint32_t)(b->last_command_pulse - target_pulse);
        }

        if (pulse_change < b->min_command_pulse)
        {
            /* 只更新观测量，不向驱动器发重复命令 */
            b->target_pipe_angle_deg = pipe_angle_deg;
            b->target_motor_pulse = target_pulse;
            return;
        }
    }

    /* 第5步：记录目标值并发送电机位置命令 */
    b->target_pipe_angle_deg = pipe_angle_deg;
    b->target_motor_pulse = target_pulse;
    Balance_CommandMotorPulse(b, target_pulse);
}

/**
 * @retval 1=本周期处理了调试命令，调用者应立即返回；0=无新命令
 */
static uint8_t Balance_ProcessDebugZeroCommand(BalanceCtrl_t *b)
{
    uint8_t command = g_debug_zero_command;

    if (command == BALANCE_DEBUG_ZERO_CMD_NONE)
    {
        return 0U;
    }

    g_debug_zero_command = BALANCE_DEBUG_ZERO_CMD_NONE;

    if (command == BALANCE_DEBUG_ZERO_CMD_RELEASE)
    {
        /*
         * 兼容旧Watch操作：命令1只切换到唯一的RELEASE调试模式，
         * 实际停止/失能由Balance_ProcessDebugMode()统一处理。
         */
        g_debug_mode = BALANCE_DEBUG_MODE_RELEASE;
        return 0U;
    }

    if (command == BALANCE_DEBUG_ZERO_CMD_CAPTURE_SAVE)
    {
        if ((b->manual_adjust_active == 0U) ||
            (b->motor_ready == 0U))
        {
            g_debug_zero_result = BALANCE_DEBUG_ZERO_BAD_COMMAND;
            return 1U;
        }

        /*
         * 调零第二步：
         * 1. 将人工调好的水平位置保存为驱动器单圈原点；
         * 2. 将当前驱动器位置坐标清零；
         * 3. 重新使能并命令绝对位置0。
         *
         * 水平零点保存在步进驱动器，不擦写STM32 Flash。
         * 当前驱动层只发送命令、未解析应答，所以SAVED表示
         * “保存命令已经发送”，并不等价于驱动器返回成功确认。
         */
        Emm_V5_Origin_Set_O(b->motor_addr, true);
        osDelay(BALANCE_MOTOR_CMD_GAP_MS);
        Emm_V5_Reset_CurPos_To_Zero(b->motor_addr);
        osDelay(BALANCE_MOTOR_CMD_GAP_MS);

        b->motor_zero_pulse = 0;
        g_debug_zero_pulse = 0;
        g_debug_angle_trim_deg = 0.0f;
        g_debug_angle_trim_active = 0U;
        g_debug_angle_trim_reset_command = 0U;
        Emm_V5_Modify_Ctrl_Mode(b->motor_addr,
                                false,
                                BALANCE_MOTOR_CLOSED_LOOP_MODE);
        osDelay(BALANCE_MOTOR_CMD_GAP_MS);
        Emm_V5_En_Control(b->motor_addr, true, false);
        osDelay(BALANCE_MOTOR_CMD_GAP_MS);

        b->manual_adjust_active = 0U;
        b->command_valid = 0U;
        g_debug_mode = BALANCE_DEBUG_MODE_AUTO;
        Balance_ResetStableState();
        Balance_CommandMotorPulse(b, b->motor_zero_pulse);
        g_debug_zero_result = BALANCE_DEBUG_ZERO_SAVED;
        return 1U;
    }

    if (command == BALANCE_DEBUG_ZERO_CMD_EXIT_NO_SAVE)
    {
        if (b->manual_adjust_active == 0U)
        {
            g_debug_zero_result = BALANCE_DEBUG_ZERO_BAD_COMMAND;
            return 1U;
        }

        /*
         * 若RELEASE打断了启动回零，此时没有可返回的可靠零点。
         * 只退出释放并恢复AUTO，随后非阻塞启动状态机会从头重新回零。
         */
        if (b->motor_ready == 0U)
        {
            b->manual_adjust_active = 0U;
            b->command_valid = 0U;
            g_debug_mode = BALANCE_DEBUG_MODE_AUTO;
            Balance_ResetStableState();
            g_debug_zero_result = BALANCE_DEBUG_ZERO_EXITED;
            return 1U;
        }

        /*
         * 只退出手动释放，不修改驱动器原点。
         * 适用于用手转动电机采集非零倾角查表点；重新使能后命令原水平零点。
         */
        Emm_V5_Modify_Ctrl_Mode(b->motor_addr,
                                false,
                                BALANCE_MOTOR_CLOSED_LOOP_MODE);
        osDelay(BALANCE_MOTOR_CMD_GAP_MS);
        Emm_V5_En_Control(b->motor_addr, true, false);
        osDelay(BALANCE_MOTOR_CMD_GAP_MS);

        b->manual_adjust_active = 0U;
        b->command_valid = 0U;
        g_debug_mode = BALANCE_DEBUG_MODE_AUTO;
        Balance_ResetStableState();
        Balance_CommandMotorPulse(b, b->motor_zero_pulse);
        g_debug_zero_result = BALANCE_DEBUG_ZERO_EXITED;
        return 1U;
    }

    g_debug_zero_result = BALANCE_DEBUG_ZERO_BAD_COMMAND;
    return 1U;
}

/**
 * @brief 执行唯一的Keil Watch调试模式
 * @retval 1=本周期由调试模式接管，调用者应返回；0=处于AUTO模式
 */
static uint8_t Balance_ProcessDebugMode(BalanceCtrl_t *b)
{
    static BalanceDebugMode_e previous_mode =
        BALANCE_DEBUG_MODE_AUTO;
    BalanceDebugMode_e mode = g_debug_mode;

    switch (mode)
    {
        case BALANCE_DEBUG_MODE_AUTO:
        case BALANCE_DEBUG_MODE_RELEASE:
        case BALANCE_DEBUG_MODE_MANUAL_PULSE:
        case BALANCE_DEBUG_MODE_MANUAL_ANGLE:
            g_debug_mode_valid = 1U;
            break;

        default:
            /*
             * Watch写入非法枚举时选择最安全的RELEASE，而不是继续自动运动。
             */
            g_debug_mode_valid = 0U;
            g_debug_mode = BALANCE_DEBUG_MODE_RELEASE;
            mode = BALANCE_DEBUG_MODE_RELEASE;
            break;
    }

    if (mode != previous_mode)
    {
        previous_mode = mode;
        b->current_vel = 0.0f;
        b->last_sample_tick = 0U;
        b->command_valid = 0U;
        Balance_ResetStableState();
    }

    if (mode == BALANCE_DEBUG_MODE_RELEASE)
    {
        if (b->manual_adjust_active == 0U)
        {
            Emm_V5_Stop_Now(b->motor_addr, false);
            /* 先失能，确保进入RELEASE后尽快撤掉保持力矩。 */
            Emm_V5_En_Control(b->motor_addr, false, false);
            Emm_V5_Modify_Ctrl_Mode(b->motor_addr, false, 1U);

            b->manual_adjust_active = 1U;
            b->command_valid = 0U;
            g_debug_encoder_valid = 0U;
            g_debug_position_valid = 0U;
            g_debug_position_scale_valid = 0U;
            g_debug_zero_result = BALANCE_DEBUG_ZERO_RELEASED;
        }

        Balance_UpdateManualMotorFeedback(b);
        return 1U;
    }

    /*
     * 从RELEASE直接切换到主动脉冲/手动角度时先重新使能。
     * 从RELEASE切回AUTO时回原水平零点且不保存新零点。
     */
    if (b->manual_adjust_active != 0U)
    {
        /* 从开环切回闭环FOC矢量模式，再使能 */
        Emm_V5_Modify_Ctrl_Mode(b->motor_addr,
                                false,
                                BALANCE_MOTOR_CLOSED_LOOP_MODE);
        osDelay(BALANCE_MOTOR_CMD_GAP_MS);
        Emm_V5_En_Control(b->motor_addr, true, false);
        osDelay(BALANCE_MOTOR_CMD_GAP_MS);
        b->manual_adjust_active = 0U;
        b->command_valid = 0U;

        if (mode == BALANCE_DEBUG_MODE_AUTO)
        {
            Balance_CommandMotorPulse(b, b->motor_zero_pulse);
            g_debug_zero_result = BALANCE_DEBUG_ZERO_EXITED;
            return 1U;
        }
    }

    if (mode == BALANCE_DEBUG_MODE_MANUAL_PULSE)
    {
        Balance_CommandManualDeltaPulse(b,
                                        g_debug_manual_delta_pulse);
        return 1U;
    }

    if (mode == BALANCE_DEBUG_MODE_MANUAL_ANGLE)
    {
        Balance_CommandPipeAngle(b,
                                 g_debug_manual_angle_deg);
        return 1U;
    }

    return 0U;
}

/**
 * @brief 根据当前平衡状态更新目标像素位置
 *
 * 四种状态的目标位置：
 *   BALANCE_KEEP_CENTER    → pos_center（摆杆中心O）
 *   BALANCE_MOVE_5CM       → 独立标定的+5cm或-5cm像素目标
 *   BALANCE_KEEP_ARBITRARY → arbitrary_pos（用户指定的任意位置）
 *   BALANCE_STOP           → pos_center（停止时目标回中心，但 Balance_Run 会直接命令水平，不使用此值）
 */
static void Balance_UpdateTargetPosition(BalanceCtrl_t *b)
{
    switch (b->state)
    {
        case BALANCE_MOVE_5CM:
            /* 当前安装中，物理+5cm位于相机X减小的一侧。 */
            b->target_pos = (b->move_direction > 0) ?
                b->pos_positive_5cm : b->pos_negative_5cm;
            break;

        case BALANCE_KEEP_CENTER:
            b->target_pos = b->pos_center;
            break;

        case BALANCE_KEEP_ARBITRARY:
            b->target_pos = b->arbitrary_pos;
            break;

        case BALANCE_STOP:
        default:
            b->target_pos = b->pos_center;
            break;
    }
}

///**
// * @brief OLED 实时显示控制状态
// *
// * 显示内容（每5次 Balance_Run 刷新一次，即约50ms刷新）：
// *   行2 (y=32): P:滤波位置  V:球速度    如 "P: 360 V:  15"
// *   行3 (y=48): Ang:目标倾角             如 "Ang:0.5"
// *
// * 注：Yaw 角度由 imu_task 单独刷新（y=16），不受此函数影响。
// */
//static void Balance_OLED_Display(void)
//{
//    char buf[20];

//    /* 显示滤波后的钢球像素位置和球速 */
//    snprintf(buf, sizeof(buf), "P:%4.0f V:%4.0f",
//             g_balance_ctrl.current_pos_filtered,
//             g_balance_ctrl.current_vel);
//    OLED_ShowString(0, 32, (uint8_t *)buf, 16);

//    /* 显示计算出的目标摆杆倾角 */
//    snprintf(buf, sizeof(buf), "Ang:%3.1f",
//             g_balance_ctrl.target_pipe_angle_deg);
//    OLED_ShowString(0, 48, (uint8_t *)buf, 16);
//}

/**
 * @brief 平衡控制系统初始化 —— 上电时由 main_task 调用一次
 *
 * 初始化顺序：
 *   1. DWT_Init()：初始化微秒延时（Emm_V5 串口通信需要）
 *   2. 控制参数：Kp/Kd/滤波系数/安全限幅 → 只作为安全起点，需现场整定
 *   3. 电机参数：地址/方向/加速度/转速/零点
 *   4. 视觉标定：中心像素/5cm像素差/任意位置
 *   5. 运行时变量：全部清零或设为初始值
 *   6. 调试变量：g_debug_mode = AUTO，清空慢积分和稳定状态
 *
 * @note 此函数只初始化软件变量，不操作硬件。
 *       电机使能和回零由后续的 Balance_MotorStartupAndHome() 完成。
 */
void Balance_Init(void)
{
    BalanceCtrl_t *b = &g_balance_ctrl;

    /* 初始化 DWT 周期计数器，供 Emm_V5 驱动层的微秒延时使用 */
    DWT_Init();

    /*
     * 【现场必调】钢球控制器初始参数，只作为安全上板起点：
     *
     * target_angle = position_kp*position_error
     *              - velocity_kd*ball_velocity
     *
     * position_kp负责向目标方向加速；velocity_kd提供反向阻尼/制动。
     * 两个增益当前分别以像素和像素每秒为输入单位。
     *
     * 推荐调节方法：
     * 1. 先关闭慢积分，低Kp、低Kd上板，并确认小球运动方向正确；
     * 2. 缓慢增加Kp，直到小球能明显回到目标，但允许暂时振荡；
     * 3. 再增加Kd抑制越过目标和往返振荡；
     * 4. 视觉坐标抖动大时减小filter_alpha；响应太迟钝时适当增大；
     * 5. Kp/Kd稳定后，才调上面的近目标慢积分参数。
     *
     * Keil Watch路径：
     * g_balance_ctrl.position_kp / velocity_kd / filter_alpha。
     */
    b->position_kp         = 0.060f; /* 【现场必调】位置误差到倾角的增益 */
    b->velocity_kd         = 0.023f; /* 【现场必调】球速阻尼增益 */
    b->filter_alpha        = 0.35f;  /* 【现场必调】越小越平滑但延迟越大 */
    b->max_pipe_angle_deg  = 3.5f;   /* 【安全参数】不超过当前实测查表范围 */
    /*
     * 【现场必调，最后调】查表已在±0.1度附近加密，死区必须明显小于最小非零表点，
     * 否则慢积分学习到的小倾角会被直接清零。
     * 电机频繁来回抖动时可略增；出现目标附近静差时应减小，不能大于0.1度。
     */
    b->angle_dead_zone_deg = 0.02f;

    b->motor_addr             = 2U;  /* 【硬件配置】必须与驱动器地址一致 */
    b->motor_positive_dir     = 1U;  /* 【现场必须确认】正倾角对应的电机方向 */
    b->motor_acc              = 50U; /* 【现场必调】过大会冲击，过小会跟随迟钝 */
    b->motor_pos_vel          = 60U; /* 【现场必调】位置命令最大转速RPM */
    b->motor_zero_pulse       = 0;   /* 【一般不调】驱动器保存原点并清零后固定为0 */
    g_debug_zero_pulse = b->motor_zero_pulse;

    b->min_command_pulse      = 1U;  /* 【一般不调】抑制重复发送极小位置变化 */

    /*
     * 【视觉标定】下面是像素目标，不是机械长度。
     * 三个值均为K230发送的ROI相对坐标，不是画面绝对坐标。
     * +5cm和-5cm分别保存，以补偿相机透视导致的左右比例差异。
     * arbitrary_pos和move_direction属于任务运行参数，可在Watch或上层状态机修改。
     */
    b->pos_center      = VISION_POS_CENTER_PX;
    b->pos_positive_5cm = VISION_POS_POSITIVE_5CM_PX;
    b->pos_negative_5cm = VISION_POS_NEGATIVE_5CM_PX;
    b->arbitrary_pos   = b->pos_center;/* 【任务参数】任意保持位置 */
    b->move_direction  = 1;            /* +1去+5cm，-1去-5cm */

    b->state                   = BALANCE_STOP;
    b->target_pos              = b->pos_center;
    b->current_pos_raw         = b->pos_center;
    b->current_pos_filtered    = b->pos_center;
    b->last_pos_filtered       = b->pos_center;
    b->current_vel             = 0.0f;
    b->target_pipe_angle_deg   = 0.0f;
    b->target_motor_pulse      = b->motor_zero_pulse;
    b->last_command_pulse      = b->motor_zero_pulse;
    b->last_sample_tick        = 0U;
    b->motor_ready             = 0U;
    b->command_valid           = 0U;
    b->manual_adjust_active    = 0U;
    b->initialized             = 1U;

    g_motor_startup_state = BALANCE_STARTUP_IDLE;
    g_motor_startup_state_tick = 0U;

    g_debug_mode = BALANCE_DEBUG_MODE_AUTO;
    g_debug_mode_valid = 1U;
    g_debug_angle_trim_deg = 0.0f;
    g_debug_angle_trim_active = 0U;
    g_debug_angle_trim_reset_command = 0U;
    Balance_ResetStableState();
}

/**
 * @brief 设置闭环模式、使能电机并执行上电回零
 * @note motor_ready表示回零命令已发送并完成固定等待，不解析驱动器状态。
 */
uint8_t Balance_MotorStartupAndHome(void)
{
    BalanceCtrl_t *b = &g_balance_ctrl;
    uint32_t now = HAL_GetTick();

    if (b->initialized == 0U)
    {
        return 0U;
    }

    /*
     * 回零仍使用固定等待时间，不读取0x3B；但流程改为按Tick逐步推进。
     * 每次调用最多发送一组短命令，主任务不再被3秒等待阻塞。
     */
    if (g_motor_startup_state == BALANCE_STARTUP_DONE)
    {
        return 1U;
    }

    /* 启动回零被RELEASE打断后保持失能；退出RELEASE时从头安全重启。 */
    if (g_debug_mode == BALANCE_DEBUG_MODE_RELEASE)
    {
        g_motor_startup_state = BALANCE_STARTUP_IDLE;
        g_motor_startup_state_tick = now;
        b->motor_ready = 0U;
        return 0U;
    }

    switch (g_motor_startup_state)
    {
        case BALANCE_STARTUP_IDLE:
            b->motor_ready = 0U;
            b->command_valid = 0U;
            Emm_V5_Stop_Now(b->motor_addr, false);
            g_motor_startup_state = BALANCE_STARTUP_WAIT_STOP;
            g_motor_startup_state_tick = now;
            break;

        case BALANCE_STARTUP_WAIT_STOP:
            if ((uint32_t)(now - g_motor_startup_state_tick) >=
                BALANCE_MOTOR_CMD_GAP_MS)
            {
                Emm_V5_Modify_Ctrl_Mode(b->motor_addr,
                                        false,
                                        BALANCE_MOTOR_CLOSED_LOOP_MODE);
                g_motor_startup_state = BALANCE_STARTUP_WAIT_MODE;
                g_motor_startup_state_tick = now;
            }
            break;

        case BALANCE_STARTUP_WAIT_MODE:
            if ((uint32_t)(now - g_motor_startup_state_tick) >=
                BALANCE_MOTOR_CMD_GAP_MS)
            {
                Emm_V5_En_Control(b->motor_addr, true, false);
                g_motor_startup_state = BALANCE_STARTUP_WAIT_ENABLE;
                g_motor_startup_state_tick = now;
            }
            break;

        case BALANCE_STARTUP_WAIT_ENABLE:
            if ((uint32_t)(now - g_motor_startup_state_tick) >=
                BALANCE_MOTOR_CMD_GAP_MS)
            {
                Emm_V5_Origin_Trigger_Return(b->motor_addr,
                                             BALANCE_MOTOR_HOME_MODE,
                                             false);
                g_motor_startup_state = BALANCE_STARTUP_WAIT_HOME;
                g_motor_startup_state_tick = now;
            }
            break;

        case BALANCE_STARTUP_WAIT_HOME:
            if ((uint32_t)(now - g_motor_startup_state_tick) >=
                BALANCE_MOTOR_HOME_WAIT_MS)
            {
                Emm_V5_Stop_Now(b->motor_addr, false);
                b->last_sample_tick = 0U;
                b->command_valid = 0U;
                b->manual_adjust_active = 0U;
                Balance_ResetStableState();

                /* 单圈回零完成后，驱动器原点0即为水管水平位置。 */
                Balance_CommandMotorPulse(b, b->motor_zero_pulse);
                g_motor_startup_state = BALANCE_STARTUP_WAIT_ZERO;
                g_motor_startup_state_tick = now;
            }
            break;

        case BALANCE_STARTUP_WAIT_ZERO:
            if ((uint32_t)(now - g_motor_startup_state_tick) >=
                BALANCE_BOOT_ZERO_WAIT_MS)
            {
                b->motor_ready = 1U;
                g_motor_startup_state = BALANCE_STARTUP_DONE;
                return 1U;
            }
            break;

        case BALANCE_STARTUP_DONE:
        default:
            return 1U;
    }

    return 0U;
}

/**
 * @brief 设置平衡状态函数
 * @param new_state 新的平衡状态值
 * @note 此函数用于切换平衡系统的控制状态，并在状态切换时进行必要的初始化操作
 */
void Balance_SetState(BalanceState_e new_state)
{
    BalanceCtrl_t *b = &g_balance_ctrl;    // 获取全局平衡控制结构体指针

    if (b->initialized == 0U)
    {
        return;
    }

    switch (new_state)
    {
        case BALANCE_STOP:
        case BALANCE_MOVE_5CM:
        case BALANCE_KEEP_CENTER:
        case BALANCE_KEEP_ARBITRARY:
            break;

        default:
            new_state = BALANCE_STOP;
            break;
    }

    if (b->state == new_state)
    {
        return;
    }

    /*
     * 切换控制目标时清除旧速度和旧采样时间，防止不同任务之间
     * 使用上一状态的差分数据产生瞬时大角度命令。
     * 这是为了确保状态切换时的平稳性，避免因数据残留导致的控制突变
     */
    b->state = new_state;           // 更新状态
    b->current_vel = 0.0f;         // 重置当前速度
    b->last_sample_tick = 0U;      // 重置上次采样时间戳
    b->command_valid = 0U;         // 重置命令有效性标志
    Balance_ResetStableState();
    Balance_UpdateTargetPosition(b);
}

/**
 * @brief 保存按键瞬间的小球位置并进入任意位置保持
 * @param position_px K230发送的ROI相对X坐标
 * @retval 1=目标已保存；0=控制器未初始化或坐标无效
 *
 * @note 该接口即使已处于BALANCE_KEEP_ARBITRARY也会重新初始化动态量，
 *       防止第二次按PB11时沿用旧目标的速度、采样时间和慢积分补偿。
 */
uint8_t Balance_SetArbitraryPosition(float position_px)
{
    BalanceCtrl_t *b = &g_balance_ctrl;

    if ((b->initialized == 0U) ||
        !(position_px >= 0.0f) ||
        !(position_px < (float)VISION_ROI_WIDTH_PX))
    {
        return 0U;
    }

    b->arbitrary_pos = position_px;
    b->state = BALANCE_KEEP_ARBITRARY;
    b->current_vel = 0.0f;
    b->last_sample_tick = 0U;
    b->command_valid = 0U;

    /* 新目标从零补偿开始，避免旧目标积分在捕获瞬间推动小球。 */
    g_debug_angle_trim_deg = 0.0f;
    g_debug_angle_trim_active = 0U;
    g_debug_angle_trim_reset_command = 0U;
    Balance_ResetStableState();
    Balance_UpdateTargetPosition(b);
    return 1U;
}

/**
 * @brief Change the +/-5 cm target and clear dynamics from the old target.
 * @param direction Positive selects +5 cm; negative selects -5 cm.
 * @note Directly writing move_direction would leave the previous velocity,
 *       sample timestamp and stable-arrival result active during reversal.
 */
void Balance_SetMoveDirection(int8_t direction)
{
    BalanceCtrl_t *b = &g_balance_ctrl;
    int8_t new_direction = (direction < 0) ? -1 : 1;

    if (b->initialized == 0U)
    {
        return;
    }

    b->move_direction = new_direction;
    b->current_vel = 0.0f;
    b->last_sample_tick = 0U;
    b->command_valid = 0U;
    Balance_ResetStableState();
    Balance_UpdateTargetPosition(b);
}

/**
 * @brief 摄像头球位置PD控制
 * @param pos_x_raw   ROI内X像素，最左端为0，水管中心为360
 * @param sample_tick 本视觉帧的HAL毫秒时间戳
 */
/**
 * @brief 钢球平衡主控函数 —— 每收到新视觉帧时由 main_task 调用一次
 *
 * 控制优先级（从上到下依次判断，命中即返回）：
 *
 *  ① 未初始化/未回零              → 直接返回，不控制
 *  ② g_debug_zero_command != 0    → 处理一次性调零/保存命令
 *  ③ g_debug_mode != AUTO         → RELEASE释放 / MANUAL_PULSE标定 / MANUAL_ANGLE验证
 *  ④ BALANCE_STOP                 → 命令摆杆回到水平0度
 *  ⑤ sample_tick 重复或为0        → 跳过（同一帧不重复差分）
 *  ⑥ 正常运行                     → 一阶滤波 → 差分求速 → PD+慢积分 → 查表 → 发送电机位置
 *
 * @param pos_x_raw   钢球在ROI中的X像素坐标（0=最左，360=中心）
 * @param sample_tick 该视觉帧的 HAL_GetTick() 毫秒时间戳
 */
void Balance_Run(float pos_x_raw, uint32_t sample_tick)
{
    BalanceCtrl_t *b = &g_balance_ctrl;
    uint32_t dt_ms;          /* 两帧之间的毫秒差 */
    float dt_s = 0.0f;       /* 两帧之间的秒差，用于速度计算 */
    float position_error;    /* 目标位置 - 当前滤波位置 */
    float target_angle;      /* 最终输出的目标摆杆倾角 */
    uint8_t motion_sample_valid = 0U; /* 本帧是否成功计算出有效球速 */

    /* Watch清零命令在任何控制状态下都立即生效。 */
    if (g_debug_angle_trim_reset_command != 0U)
    {
        g_debug_angle_trim_reset_command = 0U;
        g_debug_angle_trim_deg = 0.0f;
        g_debug_angle_trim_active = 0U;
    }

    /*
     * 本函数的分支顺序就是控制优先级：
     * 未初始化/未回零 -> 一次性调零命令 -> g_debug_mode唯一调试模式
     * -> STOP回水平 -> 新视觉帧PD、慢积分和稳定到达判断。
     */
    if (b->initialized == 0U)
    {
        Balance_ResetStableState();
        return;
    }

    /*
     * 调零命令必须先于RELEASE分支处理：
     * 命令1可在回零期间立即释放；命令2/3可从RELEASE完成保存或退出。
     */
    if (g_debug_zero_command != BALANCE_DEBUG_ZERO_CMD_NONE)
    {
        if (Balance_ProcessDebugZeroCommand(b) != 0U)
        {
            return;
        }
    }

    /* RELEASE和非法模式在回零期间也必须立即生效。 */
    if ((g_debug_mode == BALANCE_DEBUG_MODE_RELEASE) ||
        ((uint32_t)g_debug_mode >
         (uint32_t)BALANCE_DEBUG_MODE_MANUAL_ANGLE))
    {
        (void)Balance_ProcessDebugMode(b);
        Balance_ResetStableState();
        return;
    }

    if (b->motor_ready == 0U)
    {
        Balance_ResetStableState();
        return;
    }

    /*
     * 只检查一个枚举，因此释放、主动脉冲和手动角度不可能同时接管。
     * RELEASE中轮询0x31/0x36；MANUAL_PULSE用于标定；
     * MANUAL_ANGLE用于验证完整查表。
     */
    if (Balance_ProcessDebugMode(b) != 0U)
    {
        return;
    }

    /*
     * 停止/失联时回到水管水平位置，而不是只停止在当前倾角。
     * command_valid用于避免每10ms重复发送同一条位置命令。
     */
    if (b->state == BALANCE_STOP)
    {
        Balance_ResetStableState();
        Balance_CommandPipeAngle(b, 0.0f);
        return;
    }

    /* ── ⑥ 正常运行：信号处理 + PD控制 ───────────────────── */

    /*
     * 防重复：同一个视觉帧只计算一次。
     * 如果主任务10ms周期内没有新帧到来，sample_tick 会和上次一样，
     * 此时直接返回，避免对同一帧数据重复差分产生虚假球速。
     */
    if (sample_tick == 0U)
    {
        Balance_ResetStableState();
        return;
    }

    if (sample_tick == b->last_sample_tick)
    {
        return;
    }

    /* 记录原始像素并更新当前状态对应的目标位置 */
    b->current_pos_raw = pos_x_raw;
    Balance_UpdateTargetPosition(b);

    /*
     * 信号处理：一阶低通滤波 + 差分求速
     *
     * 步骤：
     *  1. 判断是否为首帧（last_sample_tick == 0）：
     *     是 → 用原始值初始化滤波器，速度为0
     *  2. 计算帧间隔 dt_ms，检查是否在 [5ms, 200ms] 合法范围：
     *     否 → 间隔异常（丢帧/堵塞），重置滤波器，速度为0
     *  3. 合法间隔 → 一阶低通滤波 → 差分求球速
     *
     * 一阶低通滤波公式：
     *   filtered = α × raw + (1-α) × old_filtered
     *
     * 球速公式：
     *   velocity = (filtered_new - filtered_old) / dt_s
     */
    if (b->last_sample_tick == 0U)
    {
        /* 首帧：用原始值初始化滤波器，不计算速度 */
        b->current_pos_filtered = b->current_pos_raw;
        b->last_pos_filtered = b->current_pos_filtered;
        b->current_vel = 0.0f;
        b->last_sample_tick = sample_tick;
    }
    else
    {
        dt_ms = sample_tick - b->last_sample_tick;
        b->last_sample_tick = sample_tick;

        /* dt 太短（<5ms，视觉帧间隔不可能这么短）或太长（>200ms，丢帧）→ 丢弃 */
        if ((dt_ms < BALANCE_SAMPLE_DT_MIN_MS) ||
            (dt_ms > BALANCE_SAMPLE_DT_MAX_MS))
        {
            b->current_pos_filtered = b->current_pos_raw;
            b->last_pos_filtered = b->current_pos_filtered;
            b->current_vel = 0.0f;
        }
        else
        {
            /* 一阶低通滤波：α 越大越灵敏但越容易受噪声影响 */
            b->current_pos_filtered =
                b->filter_alpha * b->current_pos_raw
                + (1.0f - b->filter_alpha) * b->last_pos_filtered;

            /* 用滤波后的位置差分求球速（严禁原始像素直接差分） */
            dt_s = (float)dt_ms * 0.001f;
            b->current_vel =
                (b->current_pos_filtered - b->last_pos_filtered) / dt_s;
            b->last_pos_filtered = b->current_pos_filtered;
            motion_sample_valid = 1U;
        }
    }

    /*
     * PD + 慢积分 控制律：
     *
     *   target_angle = Kp × 位置误差  -  Kd × 球速度  +  慢积分补偿
     *
     * 各项含义：
     *   +Kp × 误差    → 球偏离目标越远，摆杆倾角越大，推动球回目标
     *   -Kd × 速度    → 球速越快，反向阻尼越大，防止冲过头
     *   +慢积分       → 仅在接近目标（<20px）且低速（<30px/s）时激活，
     *                    缓慢学习微小平衡倾角（≤±0.3°），消除机械安装误差
     */
    position_error = b->target_pos - b->current_pos_filtered;

    /* 限幅位置误差，仅在±5cm移动时启用，防止大偏差超调 */
    if (b->state == BALANCE_MOVE_5CM)
    {
        float limit = g_debug_max_position_error_px;
        if (!(limit > 0.0f)) { limit = 40.0f; }
        if (position_error >  limit) { position_error =  limit; }
        if (position_error < -limit) { position_error = -limit; }
    }

    Balance_UpdateStableState(b->target_pos - b->current_pos_filtered,
                              b->current_vel,
                              sample_tick,
                              motion_sample_valid);

    target_angle =
        b->position_kp * position_error
        - b->velocity_kd * b->current_vel
        + Balance_UpdateAngleTrim(b,
                                  position_error,
                                  b->current_vel,
                                  dt_s);

    Balance_CommandPipeAngle(b, target_angle);

    // /*
    //  * OLED 每 5 次有效控制周期刷新一次（约 50ms），
    //  * 避免频繁 I2C 通信影响主循环实时性。
    //  */
    // {
    //     static uint8_t oled_count = 0U;
    //     oled_count++;
    //     if (oled_count >= 5U)
    //     {
    //         oled_count = 0U;
    //         Balance_OLED_Display();
    //     }
    // }
}
