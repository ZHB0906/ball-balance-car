#ifndef __PID_CONTROL_H
#define __PID_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * 平衡滚球控制层结构
 * ==================
 *
 * 直接控制对象不是钢球位置，而是摆杆倾角：
 *
 *   钢球位置误差、钢球速度
 *              |
 *              v
 *   位置PD + 近目标慢积分计算目标摆杆角度
 *              |
 *              v
 *   实测倾角-电机位置标定表插值
 *              |
 *              v
 *   闭环步进电机绝对位置命令
 *
 * 查表作为静态前馈；钢球视觉位置才是系统最终反馈。
 * 当钢球接近目标且速度较低时，慢积分允许学习一个很小的非零平衡倾角，
 * 用来补偿机械零点、安装水平和查表误差。
 *
 * Balance_Run()的控制优先级由高到低为：
 * 1. Watch一次性调零命令；
 * 2. g_debug_mode指定的唯一调试模式；
 * 3. STOP状态回水平；
 * 4. 新视觉帧触发的钢球PD + 近目标慢积分控制。
 */

typedef enum
{
    BALANCE_STOP = 0,
    BALANCE_MOVE_5CM,
    BALANCE_KEEP_CENTER,
    BALANCE_KEEP_ARBITRARY
} BalanceState_e;

/*
 * Keil Watch唯一调试模式。只修改g_debug_mode即可切换，避免多个enable
 * 开关同时为1。RELEASE会停止并失能电机；从RELEASE切回其他模式时会
 * 重新使能。AUTO恢复视觉自动控制。
 */
typedef enum
{
    BALANCE_DEBUG_MODE_AUTO = 0,
    BALANCE_DEBUG_MODE_RELEASE,
    BALANCE_DEBUG_MODE_MANUAL_PULSE,
    BALANCE_DEBUG_MODE_MANUAL_ANGLE
} BalanceDebugMode_e;

#define BALANCE_ANGLE_MAP_SIZE       29U
#define BALANCE_ANGLE_MAP_ZERO_INDEX 14U

/*
 * 倾角查表点：
 * angle_deg为实际摆杆角度；
 * delta_pulse为相对水平零点0的实测电机脉冲；
 * valid=1表示该点已经完成现场标定，valid=0表示不参与插值。
 */
typedef struct
{
    float angle_deg;
    int32_t delta_pulse;
    uint8_t valid;
} BalanceAngleMapPoint_t;

typedef struct
{
    BalanceState_e state;

    /* 摄像头球位置PD + 近目标慢积分：输出目标摆杆角度。 */
    float position_kp;              // deg / px
    float velocity_kd;              // deg / (px/s)
    float filter_alpha;             // 新视觉位置的一阶滤波系数
    float max_pipe_angle_deg;       // 水管最大允许倾角
    float angle_dead_zone_deg;      // 小角度死区

    /* 闭环步进电机绝对位置参数。 */
    uint8_t motor_addr;
    uint8_t motor_positive_dir;     // 正水管角对应的电机方向
    uint8_t motor_acc;
    uint16_t motor_pos_vel;         // 位置命令的最大转速(RPM)
    int32_t motor_zero_pulse;       // 驱动器原点坐标，水平位置固定为0
    uint32_t min_command_pulse;     // 小于该变化量时不重复发指令

    /* 球位置标定。STM32内部统一使用以ROI最左端为0的非负像素。 */
    float pos_center;
    float pos_positive_5cm;
    float pos_negative_5cm;
    float arbitrary_pos;
    int8_t move_direction;

    /* 运行时观测量。 */
    float target_pos;
    float current_pos_raw;
    float current_pos_filtered;
    float last_pos_filtered;
    float current_vel;
    float target_pipe_angle_deg;
    int32_t target_motor_pulse;
    int32_t last_command_pulse;
    uint32_t last_sample_tick;

    uint8_t initialized;
    uint8_t motor_ready;            // 回零命令已发送并完成预设等待
    uint8_t command_valid;
    uint8_t manual_adjust_active;    // 电机已释放，正在手动调整零点
} BalanceCtrl_t;

extern BalanceCtrl_t g_balance_ctrl;

/*
 * Keil Watch 手动调零：
 * 1. 令g_debug_mode=BALANCE_DEBUG_MODE_RELEASE，停止并失能电机；
 * 2. 此时可用手转动无力矩的电机，并在Watch中观察下列反馈量；
 * 3a. 只有当前机械位置确实为水平零点时，才令g_debug_zero_command=2，
 *     将当前位置保存为驱动器单圈原点并重新使能；
 * 3b. 若只是采集倾角查表点，令g_debug_zero_command=3，不保存原点，
 *     重新使能并返回原来的水平零点。
 * 命令处理完成后会自动恢复为0，手调期间自动平衡控制暂停。
 *
 * g_debug_encoder_single_turn是0x31单圈值，每圈都会回绕；
 * g_debug_motor_position_raw是0x36多圈值，单位65536/电机圈；
 * g_debug_hand_position_delta_pulse已换算成位置命令的脉冲单位，
 * 可用于手动检查方向和粗略行程；正式表值应以电机使能主动到位的实测为准。
 */
extern volatile int32_t g_debug_zero_pulse;
extern volatile uint8_t g_debug_zero_command;
extern volatile uint8_t g_debug_zero_result;
extern volatile BalanceDebugMode_e g_debug_mode;
extern volatile uint8_t g_debug_mode_valid;
/* RELEASE反馈轮询周期；设为0可关闭阻塞式电机反馈查询。 */
extern volatile uint32_t g_debug_feedback_poll_period_ms;
extern volatile uint32_t g_debug_motor_command_pulses_per_rev;
extern volatile uint8_t g_debug_encoder_valid;
extern volatile uint8_t g_debug_position_valid;
extern volatile uint8_t g_debug_position_scale_valid;
extern volatile uint16_t g_debug_encoder_single_turn;
extern volatile float g_debug_encoder_single_turn_deg;
extern volatile int64_t g_debug_motor_position_raw;
extern volatile float g_debug_motor_position_deg;
extern volatile int32_t g_debug_hand_position_delta_pulse;
extern volatile uint32_t g_debug_feedback_update_count;
extern volatile uint32_t g_debug_feedback_error_count;

/*
 * Keil Watch 倾角-电机位置查表标定：
 * 1. 保持g_debug_angle_map_enable=0，此时只命令水平零点；
 * 2. 依次填写g_debug_angle_map中每个倾角的实测相对脉冲；
 * 3. 每个表项标定后将valid置1；
 * 4. 零度表项必须保持{0.0f, 0, 1U}；
 * 5. 倾角必须严格递增，脉冲必须整体严格递增或严格递减；
 * 6. 设置相对水平零点的安全脉冲行程；
 * 7. 将g_debug_angle_map_enable置1，使查表插值生效。
 *
 * 查表值已经包含传动件、传动比、安装方向和机构非线性。
 * 控制代码不再使用机械尺寸公式，也不会在查表失败时回退到公式。
 *
 * 正式标定时令g_debug_mode=BALANCE_DEBUG_MODE_MANUAL_PULSE，
 * 修改g_debug_manual_delta_pulse让使能电机主动到位并测量实际倾角；
 * 整张表有效后令g_debug_mode=BALANCE_DEBUG_MODE_MANUAL_ANGLE，
 * 修改g_debug_manual_angle_deg验证查表插值结果。
 */
extern volatile uint8_t g_debug_angle_map_enable;
extern volatile uint8_t g_debug_angle_map_valid;
extern volatile int32_t g_debug_motor_min_delta_pulse;
extern volatile int32_t g_debug_motor_max_delta_pulse;
extern volatile float g_debug_max_position_error_px;
extern volatile int32_t g_debug_manual_delta_pulse;
extern volatile float g_debug_manual_angle_deg;
extern volatile BalanceAngleMapPoint_t
    g_debug_angle_map[BALANCE_ANGLE_MAP_SIZE];

/*
 * 近目标慢积分参数（均可在Keil Watch中修改）：
 * - 只有位置误差和速度同时进入窗口时才积分；
 * - 输出单位是deg，直接叠加到PD目标倾角；
 * - reset_command写1可清除已经学习的平衡倾角，处理后自动恢复0。
 */
extern volatile uint8_t g_debug_angle_trim_enable;
extern volatile uint8_t g_debug_angle_trim_reset_command;
extern volatile float g_debug_position_ki;
extern volatile float g_debug_integral_position_window_px;
extern volatile float g_debug_integral_velocity_window_px_s;
extern volatile float g_debug_angle_trim_limit_deg;
extern volatile float g_debug_angle_trim_deg;
extern volatile uint8_t g_debug_angle_trim_active;
extern volatile uint8_t g_debug_angle_trim_param_valid;

/*
 * “稳定到达”判定：位置误差、速度同时进入容差并持续hold_ms才置1。
 * 进入STOP/调试模式、切换目标或视觉采样时间异常时会立即清零。
 */
extern volatile float g_debug_stable_position_tolerance_px;
extern volatile float g_debug_stable_velocity_tolerance_px_s;
extern volatile uint32_t g_debug_stable_hold_ms;
extern volatile uint8_t g_debug_stable_param_valid;
extern volatile uint8_t g_debug_ball_stable;
extern volatile uint32_t g_debug_stable_start_tick;
extern volatile uint32_t g_debug_stable_elapsed_ms;

/* 只读观测量，由倾角查表插值函数实时更新。 */
extern volatile float g_debug_table_delta_pulse;
extern volatile uint8_t g_debug_table_lookup_valid;
extern volatile int32_t g_debug_target_delta_pulse;
extern volatile uint8_t g_debug_angle_map_segment;

#define BALANCE_DEBUG_ZERO_CMD_NONE          0U
#define BALANCE_DEBUG_ZERO_CMD_RELEASE       1U /* 兼容旧Watch操作 */
#define BALANCE_DEBUG_ZERO_CMD_CAPTURE_SAVE  2U
#define BALANCE_DEBUG_ZERO_CMD_EXIT_NO_SAVE  3U

#define BALANCE_DEBUG_ZERO_IDLE          0U
#define BALANCE_DEBUG_ZERO_RELEASED      1U
#define BALANCE_DEBUG_ZERO_SAVED         2U
#define BALANCE_DEBUG_ZERO_BAD_COMMAND   3U
#define BALANCE_DEBUG_ZERO_EXITED        4U

void Balance_Init(void);
/* 非阻塞启动状态机：主任务周期调用，1=回零及零位等待完成。 */
uint8_t Balance_MotorStartupAndHome(void);
void Balance_SetState(BalanceState_e new_state);
/* 保存任意目标像素并立即进入任意位置保持；1=保存成功，0=参数无效。 */
uint8_t Balance_SetArbitraryPosition(float position_px);
void Balance_SetMoveDirection(int8_t direction);
void Balance_Run(float pos_x_raw, uint32_t sample_tick);

#ifdef __cplusplus
}
#endif

#endif
