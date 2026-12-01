/**
 * @file main_task.c
 * @brief System main task and vision data dispatch
 *
 * @details Main workflow:
 *
 * 1. Power-on init
 *    - Set robot and balance state to STOP
 *    - Set default ball position to the calibrated ROI-relative center
 *    - Balance_Init() inits control params and runtime vars
 *    - Balance_MotorStartupAndHome() advances closed-loop homing without blocking
 *
 * 2. Main loop (nominal 10ms)
 *    - Read the latest K230 packet parsed by the dedicated vision task
 *    - Switch to BALANCE_STOP if vision timeout >200ms
 *    - Switch to BALANCE_KEEP_CENTER on valid ball X
 *    - Sync upper state to BalanceCtrl
 *    - Call Balance_Run() for ball position control and motor cmd
 *
 * 3. Current feature scope
 *    - VISION_BALL_XY enters "keep center" mode
 *    - BALANCE_MOVE_5CM and BALANCE_KEEP_ARBITRARY are defined
 *      in the control layer and now accessible via buttons
 *    - VISION_SAFE_ANGLE and unknown modes treated as STOP
 *
 * Control data chain:
 * K230 pixel coords -> g_robot_cmd -> Balance_Run()
 * -> target pipe angle -> lead screw motor absolute position
 */

#include "main_task.h"
#include "chassis.h"
#include "vision.h"
#include "servo.h"
#include "pid_control.h"
#include "gpio.h"
#include "task.h"
#include <math.h>

#define MAIN_TASK_PERIOD_MS          10U  /* main control task period */
#define MOVE_5CM_TOTAL_LIMIT_MS      60000U
#define MOVE_5CM_ERROR_LIMIT_RATIO   0.2f /* 1 cm / 5 cm */
#define BUTTON_REQUEST_TIMEOUT_MS    60000U

/*
 * Global robot command -- written by vision dispatch, read by Balance_Run
 *   mode          = chassis motion mode (unused)
 *   pos_x/pos_y   = ball pixel coords, pos_x feeds Balance_Run
 *   grip_action   = gripper action (reserved)
 *   balance_state = balance state machine -> Balance_SetState / Balance_Run
 */
RobotCmd_t g_robot_cmd =
{
    .mode = ROBOT_STOP,
    .pos_x = 0.0f,
    .pos_y = 0.0f,
    .grip_action = 0,
    .balance_state = BALANCE_STOP
};

/*
 * Button global variables -- Keil Watch observable
 * g_button_5cm_pressed:       PB10 falling-edge flag
 * g_button_arbitrary_pressed: PB11 falling-edge flag
 * g_button_vision_pressed:    PA12 falling-edge flag
 * g_button_*_raw:             real-time level (0=pressed, 1=released)
 * g_button_*_down:            debounced state (1=pressed, 0=released)
 */
volatile uint8_t g_button_5cm_pressed       = 0U;
volatile uint8_t g_button_arbitrary_pressed = 0U;
volatile uint8_t g_button_vision_pressed    = 0U;
volatile uint8_t g_button_5cm_raw           = 1U;
volatile uint8_t g_button_arbitrary_raw     = 1U;
volatile uint8_t g_button_vision_raw        = 1U;
volatile uint8_t g_button_5cm_down          = 0U;
volatile uint8_t g_button_arbitrary_down    = 0U;
volatile uint8_t g_button_vision_down       = 0U;

/* Vision control toggle: PA12 press flips, 1=enabled, 0=disabled. */
uint8_t g_vision_enable = 0U;

/* O -> +5 cm -> -5 cm -> hold scoring sequence and Watch diagnostics. */
uint8_t  g_move_5cm_auto_active    = 0U; /* 1 while travelling */
uint16_t g_move_5cm_toggle_counter = 0U; /* legacy Watch: elapsed / 10 ms */
volatile Move5cmPhase_e g_move_5cm_phase = MOVE_5CM_PHASE_IDLE;
volatile uint8_t g_move_5cm_sequence_complete = 0U;
volatile uint8_t g_move_5cm_sequence_timeout = 0U;
volatile uint8_t g_move_5cm_within_1cm = 0U;
volatile uint32_t g_move_5cm_sequence_elapsed_ms = 0U;
volatile float g_move_5cm_position_error_cm = 0.0f;
static uint32_t g_move_5cm_sequence_start_tick = 0U;

/* PB11最近一次捕获：valid=1表示按键瞬间的目标坐标已保存。 */
volatile uint8_t g_arbitrary_capture_valid = 0U;
volatile float g_arbitrary_capture_pos_px = VISION_POS_CENTER_PX;

/* Button request/state diagnostics -- intentionally global for Keil Watch. */
volatile uint32_t g_button_5cm_press_count = 0U;
volatile uint32_t g_button_arbitrary_press_count = 0U;
volatile uint32_t g_button_vision_press_count = 0U;
volatile uint8_t g_move_5cm_request_pending = 0U;
volatile uint8_t g_arbitrary_request_pending = 0U;
volatile uint8_t g_move_5cm_request_timeout = 0U;
volatile uint8_t g_arbitrary_request_timeout = 0U;
volatile uint32_t g_move_5cm_request_tick = 0U;
volatile uint32_t g_arbitrary_request_tick = 0U;
volatile uint32_t g_move_5cm_start_count = 0U;
volatile uint32_t g_arbitrary_capture_success_count = 0U;
volatile uint8_t g_move_5cm_abort_latched = 0U;
volatile uint8_t g_arbitrary_hold_active = 0U;
volatile uint8_t g_vision_data_valid = 0U;

/** @brief Cancel an unfinished scoring sequence after a safety STOP. */
static void MainTask_CancelMove5cmSequence(void)
{
    g_move_5cm_phase = MOVE_5CM_PHASE_IDLE;
    g_move_5cm_auto_active = 0U;
    g_move_5cm_toggle_counter = 0U;
    g_move_5cm_within_1cm = 0U;
    g_move_5cm_sequence_start_tick = 0U;
}

/** @brief Start the one-shot O -> +5 cm -> -5 cm sequence. */
static void MainTask_StartMove5cmSequence(uint32_t now)
{
    g_move_5cm_abort_latched = 0U;
    g_move_5cm_phase = MOVE_5CM_PHASE_TO_POSITIVE;
    g_move_5cm_sequence_complete = 0U;
    g_move_5cm_sequence_timeout = 0U;
    g_move_5cm_within_1cm = 0U;
    g_move_5cm_sequence_elapsed_ms = 0U;
    g_move_5cm_position_error_cm = 5.0f;
    g_move_5cm_sequence_start_tick = now;
    g_move_5cm_auto_active = 1U;
    g_move_5cm_toggle_counter = 0U;

    Balance_SetMoveDirection(1);
    g_robot_cmd.balance_state = BALANCE_MOVE_5CM;
}

/**
 * @brief Advance the one-shot sequence from feedback, without fixed delays.
 * @note +5 cm reverses as soon as it enters the +/-1 cm band. At -5 cm,
 *       the position/velocity hold test must also pass before completion.
 */
static void MainTask_UpdateMove5cmSequence(uint32_t now)
{
    float travel_px;
    float target_pos;
    float error_px;
    float tolerance_px;

    if (g_move_5cm_phase == MOVE_5CM_PHASE_IDLE)
    {
        return;
    }

    if (g_move_5cm_phase == MOVE_5CM_PHASE_TO_POSITIVE)
    {
        target_pos = g_balance_ctrl.pos_positive_5cm;
    }
    else
    {
        target_pos = g_balance_ctrl.pos_negative_5cm;
    }

    travel_px = fabsf(target_pos - g_balance_ctrl.pos_center);
    if ((travel_px < 1.0f) ||
        (target_pos < 0.0f) ||
        (target_pos >= (float)VISION_ROI_WIDTH_PX))
    {
        g_move_5cm_sequence_timeout = 1U;
        g_move_5cm_abort_latched = 1U;
        MainTask_CancelMove5cmSequence();
        g_robot_cmd.balance_state = BALANCE_STOP;
        return;
    }

    error_px = fabsf(g_balance_ctrl.current_pos_filtered - target_pos);
    tolerance_px = travel_px * MOVE_5CM_ERROR_LIMIT_RATIO;
    g_move_5cm_position_error_cm = error_px * 5.0f / travel_px;
    g_move_5cm_within_1cm = (error_px <= tolerance_px) ? 1U : 0U;

    /*
     * 已进入-5 cm保持阶段：
     * 继续保持控制，不再检查5秒总超时。
     * 稳定判定只决定任务是否完成，不决定是否停止控制。
     */
    if (g_move_5cm_phase == MOVE_5CM_PHASE_HOLD_NEGATIVE)
    {
        if (g_debug_ball_stable != 0U)
        {
            g_move_5cm_sequence_complete = 1U;
        }
        return;
    }

    /*
     * 一旦进入-5 cm的±1 cm范围，立即切换到保持阶段。
     * 必须放在5秒超时判断之前，确保"到达目标"优先于超时。
     */
    if ((g_move_5cm_phase == MOVE_5CM_PHASE_TO_NEGATIVE) &&
        (g_move_5cm_within_1cm != 0U))
    {
        g_move_5cm_phase = MOVE_5CM_PHASE_HOLD_NEGATIVE;
        g_move_5cm_auto_active = 0U;

        if (g_debug_ball_stable != 0U)
        {
            g_move_5cm_sequence_complete = 1U;
        }

        return;
    }

    /*
     * 5秒限制只约束尚未到达-5 cm保持范围的运动阶段。
     */
    g_move_5cm_sequence_elapsed_ms =
        (uint32_t)(now - g_move_5cm_sequence_start_tick);
    g_move_5cm_toggle_counter =
        (uint16_t)(g_move_5cm_sequence_elapsed_ms /
                   MAIN_TASK_PERIOD_MS);

    if (g_move_5cm_sequence_elapsed_ms > MOVE_5CM_TOTAL_LIMIT_MS)
    {
        g_move_5cm_sequence_timeout = 1U;
        g_move_5cm_abort_latched = 1U;
        MainTask_CancelMove5cmSequence();
        g_robot_cmd.balance_state = BALANCE_STOP;
        return;
    }

    /* 到达+5 cm后切换到-5 cm。 */
    if ((g_move_5cm_phase == MOVE_5CM_PHASE_TO_POSITIVE) &&
        (g_move_5cm_within_1cm != 0U))
    {
        g_move_5cm_phase = MOVE_5CM_PHASE_TO_NEGATIVE;
        Balance_SetMoveDirection(-1);
        return;
    }
}

/**
 * @brief Handle ball X coordinate from K230
 * @note  K230 sends non-negative pixel coords with ROI left=0, range 0~749
 */
static void MainTask_HandleBallXY(const VisionPacket_t *pkt)
{
    if (pkt == NULL) return;

    if (pkt->pos_x >= VISION_ROI_WIDTH_PX)
    {
        g_robot_cmd.mode = ROBOT_STOP;
        g_robot_cmd.balance_state = BALANCE_STOP;
        return;
    }

    /* Default: keep ball at the calibrated physical center O. */
    g_robot_cmd.mode = ROBOT_TRACK_BALL;
    g_robot_cmd.pos_x = (float)pkt->pos_x;
    g_robot_cmd.balance_state = BALANCE_KEEP_CENTER;
}

/** @brief Dispatch by vision mode */
static void MainTask_DispatchVisionPacket(const VisionPacket_t *pkt)
{
    if (pkt == NULL) return;

    switch (pkt->vision_mode)
    {
        case VISION_BALL_XY:
            MainTask_HandleBallXY(pkt);
            break;
        default:
            g_robot_cmd.mode = ROBOT_STOP;
            g_robot_cmd.balance_state = BALANCE_STOP;
            break;
    }
}

/** @brief System main task */
void main_task(void const * argument)
{
    VisionPacket_t pkt = {0};
    uint32_t balance_sample_tick = 0U;
    uint32_t now;
    uint8_t button_5cm_pressed;
    uint8_t button_arbitrary_pressed;
    uint8_t button_vision_pressed;
    uint8_t vision_timed_out;
    uint8_t vision_packet_available;
    uint8_t vision_ball_position_valid;
    float arbitrary_capture_pos;

    (void)argument;

    g_robot_cmd.mode = ROBOT_STOP;
    g_robot_cmd.balance_state = BALANCE_STOP;
    g_robot_cmd.pos_x = VISION_POS_CENTER_PX;

    /* Init control params; motor startup is advanced from the main loop. */
    Balance_Init();

    for (;;)
    {
        now = HAL_GetTick();
        balance_sample_tick = 0U;

        /* 原子取走独立按键任务产生的边沿事件，避免读写竞争和事件丢失。 */
        taskENTER_CRITICAL();
        button_5cm_pressed = g_button_5cm_pressed;
        button_arbitrary_pressed = g_button_arbitrary_pressed;
        button_vision_pressed = g_button_vision_pressed;
        g_button_5cm_pressed = 0U;
        g_button_arbitrary_pressed = 0U;
        g_button_vision_pressed = 0U;
        taskEXIT_CRITICAL();

        if (button_5cm_pressed != 0U)
        {
            g_button_5cm_press_count++;
        }
        if (button_arbitrary_pressed != 0U)
        {
            g_button_arbitrary_press_count++;
        }
        if (button_vision_pressed != 0U)
        {
            g_button_vision_press_count++;
        }

        /*
         * PA12 is the user's persistent enable command.  Vision loss may stop
         * the controller temporarily, but must not silently toggle this flag.
         */
        if (button_vision_pressed != 0U)
        {
            g_vision_enable = (g_vision_enable == 0U) ? 1U : 0U;
            if (g_vision_enable == 0U)
            {
                g_move_5cm_request_pending = 0U;
                g_arbitrary_request_pending = 0U;
                g_move_5cm_abort_latched = 0U;
                g_arbitrary_hold_active = 0U;
                g_arbitrary_capture_valid = 0U;
                g_move_5cm_request_timeout = 0U;
                g_arbitrary_request_timeout = 0U;
                g_robot_cmd.balance_state = BALANCE_STOP;
                MainTask_CancelMove5cmSequence();
            }
        }

        /*
         * PB10/PB11 are latched requests.  Both may start directly after
         * power-on and therefore enable vision automatically.  A request is
         * cleared only after it starts successfully or waits for one second.
         */
        if (button_5cm_pressed != 0U)
        {
            g_vision_enable = 1U;
            g_move_5cm_request_pending = 1U;
            g_move_5cm_request_timeout = 0U;
            g_move_5cm_request_tick = now;
            g_arbitrary_request_pending = 0U;
            g_move_5cm_abort_latched = 0U;
            g_arbitrary_hold_active = 0U;
            g_arbitrary_capture_valid = 0U;
            MainTask_CancelMove5cmSequence();
        }

        /* PB11 has priority if PB10 and PB11 are pressed together. */
        if (button_arbitrary_pressed != 0U)
        {
            g_vision_enable = 1U;
            g_arbitrary_request_pending = 1U;
            g_arbitrary_request_timeout = 0U;
            g_arbitrary_request_tick = now;
            g_move_5cm_request_pending = 0U;
            g_move_5cm_abort_latched = 0U;
            g_arbitrary_hold_active = 0U;
            g_arbitrary_capture_valid = 0U;
            MainTask_CancelMove5cmSequence();
        }

        /*
         * 每个主循环只读取一次视觉超时状态和最新数据包，确保本周期的
         * 按键处理、状态分发和Balance_Run使用同一份视觉快照。
         */
        vision_timed_out = Vision_IsTimeout();
        vision_packet_available = 0U;
        vision_ball_position_valid = 0U;

        if ((g_vision_enable != 0U) &&
            (vision_timed_out == 0U) &&
            (Vision_GetLatestPacket(&pkt) != 0U))
        {
            vision_packet_available = 1U;
            if ((pkt.vision_mode == VISION_BALL_XY) &&
                (pkt.pos_x < VISION_ROI_WIDTH_PX))
            {
                vision_ball_position_valid = 1U;
            }
        }
        g_vision_data_valid = vision_ball_position_valid;

        /*
         * PB11优先：请求会等待有效视觉帧，而不是只尝试按键所在的
         * 一个10 ms主循环。保存时优先使用与最新帧严格对应的滤波值。
         * 只有滤波位置确实对应当前最新视觉帧时才使用滤波值；否则使用
         * 本周期刚取得的pkt.pos_x，避免保存上一帧甚至初始化中心值。
         */
        if (g_arbitrary_request_pending != 0U)
        {
            if (vision_ball_position_valid != 0U)
            {
                arbitrary_capture_pos = (float)pkt.pos_x;
                if ((g_balance_ctrl.last_sample_tick != 0U) &&
                    (g_balance_ctrl.last_sample_tick == pkt.last_update_tick) &&
                    (g_balance_ctrl.current_pos_filtered >= 0.0f) &&
                    (g_balance_ctrl.current_pos_filtered <
                     (float)VISION_ROI_WIDTH_PX))
                {
                    arbitrary_capture_pos =
                        g_balance_ctrl.current_pos_filtered;
                }

                MainTask_CancelMove5cmSequence();
                if (Balance_SetArbitraryPosition(arbitrary_capture_pos) != 0U)
                {
                    g_arbitrary_capture_pos_px = arbitrary_capture_pos;
                    g_arbitrary_capture_valid = 1U;
                    g_arbitrary_hold_active = 1U;
                    g_arbitrary_request_pending = 0U;
                    g_arbitrary_capture_success_count++;
                    g_robot_cmd.pos_x = (float)pkt.pos_x;
                    g_robot_cmd.balance_state = BALANCE_KEEP_ARBITRARY;
                }
            }
            else if ((uint32_t)(now - g_arbitrary_request_tick) >=
                     BUTTON_REQUEST_TIMEOUT_MS)
            {
                g_arbitrary_request_pending = 0U;
                g_arbitrary_request_timeout = 1U;
            }
        }

        /* PB10独立启动：等待视觉就绪后执行O -> +5cm -> -5cm。 */
        else if (g_move_5cm_request_pending != 0U)
        {
            if (vision_ball_position_valid != 0U)
            {
                g_arbitrary_hold_active = 0U;
                g_arbitrary_capture_valid = 0U;
                g_move_5cm_request_pending = 0U;
                g_move_5cm_start_count++;
                MainTask_StartMove5cmSequence(now);
            }
            else if ((uint32_t)(now - g_move_5cm_request_tick) >=
                     BUTTON_REQUEST_TIMEOUT_MS)
            {
                g_move_5cm_request_pending = 0U;
                g_move_5cm_request_timeout = 1U;
            }
        }

        /*
         * Actual running permission is user-enable AND valid ball data.
         * A PB11 target survives a temporary vision STOP.  An active PB10
         * travel is cancelled because resuming blind motion is unsafe.
         */
        if ((g_vision_enable == 0U) ||
            (vision_timed_out != 0U) ||
            (vision_packet_available == 0U) ||
            (vision_ball_position_valid == 0U))
        {
            if (g_move_5cm_phase != MOVE_5CM_PHASE_IDLE)
            {
                g_move_5cm_sequence_timeout = 1U;
                g_move_5cm_abort_latched = 1U;
                MainTask_CancelMove5cmSequence();
            }
            g_robot_cmd.mode = ROBOT_STOP;
            g_robot_cmd.balance_state = BALANCE_STOP;
            g_robot_cmd.pos_x = VISION_POS_CENTER_PX;
        }
        else
        {
            balance_sample_tick = pkt.last_update_tick;
            g_robot_cmd.pos_x = (float)pkt.pos_x;

            if (g_move_5cm_abort_latched != 0U)
            {
                g_robot_cmd.mode = ROBOT_STOP;
                g_robot_cmd.balance_state = BALANCE_STOP;
            }
            else if (g_move_5cm_phase != MOVE_5CM_PHASE_IDLE)
            {
                g_robot_cmd.mode = ROBOT_STOP;
                g_robot_cmd.balance_state = BALANCE_MOVE_5CM;
            }
            else if (g_arbitrary_hold_active != 0U)
            {
                g_robot_cmd.mode = ROBOT_TRACK_BALL;
                g_robot_cmd.balance_state = BALANCE_KEEP_ARBITRARY;
            }
            else
            {
                MainTask_DispatchVisionPacket(&pkt);
            }
        }

        /* Reset controller on state change */
        if (g_balance_ctrl.state != g_robot_cmd.balance_state)
        {
            Balance_SetState(g_robot_cmd.balance_state);
        }

        /*
         * sample_tick uses vision frame receive time, not main task time.
         * Same frame read multiple times only computes ball velocity once.
         */
        Balance_Run(g_robot_cmd.pos_x, balance_sample_tick);

        /* Evaluate arrival after Balance_Run has consumed the newest frame. */
        if ((g_robot_cmd.balance_state == BALANCE_MOVE_5CM) &&
            (vision_ball_position_valid != 0U))
        {
            MainTask_UpdateMove5cmSequence(now);
        }

        /*
         * Non-blocking motor startup/homing state machine. RELEASE is handled
         * above by Balance_Run(), so it can interrupt startup immediately.
         */
        (void)Balance_MotorStartupAndHome();

        osDelay(MAIN_TASK_PERIOD_MS);
    }
}
