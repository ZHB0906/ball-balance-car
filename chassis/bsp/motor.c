/**
 * @file    motor.c
 * @brief   电机驱动与底盘运动控制实现
 * @note    电机 C/D 使用 TIMG8 PWM 驱动，CIN1/2 和 DIN1/2 控制方向
 *          控制模式：IMU 转向闭环 / 灰度循迹 / 纯速度控制
 */
#include "ti_msp_dl_config.h"
#include "motor.h"
#include "encoder.h"
#include "Gray.h"

motor_t motor;  // 全局底盘状态
volatile int gray_error = 0;  // 灰度传感器误差（供 Gray_control_Double 使用）

/*===========================================================================
 * 软启动 & 防后撤参数
 *===========================================================================*/
#define SOFT_RAMP_STEP       65.0f   // 软启动每周期加速步长（脉冲/50ms）— 快速启动
#define SOFT_RAMP_BASE_RATIO  0.35f  // 启动基础速度比率（低起跳，靠大步长提速）
#define TURN_MIN_SPEED        5.0f   // 转弯时单轮最低速度（防后撤）

/**
 * @brief PID 参数全局配置（Watch 窗口可直接修改，实时生效）
 * @note  左右轮共用同一套参数，修改后下次 pid_calc 即生效
 */
pid_config_t pid_cfg = {
    /* 转向 PID */
    .turn_kp = 0.46f, .turn_ki = 0.0f, .turn_kd = 0.0f,
    .turn_out_min = -500.0f, .turn_out_max = 500.0f,

    /* 灰度循迹 PID（低P消直道摆 + 宽限幅保过弯） */
    .gray_kp = 1.21f, .gray_ki = 0.0f, .gray_kd = 0.87f,
    .gray_out_min = -185.0f, .gray_out_max = 185.0f,

    /* 速度环 PID（提速 + 禁止反转防后撤） */
    .speed_kp = 2.8f, .speed_ki = 0.5f, .speed_kd = 0.01f,
    .speed_out_min = 0.0f, .speed_out_max = 750.0f,

    /* 速度环互补滤波 */
    .speed_meas_alpha  = 0.7f,
    .speed_deriv_alpha = 0.85f,

    /* 积分分离阈值 */
    .integral_sep_threshold = 25.0f,
};

/**
 * @brief  电机 PID 参数初始化
 * @note   三个 PID 环：转向 P(0.46) / 灰度 PD(2, 0.5) / 速度 PI(10, 0.2)
 *         里程计一圈脉冲数需根据实际赛道实测校准
 */

 
void pid_motor_init(void)
{
    /* --- 左后轮 PID --- */
    pid_init(&motor.chassis_left_behind.turn_pid,
             pid_cfg.turn_kp, pid_cfg.turn_ki, pid_cfg.turn_kd,
             pid_cfg.turn_out_min, pid_cfg.turn_out_max);
    pid_init(&motor.chassis_left_behind.gray_pid,
             pid_cfg.gray_kp, pid_cfg.gray_ki, pid_cfg.gray_kd,
             pid_cfg.gray_out_min, pid_cfg.gray_out_max);
    pid_init(&motor.chassis_left_behind.speed_pid,
             pid_cfg.speed_kp, pid_cfg.speed_ki, pid_cfg.speed_kd,
             pid_cfg.speed_out_min, pid_cfg.speed_out_max);

    /* 速度环互补滤波 + 积分分离 */
    motor.chassis_left_behind.speed_pid.meas_alpha  = pid_cfg.speed_meas_alpha;
    motor.chassis_left_behind.speed_pid.deriv_alpha = pid_cfg.speed_deriv_alpha;
    motor.chassis_left_behind.speed_pid.integral_sep_threshold = pid_cfg.integral_sep_threshold;

    /* --- 右后轮 PID --- */
    pid_init(&motor.chassis_right_behind.turn_pid,
             pid_cfg.turn_kp, pid_cfg.turn_ki, pid_cfg.turn_kd,
             pid_cfg.turn_out_min, pid_cfg.turn_out_max);
    pid_init(&motor.chassis_right_behind.gray_pid,
             pid_cfg.gray_kp, pid_cfg.gray_ki, pid_cfg.gray_kd,
             pid_cfg.gray_out_min, pid_cfg.gray_out_max);
    pid_init(&motor.chassis_right_behind.speed_pid,
             pid_cfg.speed_kp, pid_cfg.speed_ki, pid_cfg.speed_kd,
             pid_cfg.speed_out_min, pid_cfg.speed_out_max);

    /* 速度环互补滤波 + 积分分离 */
    motor.chassis_right_behind.speed_pid.meas_alpha  = pid_cfg.speed_meas_alpha;
    motor.chassis_right_behind.speed_pid.deriv_alpha = pid_cfg.speed_deriv_alpha;
    motor.chassis_right_behind.speed_pid.integral_sep_threshold = pid_cfg.integral_sep_threshold;

    motor.imu_offset_yaw = 0;
    motor.current_laps = 0;
    motor.start_yaw = 0;
    
    // 里程计初始化
    motor.total_distance = 0;
    // 实测：4000脉冲走了40cm，一圈400cm ≈ 40000脉冲
    motor.one_lap_distance = 40000; // 一圈的脉冲数（根据实测校准）

    // 软启动斜坡初始化
    motor.ramp_speed_left  = 0.0f;
    motor.ramp_speed_right = 0.0f;
}

/**
 * @brief  校准 IMU 偏航零点（已废弃，保留空函数体供兼容）
 */
void IMU_Reset(void)
{
}

/**
 * @brief  重置圈数与里程计（起跑/重新出发时调用）
 */
void Reset_Laps(void)
{
    motor.current_laps = 0;
    motor.total_distance = 0;
}

/**
 * @brief  根据编码器脉冲累积更新圈数
 * @return 当前已完成圈数
 * @note   仅在两轮均前进（正脉冲）时累积，防止倒退/打滑误计
 */
uint8_t Update_Laps(void)
{
    // 使用编码器里程计计算圈数
    // total_distance直接累积编码器脉冲数
    
    // ref_speed是定时器周期内的编码器增量（单位：脉冲）
    int32_t left_pulses = motor.chassis_left_behind.ref_speed;
    int32_t right_pulses = motor.chassis_right_behind.ref_speed;
    
    // 只有两轮都向前（正脉冲）时才累积距离
    // 避免倒退或打滑导致的错误累积
    if (left_pulses > 0 && right_pulses > 0)
    {
        // 取两轮平均值作为距离增量（单位：脉冲）
        int32_t avg_pulses = (left_pulses + right_pulses) / 2;
        
        // 直接累积脉冲数
        motor.total_distance += avg_pulses;
    }
    
    // 检查是否完成一圈（one_lap_distance为实测值）
    while (motor.total_distance >= motor.one_lap_distance)
    {
        motor.current_laps++;
        motor.total_distance -= motor.one_lap_distance;
    }
    
    return motor.current_laps;
}

/**
 * @brief  整数绝对值（避免使用标准库以节省 flash）
 */
int abs_int(int a)
{
    int last = 0;
    if (a>=0) 
    {
        last=a;
    }
    else
    {
        last=-a;
    }
    return last;
}

/**
 * @brief  浮点数绝对值
 */
float abs_float(float a)
{
    float last = 0.0f;
    if (a>=0) 
    {
        last=a;
    }
    else
    {
        last=-a;
    }
    return last;
}

/**
 * @brief  设置两路电机 PWM 占空比与方向
 * @param  pwm1 左后轮 PWM：正=前进，负=后退
 * @param  pwm2 右后轮 PWM：正=前进，负=后退
 * @note   因实际硬件接线左右反了，内部交换 PWM 通道：
 *         pwm1 → C1/BIN 通道（物理左轮），pwm2 → C0/AIN 通道（物理右轮）
 */
void Motor_PWM(int pwm1, int pwm2)
{
    /* pwm1 → 物理左轮（C1 通道 + AIN 方向脚） */
    if (pwm1 > 0)
    {
        DL_TimerG_setCaptureCompareValue(PWM_MOTOR1_INST, pwm1, GPIO_PWM_MOTOR1_C1_IDX);
        DL_GPIO_clearPins(MOTOR_GPIO_AIN1_PORT, MOTOR_GPIO_AIN1_PIN);
        DL_GPIO_setPins(MOTOR_GPIO_AIN2_PORT, MOTOR_GPIO_AIN2_PIN);
    }
    else
    {
        int pwm_abs = abs_int(pwm1);
        DL_TimerG_setCaptureCompareValue(PWM_MOTOR1_INST, pwm_abs, GPIO_PWM_MOTOR1_C1_IDX);
        DL_GPIO_setPins(MOTOR_GPIO_AIN1_PORT, MOTOR_GPIO_AIN1_PIN);
        DL_GPIO_clearPins(MOTOR_GPIO_AIN2_PORT, MOTOR_GPIO_AIN2_PIN);
    }

    /* pwm2 → 物理右轮（C0 通道 + BIN 方向脚） */
    if (pwm2 > 0)
    {
        DL_TimerG_setCaptureCompareValue(PWM_MOTOR1_INST, pwm2, GPIO_PWM_MOTOR1_C0_IDX);
        DL_GPIO_clearPins(MOTOR_GPIO_BIN1_PORT, MOTOR_GPIO_BIN1_PIN);
        DL_GPIO_setPins(MOTOR_GPIO_BIN2_PORT, MOTOR_GPIO_BIN2_PIN);
    }
    else
    {
        int pwm_abs = abs_int(pwm2);
        DL_TimerG_setCaptureCompareValue(PWM_MOTOR1_INST, pwm_abs, GPIO_PWM_MOTOR1_C0_IDX);
        DL_GPIO_setPins(MOTOR_GPIO_BIN1_PORT, MOTOR_GPIO_BIN1_PIN);
        DL_GPIO_clearPins(MOTOR_GPIO_BIN2_PORT, MOTOR_GPIO_BIN2_PIN);
    }
}

/**
 * @brief  IMU 偏航角归一化到 [-180, 180] 范围
 * @note   使用 while 循环处理任意角度值（包括多圈累积）
 */
float IMU_Pastzero(float yaw)
{
    while (yaw > 180.0f)
    {
        yaw -= 360.0f;
    }
    while (yaw < -180.0f)
    {
        yaw += 360.0f;
    }
    return yaw;
}

/**
 * @brief  IMU 转向闭环 + 速度闭环（双轮差速控制）
 * @param  speed_1    左轮基础速度
 * @param  speed_2    右轮基础速度
 * @param  Target_yaw 目标偏航角（度）
 * @note   先通过 IMU 转向 PID 修正目标速度，再通过速度 PID 输出 PWM
 *         左右轮转向修正量相反，实现差速转向
 */
void IMU_control_Double(float speed_1, float speed_2, float Target_yaw)
{
        /* === 软启动斜坡：快速逼近目标速度，防止弹射起步 === */
        float step = SOFT_RAMP_STEP;
        float base_left  = speed_1 * SOFT_RAMP_BASE_RATIO;
        float base_right = speed_2 * SOFT_RAMP_BASE_RATIO;

        /* 低于基础速度 → 直接跳到基础速度（不为0起步） */
        if (motor.ramp_speed_left  < base_left)  motor.ramp_speed_left  = base_left;
        if (motor.ramp_speed_right < base_right) motor.ramp_speed_right = base_right;

        /* 左轮斜坡 */
        if (motor.ramp_speed_left < speed_1) {
            motor.ramp_speed_left += step;
            if (motor.ramp_speed_left > speed_1) motor.ramp_speed_left = speed_1;
        } else if (motor.ramp_speed_left > speed_1) {
            motor.ramp_speed_left -= step;
            if (motor.ramp_speed_left < speed_1) motor.ramp_speed_left = speed_1;
        }

        /* 右轮斜坡 */
        if (motor.ramp_speed_right < speed_2) {
            motor.ramp_speed_right += step;
            if (motor.ramp_speed_right > speed_2) motor.ramp_speed_right = speed_2;
        } else if (motor.ramp_speed_right > speed_2) {
            motor.ramp_speed_right -= step;
            if (motor.ramp_speed_right < speed_2) motor.ramp_speed_right = speed_2;
        }

        motor.chassis_left_behind.target_speed  = motor.ramp_speed_left;
        motor.chassis_right_behind.target_speed = motor.ramp_speed_right;
        motor.target_yaw=Target_yaw;

        motor.target_yaw = IMU_Pastzero(motor.target_yaw);

        /* 使用校准后的偏航角（减去零偏）作为反馈，并归一化 */
        float calibrated_yaw = motor.IMU_data->yaw - motor.imu_offset_yaw;
        calibrated_yaw = IMU_Pastzero(calibrated_yaw);

        /* 转向误差：target - actual
         * target_yaw > 0 表示需左转，正值 → 左轮减速/右轮加速 → 左转 */
        float yaw_error = motor.target_yaw - calibrated_yaw;
        /* measure=yaw_error, target=0：将误差作为测量值传入，使测量值微分正常工作 */
        motor.chassis_left_behind.turn_speed  =  pid_calc(&motor.chassis_left_behind.turn_pid, yaw_error, 0);
        motor.chassis_right_behind.turn_speed = -pid_calc(&motor.chassis_right_behind.turn_pid, yaw_error, 0);
        motor.chassis_left_behind.target_speed += motor.chassis_left_behind.turn_speed;
        motor.chassis_left_behind.turn_speed = 0;

        motor.chassis_right_behind.target_speed += motor.chassis_right_behind.turn_speed;
        motor.chassis_right_behind.turn_speed = 0;

        /* === 转弯防后撤：单轮速度不低于 TURN_MIN_SPEED === */
        if (motor.chassis_left_behind.target_speed < TURN_MIN_SPEED)
            motor.chassis_left_behind.target_speed = TURN_MIN_SPEED;
        if (motor.chassis_right_behind.target_speed < TURN_MIN_SPEED)
            motor.chassis_right_behind.target_speed = TURN_MIN_SPEED;

        motor.chassis_left_behind.pid_output = pid_calc_speed(&motor.chassis_left_behind.speed_pid, motor.chassis_left_behind.ref_speed, motor.chassis_left_behind.target_speed);

        /* JGB520电机反向安装：右轮需取反才能与左轮同向 */
        motor.chassis_right_behind.pid_output = -pid_calc_speed(&motor.chassis_right_behind.speed_pid, motor.chassis_right_behind.ref_speed, motor.chassis_right_behind.target_speed);

        Motor_PWM(motor.chassis_left_behind.pid_output, motor.chassis_right_behind.pid_output);
}

/**
 * @brief  纯速度闭环控制（无转向修正）
 * @param  speed_1 左轮目标速度
 * @param  speed_2 右轮目标速度
 */
void Motor_control_Singular(float speed_1, float speed_2)
{
        /* === 软启动斜坡 === */
        float step = SOFT_RAMP_STEP;
        float base_left  = speed_1 * SOFT_RAMP_BASE_RATIO;
        float base_right = speed_2 * SOFT_RAMP_BASE_RATIO;

        /* 低于基础速度 → 直接跳到基础速度（不为0起步） */
        if (motor.ramp_speed_left  < base_left)  motor.ramp_speed_left  = base_left;
        if (motor.ramp_speed_right < base_right) motor.ramp_speed_right = base_right;

        if (motor.ramp_speed_left < speed_1) {
            motor.ramp_speed_left += step;
            if (motor.ramp_speed_left > speed_1) motor.ramp_speed_left = speed_1;
        } else if (motor.ramp_speed_left > speed_1) {
            motor.ramp_speed_left -= step;
            if (motor.ramp_speed_left < speed_1) motor.ramp_speed_left = speed_1;
        }

        if (motor.ramp_speed_right < speed_2) {
            motor.ramp_speed_right += step;
            if (motor.ramp_speed_right > speed_2) motor.ramp_speed_right = speed_2;
        } else if (motor.ramp_speed_right > speed_2) {
            motor.ramp_speed_right -= step;
            if (motor.ramp_speed_right < speed_2) motor.ramp_speed_right = speed_2;
        }

        motor.chassis_left_behind.target_speed  = motor.ramp_speed_left;
        motor.chassis_right_behind.target_speed = motor.ramp_speed_right;

        motor.chassis_left_behind.pid_output=pid_calc_speed(&motor.chassis_left_behind.speed_pid,motor.chassis_left_behind.ref_speed , motor.chassis_left_behind.target_speed);
        motor.chassis_right_behind.pid_output=-pid_calc_speed(&motor.chassis_right_behind.speed_pid,motor.chassis_right_behind.ref_speed , motor.chassis_right_behind.target_speed);
        Motor_PWM(motor.chassis_left_behind.pid_output, motor.chassis_right_behind.pid_output);
}

/**
 * @brief  计算灰度传感器位置误差（加权平均法）
 * @note   传感器映射（State 位 0-7）：Gray1~Gray8
 *         位置权重：Gray1=-8, Gray2=-6, Gray3=-3, Gray4=-1,
 *                   Gray5=+1, Gray6=+3, Gray7=+6, Gray8=+8
 *         正值表示线偏右，需要右转修正
 * @return 误差值（已缩放 100 倍以保留精度）
 */
int Calculate_Gray_Error(void)
{
    int error_sum = 0;
    int count = 0;

    /* 传感器位置权重表：Gray1 到 Gray8 对应 State 位 0-7（适中权重，灵敏但不暴躁） */
    static const int8_t pos_weight[8] = {-20, -10, -4, -1, 1, 4, 10, 20};

    for (int i = 0; i < 8; i++) {
        if (State & (1u << i)) {
            error_sum += pos_weight[i];
            count++;
        }
    }

    if (count > 0) {
        gray_error = error_sum * 10 / count;  /* 加权平均 ×10 保留精度，避免 PID P项饱和 */
    } else {
        /* 全线离线时保持上次误差值不变，靠历史 gray_error 推测方向 */
    }

    return gray_error;
}

/**
 * @brief  灰度传感器循迹控制
 * @param  speed_1   左轮基础速度
 * @param  speed_2   右轮基础速度
 * @param  Direction 循迹方向（保留参数）
 * @note   当所有传感器离线(State==0)时，靠历史 gray_error 推测方向；
 *         传感器在线时，通过灰度 PID 计算转向修正量
 *
 *         
 */
void Gray_control_Double(float speed_1, float speed_2, int Direction)
{
        Sensor_GetState();

        /* === 软启动斜坡 === */
        float step = SOFT_RAMP_STEP;
        float base_left  = speed_1 * SOFT_RAMP_BASE_RATIO;
        float base_right = speed_2 * SOFT_RAMP_BASE_RATIO;

        /* 低于基础速度 → 直接跳到基础速度（不为0起步） */
        if (motor.ramp_speed_left  < base_left)  motor.ramp_speed_left  = base_left;
        if (motor.ramp_speed_right < base_right) motor.ramp_speed_right = base_right;

        if (motor.ramp_speed_left < speed_1) {
            motor.ramp_speed_left += step;
            if (motor.ramp_speed_left > speed_1) motor.ramp_speed_left = speed_1;
        } else if (motor.ramp_speed_left > speed_1) {
            motor.ramp_speed_left -= step;
            if (motor.ramp_speed_left < speed_1) motor.ramp_speed_left = speed_1;
        }

        if (motor.ramp_speed_right < speed_2) {
            motor.ramp_speed_right += step;
            if (motor.ramp_speed_right > speed_2) motor.ramp_speed_right = speed_2;
        } else if (motor.ramp_speed_right > speed_2) {
            motor.ramp_speed_right -= step;
            if (motor.ramp_speed_right < speed_2) motor.ramp_speed_right = speed_2;
        }

        /* 取两轮斜坡均值作为循迹基准速度（控制直道速度） */
        float ramp_speed = (motor.ramp_speed_left + motor.ramp_speed_right) * 0.5f;

        /* 动态最小速度：基于ramp，加速阶段内侧也能降速 */
        float min_speed = ramp_speed * 0.65f;
        if (min_speed < 5.0f) min_speed = 5.0f;

        if(State == 0)
        {
            int turn_direction = (gray_error > 0) ? (int)(ramp_speed * 0.5f) : ((gray_error < 0) ? -(int)(ramp_speed * 0.5f) : 0);
            
            motor.chassis_left_behind.target_speed = ramp_speed - turn_direction;
            motor.chassis_right_behind.target_speed = ramp_speed + turn_direction;
            
            if(motor.chassis_left_behind.target_speed < min_speed) motor.chassis_left_behind.target_speed = min_speed;
            if(motor.chassis_right_behind.target_speed < min_speed) motor.chassis_right_behind.target_speed = min_speed;

            motor.chassis_left_behind.pid_output=pid_calc_speed(&motor.chassis_left_behind.speed_pid,motor.chassis_left_behind.ref_speed , motor.chassis_left_behind.target_speed);
            motor.chassis_right_behind.pid_output=-pid_calc_speed(&motor.chassis_right_behind.speed_pid,motor.chassis_right_behind.ref_speed , motor.chassis_right_behind.target_speed);
            Motor_PWM(motor.chassis_left_behind.pid_output, motor.chassis_right_behind.pid_output);
            return;
        }

        int error = Calculate_Gray_Error();

        motor.chassis_left_behind.target_speed  = ramp_speed;
        motor.chassis_right_behind.target_speed = ramp_speed;

        /* measure=error, target=0：避免测量值微分的 D 项因 measure 恒为 0 而失效 */
        float turn = -pid_calc(&motor.chassis_left_behind.gray_pid, error, 0);
        
        motor.chassis_left_behind.target_speed -= turn;
        motor.chassis_right_behind.target_speed += turn;

        if(motor.chassis_left_behind.target_speed < min_speed) motor.chassis_left_behind.target_speed = min_speed;
        if(motor.chassis_right_behind.target_speed < min_speed) motor.chassis_right_behind.target_speed = min_speed;

        motor.chassis_left_behind.pid_output=pid_calc_speed(&motor.chassis_left_behind.speed_pid,motor.chassis_left_behind.ref_speed , motor.chassis_left_behind.target_speed);
        motor.chassis_right_behind.pid_output=-pid_calc_speed(&motor.chassis_right_behind.speed_pid,motor.chassis_right_behind.ref_speed , motor.chassis_right_behind.target_speed);
        Motor_PWM(motor.chassis_left_behind.pid_output, motor.chassis_right_behind.pid_output);

}
