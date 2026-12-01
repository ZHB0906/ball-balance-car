/**
 * @file    pid.c
 * @brief   PID 控制器实现（参考标准位置式 PID，增加积分分离 + Ki=0 保护）
 * @note    微分项对测量值微分，避免设定值突变冲击
 *          dt 默认 1.0 与旧版参数兼容；设为实际控制周期（如 0.005）可获得真实 dt 缩放
 */
#include "ti_msp_dl_config.h"
#include "pid.h"

/**
 * @brief  PID 结构体初始化
 * @param  pid      PID 数据指针
 * @param  kp       比例系数
 * @param  ki       积分系数
 * @param  kd       微分系数
 * @param  out_min  输出下限
 * @param  out_max  输出上限
 * @note   integral_limit 自动设为 out_max * 0.8，integral_sep_threshold 默认 20
 */
void pid_init(pid_data_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    if (pid == NULL) return;

    pid->Kp       = kp;
    pid->Ki       = ki;
    pid->Kd       = kd;
    pid->out_min  = out_min;
    pid->out_max  = out_max;
    pid->dt       = 1.0f;                  // 默认 1.0，与旧版 Ki 兼容
    pid->integral_limit = out_max * 1.0f;  // 积分累加上限

    /* 默认积分分离阈值 */
    if (pid->integral_sep_threshold == 0.0f) {
        pid->integral_sep_threshold = 20.0f;
    }

    pid->target       = 0.0f;
    pid->measure      = 0.0f;
    pid->last_measure = 0.0f;
    pid->err          = 0.0f;
    pid->last_err     = 0.0f;
    pid->integral     = 0.0f;
    pid->output       = 0.0f;
    pid->Pout         = 0.0f;
    pid->Iout         = 0.0f;
    pid->Dout         = 0.0f;
}

/**
 * @brief  PID 计算（积分分离 + 测量值微分 + Ki=0 保护）
 * @param  pid     PID 数据指针
 * @param  measure 当前测量值（反馈）
 * @param  target  目标值（设定值）
 * @return PID 输出（已限幅到 [out_min, out_max]）
 * @note   - 微分项对测量值微分（避免设定值突变冲击）
 *         - 积分分离：|error| > integral_sep_threshold 时清零积分
 *         - Ki=0 保护：强制清零积分，防止 Watch 改参后残留
 */
float pid_calc(pid_data_t *pid, float measure, float target)
{
    if (pid == NULL) return 0.0f;

    /* 保存历史值 */
    pid->last_measure = pid->measure;
    pid->last_err     = pid->err;

    /* 更新当前值 */
    pid->measure = measure;
    pid->target  = target;
    pid->err     = target - measure;

    /* === 比例项 === */
    pid->Pout = pid->Kp * pid->err;

    /* === 积分项（积分分离 + Ki=0 保护） === */
    if (pid->Ki == 0.0f) {
        /* Ki 为 0 时强制清零积分 */
        pid->integral = 0.0f;
        pid->Iout     = 0.0f;
    } else {
        float abs_err = (pid->err >= 0.0f) ? pid->err : (-pid->err);
        if (abs_err > pid->integral_sep_threshold) {
            /* 误差超阈值 → 积分分离，清零防止 windup */
            pid->integral = 0.0f;
        } else {
            /* 误差在阈值内 → 正常累积 */
            pid->integral += pid->err * pid->dt;
            /* 积分累加上下限幅 */
            if (pid->integral > pid->integral_limit)
                pid->integral = pid->integral_limit;
            if (pid->integral < -pid->integral_limit)
                pid->integral = -pid->integral_limit;
        }
        pid->Iout = pid->Ki * pid->integral;
    }

    /* === 微分项（对测量值微分，避免设定值突变冲击） === */
    float derivative = (pid->last_measure - pid->measure) / pid->dt;
    pid->Dout = pid->Kd * derivative;

    /* === 总输出 === */
    pid->output = pid->Pout + pid->Iout + pid->Dout;

    /* 输出限幅 [out_min, out_max] */
    if (pid->output > pid->out_max)
        pid->output = pid->out_max;
    if (pid->output < pid->out_min)
        pid->output = pid->out_min;

    return pid->output;
}

/**
 * @brief  速度环专用 PID 计算（互补滤波 + 积分冻结 + 输出抗饱和）
 * @param  pid     PID 数据指针
 * @param  measure 当前测量值（编码器脉冲计数等）
 * @param  target  目标值
 * @return PID 输出（已限幅到 [out_min, out_max]）
 * @note   相比 pid_calc() 的改进：
 *         1. 测量值互补滤波：平滑编码器量化噪声
 *         2. 微分支互补滤波：抑制微分项高频抖动
 *         3. 积分分离改为"冻结"而非"清零"，避免误差回到阈值内时的输出凹陷
 *         4. 输出限幅带条件积分抗饱和（clamping anti-windup）
 *
 *         互补滤波公式：y[n] = α·y[n-1] + (1-α)·x[n]
 *         - meas_alpha 推荐 0.3~0.5（测量值滤波）
 *         - deriv_alpha 推荐 0.7~0.9（微分支滤波，需强滤波抑制噪声放大）
 */
float pid_calc_speed(pid_data_t *pid, float measure, float target)
{
    if (pid == NULL) return 0.0f;

    /* === 互补滤波：测量值低通（抑制编码器量化噪声） === */
    float meas_filtered;
    if (pid->meas_alpha > 0.0f && pid->meas_alpha < 1.0f) {
        pid->meas_filtered = pid->meas_alpha * pid->meas_filtered
                           + (1.0f - pid->meas_alpha) * measure;
        meas_filtered = pid->meas_filtered;
    } else {
        /* 未配置滤波 → 直通，并初始化滤波状态 */
        meas_filtered = measure;
        pid->meas_filtered = measure;
    }

    /* 保存历史值 */
    pid->last_measure = pid->measure;
    pid->last_err     = pid->err;

    /* 更新当前值（使用滤波后的测量值） */
    pid->measure = meas_filtered;
    pid->target  = target;
    pid->err     = target - meas_filtered;

    /* === 比例项 === */
    pid->Pout = pid->Kp * pid->err;

    /* === 积分项（冻结式积分分离 + 条件积分抗饱和） === */
    if (pid->Ki == 0.0f) {
        pid->integral = 0.0f;
        pid->Iout     = 0.0f;
    } else {
        float abs_err = (pid->err >= 0.0f) ? pid->err : (-pid->err);

        /* 积分累加条件：
         * 1. 误差在分离阈值内（否则冻结，不清零！）
         * 2. 输出未饱和 或 饱和方向与误差方向相反（允许反向积分拉回）
         */
        uint8_t allow_accum = 1;  /* 默认允许累加 */

        if (abs_err > pid->integral_sep_threshold) {
            /* 误差超阈值 → 冻结积分（不清零，保留历史值） */
            allow_accum = 0;
        }
        /* 条件积分抗饱和：输出已饱和且误差方向同向 → 冻结 */
        if (pid->output >= pid->out_max && pid->err > 0.0f) {
            allow_accum = 0;
        }
        if (pid->output <= pid->out_min && pid->err < 0.0f) {
            allow_accum = 0;
        }

        if (allow_accum) {
            pid->integral += pid->err * pid->dt;
        }

        /* 积分累加上下限幅 */
        if (pid->integral > pid->integral_limit)
            pid->integral = pid->integral_limit;
        if (pid->integral < -pid->integral_limit)
            pid->integral = -pid->integral_limit;

        pid->Iout = pid->Ki * pid->integral;
    }

    /* === 微分项（互补滤波 + 对测量值微分） === */
    /* 原始微分：对滤波后的测量值差分 */
    float raw_derivative = (pid->last_measure - pid->measure) / pid->dt;

    if (pid->deriv_alpha > 0.0f && pid->deriv_alpha < 1.0f) {
        /* 互补滤波：抑制微分项高频噪声 */
        pid->deriv_filtered = pid->deriv_alpha * pid->deriv_filtered
                            + (1.0f - pid->deriv_alpha) * raw_derivative;
        pid->Dout = pid->Kd * pid->deriv_filtered;
    } else {
        /* 未配置滤波 → 直通，并初始化滤波状态 */
        pid->Dout = pid->Kd * raw_derivative;
        pid->deriv_filtered = raw_derivative;
    }

    /* === 总输出 === */
    pid->output = pid->Pout + pid->Iout + pid->Dout;

    /* 输出限幅 [out_min, out_max] */
    if (pid->output > pid->out_max)
        pid->output = pid->out_max;
    if (pid->output < pid->out_min)
        pid->output = pid->out_min;

    return pid->output;
}

/**
 * @brief  运行时复位 PID 状态（不清零 Kp/Ki/Kd/out_min/out_max/dt）
 * @note   在模式切换、启停、Watch 改参后调用，清除积分与历史残留
 * @param  pid PID 数据指针
 */
void pid_clear(pid_data_t *pid)
{
    if (pid == NULL) return;

    pid->target        = 0.0f;
    pid->measure       = 0.0f;
    pid->last_measure  = 0.0f;
    pid->err           = 0.0f;
    pid->last_err      = 0.0f;
    pid->integral      = 0.0f;
    pid->output        = 0.0f;
    pid->Pout          = 0.0f;
    pid->Iout          = 0.0f;
    pid->Dout          = 0.0f;
    pid->meas_filtered = 0.0f;
    pid->deriv_filtered= 0.0f;
}