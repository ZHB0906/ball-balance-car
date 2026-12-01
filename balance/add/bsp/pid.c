#include "pid.h"

void PID_Init(PID_t *pid,float kp, float ki, float kd,
              float out_min, float out_max)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->dt=0.01f;
    pid->target = 0;
    pid->measure = 0;
    pid->last_measure = 0;
    pid->err = 0;
    pid->last_err = 0;
    pid->integral = 0;
    pid->output = 0;

    pid->integral_limit = (pid->out_max * 0.8f) ;


}


float PID_Calculate(PID_t *pid, float measure, float target)
{
    // 保存上一次值
    pid->last_measure = pid->measure;
    pid->last_err = pid->err;

    // 更新当前值
    pid->measure = measure;
    pid->target = target;
    pid->err = pid->target - pid->measure;

    // 比例项
    float p_out = pid->Kp * pid->err;

    // 积分项
    float i_out = 0.0f;


            pid->integral += pid->err*pid->dt ;
            // 积分限幅
            if (pid->integral > pid->integral_limit)
                pid->integral = pid->integral_limit;
            if (pid->integral < -pid->integral_limit)
                pid->integral = -pid->integral_limit;
        
        i_out = pid->Ki * pid->integral;
    

    // 微分项（对测量值微分，避免设定值突变冲击）
    float d_out = 0.0f;

        float derivative = (pid->last_measure - pid->measure) /pid->dt;
        d_out = pid->Kd * derivative;
    

    // 总输出
    pid->output = p_out + i_out + d_out;

    // 输出限幅
    if (pid->output > pid->out_max)
        pid->output = pid->out_max;
     if (pid->output < pid->out_min)
        pid->output = pid->out_min;

    return pid->output;
}

/**
  * @brief  积分分离PID计算
  * @note   误差绝对值超过阈值时清零积分项，防止积分饱和；
  *         误差进入阈值范围内恢复积分作用，消除稳态误差
  * @param  pid: PID控制结构体指针
  * @param  measure: 当前测量值
  * @param  target: 目标设定值
  * @param  sep_threshold: 积分分离阈值，|误差| > 阈值则关闭积分
  * @retval PID输出值
  */
float PID_Calculate_Separate(PID_t *pid, float measure, float target, float sep_threshold)
{
    // 保存上一次值
    pid->last_measure = pid->measure;
    pid->last_err = pid->err;

    // 更新当前值
    pid->measure = measure;
    pid->target = target;
    pid->err = pid->target - pid->measure;

    // 比例项
    float p_out = pid->Kp * pid->err;

    // 积分项 —— 积分分离：误差大时清零积分
    float i_out = 0.0f;
    if (fabsf(pid->err) > sep_threshold)
    {
        pid->integral = 0.0f;               // 误差过大，关闭积分
    }
    else
    {
        pid->integral += pid->err * pid->dt; // 误差小，正常累积积分
        // 积分限幅
        if (pid->integral > pid->integral_limit)
            pid->integral = pid->integral_limit;
        if (pid->integral < -pid->integral_limit)
            pid->integral = -pid->integral_limit;
    }
    i_out = pid->Ki * pid->integral;

    // 微分项（对测量值微分，避免设定值突变冲击）
    float d_out = 0.0f;
    float derivative = (pid->last_measure - pid->measure) / pid->dt;
    d_out = pid->Kd * derivative;

    // 总输出
    pid->output = p_out + i_out + d_out;

    // 输出限幅
    if (pid->output > pid->out_max)
        pid->output = pid->out_max;
    if (pid->output < pid->out_min)
        pid->output = pid->out_min;

    return pid->output;
}

void PID_clear(PID_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    // 清空目标值、测量值及历史测量
    pid->target       = 0.0f;
    pid->measure      = 0.0f;
    pid->last_measure = 0.0f;

    // 清空误差、历史误差
    pid->err          = 0.0f;
    pid->last_err     = 0.0f;

    // 清空积分累加（重点：防止积分残留导致启动超调）
    pid->integral     = 0.0f;

    // 清空上一次输出
    pid->output       = 0.0f;
}

/**
  * @brief  仅更新 PID 增益和输出限幅，不重置误差/积分等运行状态
  * @note   适用于运行时在线调参，不影响当前控制稳定性
  * @param  pid: PID控制结构体指针
  * @param  kp, ki, kd: 新的增益值
  * @param  out_min, out_max: 新的输出限幅
  */
void PID_UpdateGains(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    if (pid == NULL)
    {
        return;
    }

    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->integral_limit = (out_max * 0.8f);

    // 削减已累积的积分以适应新的上下限，防止输出突变
    if (pid->integral > pid->integral_limit)
        pid->integral = pid->integral_limit;
    if (pid->integral < -pid->integral_limit)
        pid->integral = -pid->integral_limit;
}

