
#include "pid.h"
#include "main.h"
#include "ecd.h"

#define APP_PI 3.1415926f   /* 圆周率，单精度。改名避免和 math.h 的 M_PI 重复定义 */


#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }


void Limit(fp32 *num, fp32 Limit)
{
    if (*num > Limit)
    {
        *num = Limit;
    }
    else if (*num < -Limit)
    {
        *num = -Limit;
    }
}

/* ==================== 位置环 ==================== */

void gimbal_PID_init(gimbal_PID_t *pid, fp32 maxout, fp32 max_iout, fp32 kp, fp32 ki, fp32 kd)
{
    if (pid == NULL)
    {
        return;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->max_iout = max_iout;   /* 积分项单独的上限，防止积分越攒越大 */
    pid->max_out  = maxout;     /* 最终输出的上限 */
}


fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 feedback_rate)
{
    float err;   /* 换算成弧度后的角度误差 */

    if (pid == NULL)
    {
        return 0.0f;
    }
    pid->get = get;
    pid->set = set;

    /* 8191 = 编码器一圈的刻度数；乘 2 倍圆周率，把「占一圈的几分之几」变成弧度 */
    err = getMinMotorSteps(get, set) / 8191.0f * 2.0f * APP_PI;

    pid->err  = err;
    pid->Pout = pid->kp * pid->err;            /* 比例项：差多少就补多少 */
    pid->Iout += pid->ki * pid->err;           /* 积分项：把历史误差攒起来，消静差 */
    pid->Dout = -pid->kd * feedback_rate;      /* 微分项：-kd 乘反馈角速度 = 提前刹车 */
    Limit(&pid->Iout, pid->max_iout);
    pid->out = pid->Pout + pid->Iout + pid->Dout;
    Limit(&pid->out, pid->max_out);
    return pid->out;
}

void gimbal_PID_clear(gimbal_PID_t *gimbal_pid_clear)
{
    if (gimbal_pid_clear == NULL)
    {
        return;
    }
    gimbal_pid_clear->err = gimbal_pid_clear->set = gimbal_pid_clear->get = 0.0f;
    gimbal_pid_clear->out = gimbal_pid_clear->Pout = gimbal_pid_clear->Iout = gimbal_pid_clear->Dout = 0.0f;
}

/* ==================== 速度环 ==================== */

void PID_init(pid_type_def *pid, uint8_t mode, fp32 PID_KP, fp32 PID_KI, fp32 PID_KD, fp32 max_out, fp32 max_iout)
{
    if (pid == NULL)
    {
        return;
    }
    pid->mode = mode;
    pid->Kp = PID_KP;
    pid->Ki = PID_KI;
    pid->Kd = PID_KD;
    pid->max_out  = max_out;
    pid->max_iout = max_iout;
}

fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    /* 误差队列往后挪一格，老误差留着算微分用 */
    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;   /* 最新误差 = 目标减实际 */

    if (pid->mode == 0)
    {
        pid->Pout = pid->Kp * pid->error[0];
        pid->Iout += pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - pid->error[1]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        LimitMax(pid->Iout, pid->max_iout);
        pid->out = pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    else if (pid->mode == 1)
    {
        /* 另一种写法（微分先行），本工程没用到，保留原样 */
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        pid->Iout = pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    return pid->out;
}

/** 把速度环账本清零，开机时调一次。
  * 参数：账本地址；返回值 void；边界：NULL 直接返回。
  * 清零范围：3 次历史误差、3 个微分缓冲、输出与三项、目标与反馈。 */
void PID_clear(pid_type_def *pid)
{
    if (pid == NULL)
    {
        return;
    }
    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
    pid->Dbuf[0]  = pid->Dbuf[1]  = pid->Dbuf[2]  = 0.0f;
    pid->out = pid->Pout = pid->Iout = pid->Dout = 0.0f;
    pid->fdb = pid->set = 0.0f;
}
