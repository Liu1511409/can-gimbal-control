
#ifndef PID_H
#define PID_H
#include "struct_typedef.h"



typedef struct
{
    uint8_t mode;
    //PID 三参数
    fp32 Kp;
    fp32 Ki;
    fp32 Kd;

    fp32 max_out;  //最大输出
    fp32 max_iout; //最大积分输出

    fp32 set;
    fp32 fdb;

    fp32 out;
    fp32 Pout;
    fp32 Iout;
    fp32 Dout;
    fp32 Dbuf[3];  //微分项 0最新 1上一次 2上上次
    fp32 error[3]; //误差项 0最新 1上一次 2上上次

} pid_type_def;


typedef struct
{
    fp32 kp;
    fp32 ki;
    fp32 kd;

    fp32 set;//目标刻度
    fp32 get;//当前刻度
    fp32 err;//角度误差

    fp32 max_out;
    fp32 max_iout;

    fp32 Pout;
    fp32 Iout;
    fp32 Dout;

    fp32 out;//最终输出 = 目标转速，交给速度环
} gimbal_PID_t;






/* 下面这些叫「函数声明 / 原型」：只写名字、参数类型、返回值类型，
   末尾一个分号，没有函数体。作用是告诉编译器「这些函数存在，长这样」，
   真正的代码在 pid.c。调用时参数个数、类型必须对得上。
   返回值写在最左边：void = 不返回；fp32 = 返回一个小数。 */

 void PID_init(pid_type_def *pid, uint8_t mode, fp32 PID_KP,fp32 PID_KI, fp32 PID_KD, fp32 max_out, fp32 max_iout);  /* 装速度环旋钮 */

 fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set);  /* 算速度环，返回电流指令 */

 void PID_clear(pid_type_def *pid);                    /* 速度环账本清零 */

 void Limit(fp32 *num, fp32 Limit);                    /* 把 *num 夹在正负 Limit 之间 */

 void gimbal_PID_init(gimbal_PID_t *pid, fp32 maxout, fp32 max_iout, fp32 kp, fp32 ki, fp32 kd);  /* 装位置环旋钮 */

 fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 feedback_rate);  /* 算位置环，返回目标转速；第 4 参数是反馈角速度 rad/s */
void gimbal_PID_clear(gimbal_PID_t *gimbal_pid_clear);                          /* 位置环账本清零 */
#endif



