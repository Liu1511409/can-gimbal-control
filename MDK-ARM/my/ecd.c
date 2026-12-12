
#include "pid.h"
#include "ecd.h"


float angleToMotor(float theta)
{
    float mapped = (theta + 180.0f) / 360.0f * 8191.0f;  /* 先把角度摊到 0 到 1，再乘一圈刻度 */
    int motorValue = (int)(mapped + 0.5f);               /* 四舍五入取整 */

    if (motorValue < 0) return 0;                        /* 太小就贴住下限 */
    if (motorValue >= 8191) return 8190;                 /* 避开 8191，硬件会自动清零 */
    return motorValue;
}


fp32 getMinMotorSteps(fp32 currentMotor, fp32 targetMotor)
{
    fp32 delta = targetMotor - currentMotor;   /* 先按直线算差多少格 */

    if (delta > 4095) delta -= 8191;    /* 超过半圈，改走反方向 */
    if (delta < -4095) delta += 8191;   /* 反方向超过半圈，改走正方向 */
    return delta;
}


float encoderToAngleInt(float enc)
{
    float angle = enc * 360.0f / 8191.0f - 180.0f;
    return angle;
}
