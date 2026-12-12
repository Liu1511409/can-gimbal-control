
#include "gimbal_app.h"
#include "ecd.h"
#include "usart.h"
#include "cmsis_os.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"


static fp32 gyro_damp_compensation(void)
{
    fp32 gyro_z;   /* 临时存一下 Z 轴角速度（rad/s） */

    if (!g_imu_init_ok)
    {
        return 0.0f;
    }

    taskENTER_CRITICAL();       /* 短暂关中断，保证读到的是完整的一个数 */
    gyro_z = BMI088.Gyro[2];
    taskEXIT_CRITICAL();

    /* 增益 x 角速度 = 该补多少电流。gain 为 0 时整项就是 0。 */
    return g_gyro_damp_gain * gyro_z;
}

void pid_count(void const * argument)
{
    for (;;)
    {
        /* ① 收反馈：把 CAN 中断搬过来的原始 8 字节，换算成编码器值、转速、角度。
              中断里只搬字节不做换算，浮点运算全放任务里，中断才短。 */
        app_can_feedback_update();

     
        gimbal_PID_init(&g_pos_pid, 20.0f, 1.2f, g_pos_kp, g_pos_ki, g_pos_kd);
        PID_init(&g_speed_pid, 0, g_speed_kp, g_speed_ki, g_speed_kd,
                 (fp32)g_current_limit, 15000.0f);

       
        g_speed_ref = gimbal_PID_calc(&g_pos_pid,
                                      motor_chassis[APP_CTRL_MOTOR_INDEX].ecd,
                                      g_target_ecd,
                                      mymotor.vell);
        g_current_ref = PID_calc(&g_speed_pid, mymotor.vell, g_speed_ref);

     
        g_current_ref -= gyro_damp_compensation();
        if (g_current_ref >  (fp32)g_current_limit)
        {
            g_current_ref =  (fp32)g_current_limit;
        }
        if (g_current_ref < -(fp32)g_current_limit)
        {
            g_current_ref = -(fp32)g_current_limit;
        }

        
        if (motor_chassis[APP_CTRL_MOTOR_INDEX].ecd -
            motor_chassis[APP_CTRL_MOTOR_INDEX].last_ecd > 7700)
        {
            HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, GPIO_PIN_SET);
        }

     
        if (g_motor_output_enable)
        {
            CAN_cmd_chassis((int16_t)g_current_ref, (int16_t)g_current_ref,
                            (int16_t)g_current_ref, (int16_t)g_current_ref);

            if (g_zero_return_pending)
            {
                g_target_angle_deg = 0.0f;
                g_target_ecd = angleToMotor(0.0f);
                g_zero_return_pending = 0;
            }
        }

      
        osDelay(4);   /* 歇 4 毫秒，控制频率 250Hz */
    }
}
