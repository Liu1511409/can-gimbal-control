
#include "gimbal_app.h"
#include "usart.h"
#include "cmsis_os.h"
#include "main.h"
#include "ins_task.h"


static float         s_vofa_data[9];                              /* 要发给电脑的 9 条曲线数值 */
static const uint8_t s_vofa_tail[4] = {0x00, 0x00, 0x80, 0x7F};   /* VOFA「JustFloat」协议规定的帧尾 */
static uint8_t       s_vofa_tx_buf[9 * sizeof(float) + 4];         /* 拼好的一整帧，共 40 字节 */
void USB_F(void const * argument)
{
    uint8_t i;   /* 数第几条曲线，0 到 8 */
    uint8_t j;   /* 数一个小数里的第几个字节，0 到 3 */

    for (;;)
    {
        /* ① 上位机来了新指令就拆解析。
              接收中断只负责把字节存起来，真正解析放在这里，
              中断里就不会堆一堆又慢又乱的活。 */
        if (g_uart_frame_pending)
        {
            app_uart_frame_process();
        }

      
        s_vofa_data[0] = g_target_angle_deg;
        s_vofa_data[1] = mymotor.jiaodu;
        s_vofa_data[2] = mymotor.vell;
        s_vofa_data[3] = BMI088.Gyro[0];
        s_vofa_data[4] = BMI088.Gyro[1];
        s_vofa_data[5] = BMI088.Gyro[2];
        s_vofa_data[6] = INS.Roll;
        s_vofa_data[7] = INS.Pitch;
        s_vofa_data[8] = INS.Yaw;

        for (i = 0; i < 9; ++i)
        {
            uint8_t *p = (uint8_t *)&s_vofa_data[i];  /* 借指针看这个小数的 4 个字节 */
            for (j = 0; j < sizeof(float); ++j)
            {
                s_vofa_tx_buf[i * sizeof(float) + j] = p[j];
            }
        }

        /* ④ 末尾补上 4 字节帧尾，VOFA 靠它判断一帧到哪里结束 */
        for (i = 0; i < 4; ++i)
        {
            s_vofa_tx_buf[9 * sizeof(float) + i] = s_vofa_tail[i];
        }

    
        if (g_vofa_stream_state == 1)
        {
            HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, GPIO_PIN_RESET);
            HAL_UART_Transmit_DMA(&huart1, s_vofa_tx_buf, sizeof(s_vofa_tx_buf));
        }
        else if (g_vofa_stream_state == 2)
        {
            HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, GPIO_PIN_SET);
        }

        osDelay(10);
    }
}
