
#include "CAN_receive.h"
#include "main.h"
#include "ecd.h"
#include "gimbal_app.h"
#include "string.h"
#include "FreeRTOS.h"   /* 临界区：taskENTER_CRITICAL / taskEXIT_CRITICAL */
#include "task.h"

#define APP_PI 3.1415926f   /* 圆周率，加 f 用单精度 */

extern CAN_HandleTypeDef hcan1;

#define get_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }

/* 本文件用的变量（真正的内存分配在这里，gimbal_app.h 只写 extern 声明） */
motor_measure_t motor_chassis[7];   /* 各电机原始反馈；开 7 个是框架留的余量，只用前 4 个 */
test_motor_t    mymotor;            /* 参与闭环那一路，换算后的角度 / 角速度 / 弧度 */


volatile uint8_t g_can_frame_pending = 0;                  /* 位图：哪几路来了新数据 */
uint8_t          g_can_frame[APP_MOTOR_NUM][8] = {{0}};    /* 中断搬过来的原始 8 字节副本 */

/* static = 本文件私有。发送帧复用同一块缓冲，避免每次都重新分配。 */
static CAN_TxHeaderTypeDef chassis_tx_message;       /* 发送帧的头（ID、长度等） */
static uint8_t             chassis_can_send_data[8];  /* 发送帧的 8 个数据字节 */

void jis(motor_measure_t *r_chassis, test_motor_t *ymotor)
{
    /* pos：把 0~8191 摊到 0~1，再乘 2π 并减 π，得到 -π~+π 的弧度 */
    ymotor->pos    = (r_chassis->ecd / 8191.0f) * 2.0f * APP_PI - APP_PI;   /* 弧度，负圆周率到正圆周率 */
    /* jiaodu：同样摊到 0~360 度再减 180，得到 -180~+180 度，给 VOFA 看更直观 */
    ymotor->jiaodu = (r_chassis->ecd * 360.0f / 8191.0f - 180.0f);         /* 角度，负 180 到正 180 度 */
    /* vell：rpm 是「每分钟多少转」，一转 = 2π 弧度、一分钟 = 60 秒，
       所以 乘 2π 再除 60 就变成 rad/s（弧度每秒），这才是控制算法要的单位 */
    ymotor->vell   = (r_chassis->speed_rpm * 2.0f * APP_PI) / 60.0f;       /* 每分钟转速换成每秒弧度 */
    ymotor->torque = r_chassis->given_current;      /* 力矩：本工程直接放电流原始值，没乘转矩常数 */
    ymotor->temparature = r_chassis->temperate;     /* 温度，摄氏度（字段名拼写是历史遗留） */
    ymotor->last_pos = (r_chassis->last_ecd / 8191.0f) * 2.0f * APP_PI - APP_PI;  /* 上一次的弧度，供差分用 */
}

void app_can_feedback_update(void)
{
    uint8_t pending;                       /* 本次哪几路来了新帧（位图快照） */
    uint8_t raw[APP_MOTOR_NUM][8];         /* 取出来的原始数据快照，4 路 x 8 字节 */
    uint8_t idx;                           /* 遍历 4 路电机用的序号 */

    taskENTER_CRITICAL();
    pending = g_can_frame_pending;
    memcpy(raw, g_can_frame, sizeof(raw));
    g_can_frame_pending = 0;
    taskEXIT_CRITICAL();

    /* 只处理这次真收到新帧的电机，不拿旧数据重复算 */
    for (idx = 0; idx < APP_MOTOR_NUM; ++idx)
    {
       
        if (pending & (uint8_t)(1U << idx))
        {
            get_motor_measure(&motor_chassis[idx], raw[idx]);
        }
    }

    /* 闭环只用 0x205 这一路；换算和控制放在同一个任务里，数据新鲜度一致 */
    jis(&motor_chassis[APP_CTRL_MOTOR_INDEX], &mymotor);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;   /* 收到帧的头信息：StdId 里放着发送方 ID */
    uint8_t             rx_data[8];  /* 收到帧的 8 个字节，固定长度 */
    HAL_StatusTypeDef   hal_status;  /* 读取结果，HAL_OK 表示成功 */
    uint8_t             motor_index; /* 由 ID 减 0x205 算出来是第几路电机（0~3） */

    hal_status = HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
    if (hal_status != HAL_OK)
    {
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, GPIO_PIN_SET);
        return;   /* 读取失败就退出，别拿没初始化的字节继续算 */
    }

    if (rx_header.StdId < CAN_6020_M1_ID)
    {
        return;   /* 不是电机的帧，忽略 */
    }
    motor_index = (uint8_t)(rx_header.StdId - CAN_6020_M1_ID);
    if (motor_index >= APP_MOTOR_NUM)
    {
        return;   /* 超出 4 路，忽略 */
    }

    /* 存 8 字节副本；|= 是按位或赋值，把位图里这一路对应的位置 1，
       同时保留其它路已经置好的位，不会互相覆盖。 */
    memcpy(g_can_frame[motor_index], rx_data, sizeof(rx_data));
    g_can_frame_pending |= (uint8_t)(1U << motor_index);
}

void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    /* CAN 控制器里有几个「发送邮箱」，HAL 库会把实际用了哪个写回这个变量。
       我们不需要它的值，但函数要求传地址，所以必须声明一个变量接着。 */
    uint32_t send_mail_box;   /* CAN 发送邮箱号，HAL 库要这个参数，不用管它的值 */

    chassis_tx_message.StdId = CAN_CHASSIS_ALL_ID;
    chassis_tx_message.IDE   = CAN_ID_STD;
    chassis_tx_message.RTR   = CAN_RTR_DATA;
    chassis_tx_message.DLC   = 0x08;

    chassis_can_send_data[0] = motor1 >> 8;
    chassis_can_send_data[1] = motor1;
    chassis_can_send_data[2] = motor2 >> 8;
    chassis_can_send_data[3] = motor2;
    chassis_can_send_data[4] = motor3 >> 8;
    chassis_can_send_data[5] = motor3;
    chassis_can_send_data[6] = motor4 >> 8;
    chassis_can_send_data[7] = motor4;

    HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}
