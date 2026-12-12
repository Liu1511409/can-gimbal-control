/**
 * 文件名：gimbal_app.h
 * 作用：整个工程「自己写的那些变量和常量」的集中说明书。
 *       变量真正定义在 main.c / CAN_receive.c 里，这里只是告诉别的文件
 *       「有这么个东西，可以用」，相当于一份共享清单。
 *
 * 命名约定：g_ 开头 = 全局变量（好几个文件都要用）；APP_ 开头 = 固定常量。
 * 说明：本文件是 .h 头文件，不需要加进 Keil 的编译文件列表。
 */
/* 【头文件白话】.h 文件是一份「共享清单 / 说明书」，不是干活的本体。
   它只写「有哪些常量、有哪些变量、有哪些函数可以调用」，
   真正的变量内存和函数代码在 .c 文件里。别的文件 #include 它，
   就等于把这份清单抄一份，于是也认识这些名字了。

   【#ifndef / #define / #endif 三件套】叫「防重复包含」：
   第一次包含时 GIMBAL_APP_H 还没定义 -> 定义它并读下面的内容；
   万一同一个 .c 里被间接包含了两次，第二次发现已定义 -> 整段跳过。
   不加这层保护，结构体和声明会被重复抄两遍，编译器直接报错。
   名字 GIMBAL_APP_H 只是个记号，全工程不重名即可。

   【extern 的意思】「这个变量在别处定义，这里只是声明一下」。
   声明 = 告诉编译器有这东西；定义 = 真正分配内存。
   一个变量只能定义一次，但可以声明很多次。
   本文件里所有 extern 的变量，真身都在 main.c 或 CAN_receive.c。 */
#ifndef GIMBAL_APP_H
#define GIMBAL_APP_H

#include "struct_typedef.h"
#include "CAN_receive.h"
#include "pid.h"
#include "BMI088driver.h"

/* ========== 一、上位机发给单片机的指令格式 ==========
   一帧固定 7 个字节：B2 + 命令号 + 4 字节小数 + C2
   例如 B2 A1 ... C2 表示「把电机目标角度设成某个值」。

   【#define 白话】给一个数字或字符串起外号，编译前自动替换。
   写 0xB2 和写 APP_FRAME_HEAD 完全等价，但后者一眼能看懂是干嘛的。
   0x 开头表示十六进制（0~9 之后用 A~F 表示 10~15），
   一个字节正好能用两位十六进制写完，所以通信协议里到处是 0xXX。
   末尾的 U 表示无符号整数，避免编译器按有符号去理解。
   帧头 B2 / 帧尾 C2 是我们自己约定的暗号，不是任何标准。 */
#define APP_UART_FRAME_LEN        7U      /* 一帧有多长，7 字节 */
#define APP_FRAME_HEAD            0xB2    /* 帧头，认到它才算一帧开始 */
#define APP_FRAME_TAIL            0xC2    /* 帧尾，认到它才算一帧结束 */
#define APP_CMD_SET_ANGLE         0xA1    /* 命令：设置电机要转到的角度 */
#define APP_CMD_SPEED_KP          0xA2    /* 命令：改速度环的比例系数 */
#define APP_CMD_SPEED_KI          0xA3    /* 命令：改速度环的积分系数 */
#define APP_CMD_POS_KP            0xA4    /* 命令：改位置环的比例系数 */
#define APP_CMD_MOTOR_ENABLE      0xA5    /* 命令：允许 / 禁止给电机发电流 */
#define APP_CMD_GYRO_DAMP         0xA6    /* 命令：改陀螺仪前馈阻尼的强弱（接在 A5 之后顺延） */
/* 下面 3 条是本次补的「在线调参」命令：原来只能在线改 3 个旋钮，
   剩下 3 个要改代码重新编译才能试，尤其位置环 kd 的符号必须上板试出来。
   编号顺延、旧命令一个没动，老的上位机脚本完全不受影响（向后兼容）。 */
#define APP_CMD_POS_KD            0xA7    /* 命令：改位置环微分系数（阻尼强弱） */
#define APP_CMD_POS_KI            0xA8    /* 命令：改位置环积分系数 */
#define APP_CMD_SPEED_KD          0xA9    /* 命令：改速度环微分系数 */

/* 上位机发来的小数合法范围。NaN 参与任何比较都返回「假」，
   Inf 会超出上界，所以一个区间判断就能同时挡掉这两种非法值。
   不挡的话，NaN 流进 PID 会让输出变成 NaN，再强转成 int16_t 属未定义行为，
   电机可能收到一个荒唐的电流值。 */
#define APP_PARAM_VALUE_MIN       (-1000000.0f)
#define APP_PARAM_VALUE_MAX       ( 1000000.0f)

/* 文本指令 "success" 正好 7 个字符：上位机发它来切换波形显示开 / 关。
   原来用 strcmp 比较，缓冲区只有 7 字节、没有字符串结束符，会读到越界，
   所以改成按长度一个字节一个字节比（memcmp），安全。
   【边界】strcmp 判断字符串结束要靠一个额外的 0 字节，
   而我们的 7 字节缓冲被 success 填得满满的、没有第 8 个位置放结束符，
   它会一直往后读数组外的内容 —— 这叫「越界读」，结果不可预测。 */
#define APP_IMU_STREAM_KEY        "success"
#define APP_IMU_STREAM_KEY_LEN    7U

/* 0xA5 命令里夹带的数值：3.0 表示开电机，0.0 表示关电机。
   为什么要夹带数值而不是「收到 A5 就开」：同一个命令既能开也能关，
   上位机只改中间那个小数即可，不用再定义一条新命令。 */
#define APP_MOTOR_ON_VALUE        3.0f
#define APP_MOTOR_OFF_VALUE       0.0f

/* 4 个 6020 电机的反馈编号是 0x205 到 0x208；闭环只用第 0 个(0x205)。
   CAN 总线上的每个设备靠 ID 区分，电机的反馈帧把自己的 ID 写在帧头里。
   APP_CTRL_MOTOR_INDEX = 0 是个「假定」：原工程控制任务只读第 0 路，
   如果以后要控别的电机，改这一个数字即可，不用翻遍所有文件。 */
#define APP_MOTOR_NUM             4U
#define APP_CTRL_MOTOR_INDEX      0U

/* BMI088 陀螺仪初始化：最多试 3 次，每次间隔 100 毫秒。
   这样传感器没插好时，程序不会永远卡在初始化那一行。 */
#define APP_BMI088_INIT_RETRY      3U
#define APP_BMI088_RETRY_DELAY_MS  100U

/* ========== 二、控制用的变量（定义在 main.c） ==========
   下面每一行都是 extern 声明（只是报名字），内存统一在 main.c 分配。
   括号里写的是「谁会改它 / 谁会读它」，顺着看就能把数据流串起来。 */
/* 下面 6 个是 PID 的三个旋钮，上位机可以边跑边改 */
extern fp32 g_speed_kp, g_speed_ki, g_speed_kd;   /* 速度环：比例 / 积分 / 微分 */
extern fp32 g_pos_kp,   g_pos_ki,   g_pos_kd;     /* 位置环：比例 / 积分 / 微分 */

extern fp32 g_target_angle_deg;   /* 上位机要求转到的角度，单位：度 */
extern fp32 g_target_ecd;         /* 上面这个角度换算成的编码器刻度值 */
extern fp32 g_speed_ref;          /* 位置环算出的「目标转速」，交给速度环 */
extern fp32 g_current_ref;        /* 速度环算出的「电流指令」，最后发给电机 */
extern fp32 g_gyro_damp_gain;     /* 陀螺仪前馈阻尼的强弱，0 = 关闭（默认） */
extern int  g_current_limit;      /* 电流最大允许值，防止给太多烧电机 */

extern pid_type_def  g_speed_pid;  /* 速度环的账本（存历史误差、积分等） */
extern gimbal_PID_t  g_pos_pid;    /* 位置环的账本 */

extern volatile uint8_t g_motor_output_enable;  /* 0 = 禁止发电流，1 = 允许 */
extern volatile uint8_t g_zero_return_pending;  /* 刚开电机时，把目标角清零一次 */
extern volatile uint8_t g_vofa_stream_state;    /* 0 / 1 / 2，只有等于 1 时才往电脑上发波形 */
extern volatile uint8_t g_imu_init_ok;         /* 陀螺仪初始化成功 = 1；失败 = 0，此时不读它 */

/* ========== 三、串口接收缓冲（中断写、USB_F 任务读） ==========
   这是典型的「生产者 - 消费者」：串口中断生产数据、USB_F 任务消费数据。
   两边不同步进行，所以要有「副本 + 标志位」，避免读到一半被改写。 */
/* 共享缓冲的可见性约定（本次明确写进文档）：
   只有「标量标志 / 长度」加 volatile，数组一律不加。
   原因：数组要作为 void 指针传给 HAL_UARTEx_ReceiveToIdle_DMA 和 memcpy，
   加 volatile 会丢限定符并触发 AC5 编译警告；而数据新鲜度已经由
   volatile 的 pending 位图 + taskENTER_CRITICAL 临界区（编译器屏障）保证。 */
extern uint8_t          g_uart_rx_buf[APP_UART_FRAME_LEN];  /* DMA 直接往这里存收到的字节 */
extern volatile uint8_t g_uart_frame_pending;   /* 收到一整帧就置 1，等任务来处理 */
extern uint8_t          g_uart_frame[APP_UART_FRAME_LEN];   /* 帧的副本，防止被下一帧冲掉 */
extern volatile uint8_t g_uart_frame_len;       /* 这一帧实际收到几个字节 */

/* ========== 四、CAN 接收缓冲（中断写、pid_count 任务读） ==========
   【位图白话】g_can_frame_pending 只有 1 个字节，却要记「4 路电机里
   哪几路来了新数据」。做法是用二进制的每一位当一个小开关：
     第 0 位=1 表示第 0 路来了，第 1 位=1 表示第 1 路来了……
   1U << idx 就是「把 1 左移 idx 位」，正好造出只亮那一位的掩码。
   这样一次中断就能记多路，比开 4 个标志变量省事。 */
extern volatile uint8_t g_can_frame_pending;    /* 哪几路电机来了新数据（用二进制位表示） */
extern uint8_t          g_can_frame[APP_MOTOR_NUM][8];  /* 中断搬过来的原始 8 字节 */

/* ========== 五、电机反馈数据（定义在 CAN_receive.c） ========== */
/* 数组开 7 个位置是原框架留下的余量，本工程只用到前 4 个（0x205~0x208）。 */
extern motor_measure_t motor_chassis[7];  /* 各电机原始反馈：编码器、转速、电流、温度 */
extern test_motor_t    mymotor;           /* 参与闭环那一路，换算后的角度 / 角速度 / 弧度 */

/* ========== 六、两个「把活从中断搬到任务里」的函数 ==========
   这两个是本工程为了「中断瘦身」自己加的，参数都是 void、返回值都是 void，
   数据通过全局变量传递。分开两个是为了让各自在对应任务的节奏里执行。 */
void app_uart_frame_process(void);    /* 解析上位机指令；USB_F 任务每 10ms 调用；定义在 main.c */
void app_can_feedback_update(void);   /* 解码 CAN 原始字节；控制任务每 4ms 调用；定义在 CAN_receive.c */

#endif /* GIMBAL_APP_H */
