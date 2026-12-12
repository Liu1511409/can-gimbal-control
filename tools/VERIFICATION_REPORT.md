# CAN 云台工程 - 自动化回归验证报告

- 验证方式：Keil UV4 命令行 Rebuild + Python 静态/数值/协议回归
- 结论：**29 项检查，29 PASS，0 FAIL**

> 本报告只覆盖「编译期 + 算法/协议逻辑」。电机响应、D 项符号、
> 前馈增益仍需上板实测，报告中不含任何上板结论。

## 1. 检查结果

| 组 | 检查项 | 结果 | 证据 |
| --- | --- | --- | --- |
| A | 命令号覆盖 0xA1~0xA9 且无重复 | PASS | `{'SET_ANGLE': '0xA1', 'SPEED_KP': '0xA2', 'SPEED_KI': '0xA3', 'POS_KP': '0xA4', 'MOTOR_ENABLE': '0xA5', 'GYRO_DAMP': '0xA6', 'POS_KD': '0xA7', 'POS_KI': '0xA8', 'SPEED_KD': '0xA9'}` |
| A | gimbal_PID_calc 声明与定义参数完全一致 | PASS | `decl=['gimbal_PID_t *pid', 'fp32 get', 'fp32 set', 'fp32 feedback_rate'] def=['gimbal_PID_t *pid', 'fp32 get', 'fp32 set', 'fp32 feedback_rate']` |
| A | 位置环 D 项为 -kd 乘反馈角速度（阻尼） | PASS | `pid->Dout = -pid->kd * feedback_rate;      /* 微分项：-kd 乘反馈角速度 = 提前刹车 */` |
| A | 第 4 实参为 mymotor.vell（rad/s，与角度误差同源） | PASS | `['&g_pos_pid', 'motor_chassis[APP_CTRL_MOTOR_INDEX].ecd', 'g_target_ecd', 'mymotor.vell']` |
| A | 位置环 kd 默认按 rad/s 标定为 0.05f | PASS | `fp32 g_pos_kp   = 30.0f,   g_pos_ki   = 0.0f,  g_pos_kd   = 0.05f;  /* 位置环：比例/积分/微分 */` |
| A | g_uart_frame_len 在 .c 与 .h 中均为 volatile | PASS | `` |
| A | DMA/影子数组保持非 volatile（避免 AC5 丢限定符警告） | PASS | `` |
| A | 串口帧长 7、VOFA 帧长 40 = 9*4+4 | PASS | `` |
| A | 上位机参数含 NaN/Inf/越界校验 | PASS | `` |
| A | 13 个源码文件注释块正确闭合（无提前闭合隐患） | PASS | `13/13 paired` |
| B | 编码器跨零走劣角：8000 -> 100 为 +291 | PASS | `291` |
| B | 反向跨零：100 -> 8000 为 -291 | PASS | `-291` |
| B | 反馈角速度为正时 D 项为负（真正的阻尼） | PASS | `Dout=-0.5000 @ rate=10 rad/s, kd=0.05` |
| B | rpm 到 rad/s 换算系数约 9.55 | PASS | `60/(2*pi)=9.5493` |
| B | 新 kd 不会让 D 项顶满 ±20 限幅 | PASS | `旧 0.1*rpm=9.55，新 0.05*rad/s=0.50，限幅 20` |
| B | 总输出被 max_out=20 限幅 | PASS | `out=20.0000` |
| B | 在线重装旋钮不清空积分（输出不跳变） | PASS | `Iout: 0.0767 -> 0.1534` |
| B | 目标角度突变不产生微分冲击（微分先行） | PASS | `Dout 恒为 -0.2500` |
| C | 9 条命令全部正确分派 | PASS | `0xA1->g_target_angle_deg, 0xA2->g_speed_kp, 0xA3->g_speed_ki, 0xA4->g_pos_kp, 0xA5->g_motor_output_enable, 0xA6->g_gyro_damp_gain, 0xA7->g_pos_kd, 0xA8->g_pos_ki, 0xA9->g_speed_kd` |
| C | 文本指令 success 切换波形状态 | PASS | `` |
| C | NaN / Inf / 越界值全部被拦截 | PASS | `['drop_invalid', 'drop_invalid', 'drop_invalid']` |
| C | 错帧头 / 错帧尾 / 错长度 / 未知命令均丢弃 | PASS | `['drop_frame', 'drop_frame', 'drop_frame', 'drop_unknown']` |
| C | VOFA JustFloat 帧长恒为 40 字节 | PASS | `9*4+4=40` |
| D | 差异文件集合恰为预期的 5 个 | PASS | `changed=['MDK-ARM/my/gimbal_app.h', 'MDK-ARM/my/pid.c', 'MDK-ARM/my/pid.h', 'MDK-ARM/my/pid_count.c', 'Src/main.c']` |
| D | 其余 8 个文件逐字符完全一致（逻辑未动） | PASS | `unchanged=8/13` |
| D | 改动以纯代码 diff 形式留档 | PASS | `diff blocks=5` |
| E | 改动前基线 Keil Rebuild：0 Error / 0 Warning | PASS | `['"can\\can.axf" - 0 Error(s), 0 Warning(s).', 'Build Time Elapsed:  00:00:07']` |
| E | 改动后全量 Keil Rebuild：0 Error / 0 Warning | PASS | `['"can\\can.axf" - 0 Error(s), 0 Warning(s).', 'Build Time Elapsed:  00:00:45']` |
| E | 链接成功并生成 can.axf | PASS | `Code=43452 bytes` |

## 2. Keil 编译结果

**改动前基线**（`MDK-ARM/baseline_build.log`）

```
*** Using Compiler 'V5.06 update 6 (build 750)', folder: '<Keil 安装目录>\ARM\ARMCC\Bin'
Build target 'can'
compiling main.c...
linking...
Program Size: Code=43360 RO-data=2808 RW-data=1296 ZI-data=34808  
"can\can.axf" - 0 Error(s), 0 Warning(s).
Build Time Elapsed:  00:00:07
```

**改动后全量 Rebuild**（`MDK-ARM/rebuild_build.log`）

```
*** Using Compiler 'V5.06 update 6 (build 750)', folder: '<Keil 安装目录>\ARM\ARMCC\Bin'
Rebuild target 'can'
assembling startup_stm32f407xx.s...
compiling gpio.c...
compiling stm32f4xx_hal_timebase_tim.c...
compiling tim.c...
compiling stm32f4xx_it.c...
compiling stm32f4xx_hal_msp.c...
compiling can.c...
compiling dma.c...
compiling spi.c...
compiling usart.c...
compiling main.c...
compiling freertos.c...
compiling system_stm32f4xx.c...
compiling bsp_can.c...
compiling stm32f4xx_hal_rcc_ex.c...
compiling CAN_receive.c...
compiling stm32f4xx_hal_flash_ramfunc.c...
compiling stm32f4xx_hal_rcc.c...
compiling stm32f4xx_hal_gpio.c...
compiling stm32f4xx_hal_can.c...
compiling stm32f4xx_hal_flash_ex.c...
compiling stm32f4xx_hal_tim_ex.c...
compiling stm32f4xx_hal_flash.c...
compiling stm32f4xx_hal_dma_ex.c...
compiling stm32f4xx_hal_tim.c...
compiling ecd.c...
compiling stm32f4xx_hal_dma.c...
compiling stm32f4xx_hal_pwr_ex.c...
compiling stm32f4xx_hal_pwr.c...
compiling stm32f4xx_hal_cortex.c...
compiling stm32f4xx_hal.c...
compiling stm32f4xx_hal_exti.c...
compiling pid.c...
compiling pid_count.c...
compiling stm32f4xx_hal_spi.c...
compiling stm32f4xx_hal_uart.c...
compiling USB_F.c...
compiling croutine.c...
compiling BMI088driver.c...
compiling BMI088Middleware.c...
compiling event_groups.c...
compiling transfer_function.c...
compiling bsp_dwt.c...
compiling bsp_PWM.c...
compiling list.c...
compiling QuaternionEKF.c...
compiling kalman_filter.c...
compiling controller.c...
compiling ins_task.c...
compiling stream_buffer.c...
compiling queue.c...
compiling user_lib.c...
compiling timers.c...
compiling tasks.c...
compiling heap_4.c...
compiling cmsis_os.c...
compiling port.c...
linking...
Program Size: Code=43452 RO-data=2808 RW-data=1296 ZI-data=34808  
"can\can.axf" - 0 Error(s), 0 Warning(s).
Build Time Elapsed:  00:00:45
```

## 3. 代码级差异（已剥离注释与空白）

以下为 5 个预期改动文件的纯代码 diff；其余 8 个文件逐字符一致。

### `Src/main.c`

```diff
--- BASELINE/Src/main.c
+++ CURRENT/Src/main.c
@@ -20,3 +20,3 @@
 fp32 g_speed_kp = 1000.0f, g_speed_ki = 36.0f, g_speed_kd = 0.0f;
-fp32 g_pos_kp   = 30.0f,   g_pos_ki   = 0.0f,  g_pos_kd   = 0.1f;
+fp32 g_pos_kp   = 30.0f,   g_pos_ki   = 0.0f,  g_pos_kd   = 0.05f;
 fp32 g_target_angle_deg = 0.0f;
@@ -36,3 +36,3 @@
 uint8_t          g_uart_frame[APP_UART_FRAME_LEN] = {0};
-uint8_t          g_uart_frame_len = 0;
+volatile uint8_t g_uart_frame_len = 0;
 void SystemClock_Config(void);
@@ -65,2 +65,6 @@
     memcpy(&value, &frame[2], sizeof(fp32));
+    if (!((value >= APP_PARAM_VALUE_MIN) && (value <= APP_PARAM_VALUE_MAX)))
+    {
+        return;
+    }
     switch (frame[1])
@@ -79,2 +83,11 @@
             g_pos_kp = value;
+            break;
+        case APP_CMD_SPEED_KD:
+            g_speed_kd = value;
+            break;
+        case APP_CMD_POS_KD:
+            g_pos_kd = value;
+            break;
+        case APP_CMD_POS_KI:
+            g_pos_ki = value;
             break;
```

### `MDK-ARM/my/gimbal_app.h`

```diff
--- BASELINE/MDK-ARM/my/gimbal_app.h
+++ CURRENT/MDK-ARM/my/gimbal_app.h
@@ -15,2 +15,7 @@
 #define APP_CMD_GYRO_DAMP         0xA6
+#define APP_CMD_POS_KD            0xA7
+#define APP_CMD_POS_KI            0xA8
+#define APP_CMD_SPEED_KD          0xA9
+#define APP_PARAM_VALUE_MIN       (-1000000.0f)
+#define APP_PARAM_VALUE_MAX       ( 1000000.0f)
 #define APP_IMU_STREAM_KEY        "success"
@@ -40,3 +45,3 @@
 extern uint8_t          g_uart_frame[APP_UART_FRAME_LEN];
-extern uint8_t          g_uart_frame_len;
+extern volatile uint8_t g_uart_frame_len;
 extern volatile uint8_t g_can_frame_pending;
```

### `MDK-ARM/my/pid_count.c`

```diff
--- BASELINE/MDK-ARM/my/pid_count.c
+++ CURRENT/MDK-ARM/my/pid_count.c
@@ -30,3 +30,3 @@
                                       g_target_ecd,
-                                      motor_chassis[APP_CTRL_MOTOR_INDEX].speed_rpm);
+                                      mymotor.vell);
         g_current_ref = PID_calc(&g_speed_pid, mymotor.vell, g_speed_ref);
```

### `MDK-ARM/my/pid.c`

```diff
--- BASELINE/MDK-ARM/my/pid.c
+++ CURRENT/MDK-ARM/my/pid.c
@@ -38,3 +38,3 @@
 }
-fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 error_delta)
+fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 feedback_rate)
 {
@@ -51,3 +51,3 @@
     pid->Iout += pid->ki * pid->err;
-    pid->Dout = pid->kd * error_delta;
+    pid->Dout = -pid->kd * feedback_rate;
     Limit(&pid->Iout, pid->max_iout);
```

### `MDK-ARM/my/pid.h`

```diff
--- BASELINE/MDK-ARM/my/pid.h
+++ CURRENT/MDK-ARM/my/pid.h
@@ -40,3 +40,3 @@
  void gimbal_PID_init(gimbal_PID_t *pid, fp32 maxout, fp32 max_iout, fp32 kp, fp32 ki, fp32 kd);
- fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 error_delta);
+ fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 feedback_rate);
 void gimbal_PID_clear(gimbal_PID_t *gimbal_pid_clear);
```

## 4. 未覆盖项（需人工/上板完成）

1. 电机实际响应、到位超调量与稳态误差；
2. 位置环 `g_pos_kd` 的符号与最优值（用 `0xA7` 从 0 逐步加大验证）；
3. `0xA6` 陀螺仪前馈增益与底板抗扰效果；
4. BMI088 未插好 / 初始化失败时的降级行为；
5. 长时间运行、CAN 丢帧、串口拥塞等压力场景。
