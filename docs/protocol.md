# 串口协议说明

上行与下行都走 USART1（115200, 8N1），接收使用 DMA + IDLE 空闲中断，遵循「中断只搬字节、任务里解析」的原则。

## 下行：定长 7 字节指令帧

| 字节 | 含义 |
| --- | --- |
| 0 | 帧头 `0xB2` |
| 1 | 命令字（见下表） |
| 2~5 | `float` 载荷，小端（IEEE 754 单精度） |
| 6 | 帧尾 `0xC2` |

帧头、帧尾、帧长同时校验通过才处理；错帧直接丢弃，不需要状态机。载荷在进入 PID 前做 NaN / Inf / 区间校验，非法值丢弃，避免非法浮点被强转成 `int16_t` 造成未定义行为。

| 命令 | 功能 | 写入的全局变量 |
| --- | --- | --- |
| `0xA1` | 设定目标角度（度 → 编码器刻度） | `g_target_angle_deg`、`g_target_ecd` |
| `0xA2` | 速度环 Kp | `g_speed_kp` |
| `0xA3` | 速度环 Ki | `g_speed_ki` |
| `0xA4` | 位置环 Kp | `g_pos_kp` |
| `0xA5` | 电机使能（3.0 开 / 0.0 关） | `g_motor_output_enable` |
| `0xA6` | 陀螺仪前馈阻尼增益 | `g_gyro_damp_gain` |
| `0xA7` | 位置环 Kd | `g_pos_kd` |
| `0xA8` | 位置环 Ki | `g_pos_ki` |
| `0xA9` | 速度环 Kd | `g_speed_kd` |

`0xA7~0xA9` 为后期补齐，编号顺延，`0xA1~0xA6` 未改动，老上位机脚本兼容。

`0xA5` 打开时同时置 `g_zero_return_pending`，由控制任务在下发电流前把目标角归零一次，防止上电猛冲。上电默认 `g_motor_output_enable = 0`，必须电脑明确发令才给电机电流。

## 文本指令

`success`（7 字节 ASCII `73 75 63 63 65 73 73`）切换 VOFA+ 波形上报状态：0 → 1 开始发送，再发一次变 2 停发。

## 上行：VOFA+ JustFloat

每 10 ms 上报 9 路 `float`（共 36 字节）+ 帧尾 `00 00 80 7F`，合计 **40 字节**定长。通道顺序由 `USB_F.c` 装配，包含电机角度 / 转速 / 三轴陀螺 / Roll / Pitch / Yaw 等。

## 字节序列示例

可直接下发的完整帧见 `tools/command-examples.txt`。注意 float 为小端：

```
float 3.0  -> 00 00 40 40
float 30.0 -> 00 00 F0 41
float 0.05 -> CD CC 4C 3D
```
