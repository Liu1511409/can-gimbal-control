# 第三方组件与代码归属声明

本仓库在 STM32CubeMX 生成代码与 RoboMaster 开源框架之上完成应用层二次开发。
**所有源文件内的版权头与作者署名均原样保留，未作删改。**
`LICENSE`（MIT）仅适用于 README「代码归属与许可」表中列为「本人实现 / 二次开发」的部分。

| 来源 / 许可 | 出现位置 | 处理方式 |
| --- | --- | --- |
| DJI RoboMaster 开源框架，`(C) COPYRIGHT 2019 DJI` | `application/CAN_receive.h` 等 | 保留版权头；注明来自 RoboMaster 开源框架 |
| STMicroelectronics，BSD-3-Clause（2017 / 2025 版权头） | `Src/can.c`、`Src/dma.c`、`Drivers/STM32F4xx_HAL_Driver/`、`Drivers/CMSIS/Device/` | 保留；由 STM32CubeMX 生成，按 ST 许可 |
| ARM CMSIS / CMSIS-DSP，Apache-2.0 | `Drivers/CMSIS/`、`MDK-ARM/ARM/*.lib` | 保留目录内原有许可证文件；工程实际只引用 `arm_cortexM4lf_math.lib`，大库未纳入仓库，需本地补齐 |
| FreeRTOS，MIT（Amazon / FreeRTOS 版权头） | `Middlewares/Third_Party/FreeRTOS/Source/` | 原 LICENSE 文件保留，按 MIT |
| Wang Hongxi，V2.0.0，2022-02-23 | `MDK-ARM/my/ins_task.c` 文件头 | 署名原样保留；为移植的开源姿态解算实现 |
| RoboMaster C 板官方 `19.gimbal_task` 例程 | `MDK-ARM/my/pid.c/.h`、`pid_count.c`、`application/CAN_receive.c/.h`、`ecd.c` 中的 PID 骨架、`gimbal_PID_t`、`get_motor_measure` 宏、`CAN_cmd_chassis(0x205~0x208)` 帧格式 | 对照移植 / 裁剪，接口与反馈源已按本工程适配；核查过程见 `docs/tuning-guide.md` |

## 归属分类

- **本人实现 / 二次开发**：`Src/main.c` 的 USER CODE 区、`MDK-ARM/my/pid_count.c`、`USB_F.c`、`ecd.c`、`gimbal_app.h`、`pid.c`/`pid.h` 的位置环部分、`application/CAN_receive.c` 的 `jis()` 与任务侧解码、上位机协议与在线整定链路、`tools/` 下的回归脚本与报告。
- **CubeMX / HAL 生成**：`Src/*.c`（除 main.c USER 区）、`Inc/*.h`、`Drivers/`、`Middlewares/`。
- **开源框架移植**：`MDK-ARM/my/ins_task.c`、`QuaternionEKF.c`、`kalman_filter.c`、`BMI088driver.c`、`BMI088Middleware.c`、`bsp_dwt.c`、`user_lib.c`、`controller.c`，`application/CAN_receive.h`、`bsp/boards/bsp_can.c`。

若任一第三方组件要求以不同方式署名或提供源码，请以其原始许可文本为准。
