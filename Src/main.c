
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2019 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "can.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_can.h"        /* CAN 总线底层配置（过滤器、启动） */
#include "CAN_receive.h"    /* 电机数据结构体、CAN 收发函数声明、ID 编号 */
#include "pid.h"            /* PID 算法的数据结构和函数声明 */
#include "stdlib.h"         /* C 标准库：本工程主要用它的基础类型 */
#include "ecd.h"            /* 角度 <-> 编码器刻度换算函数声明 */
#include "string.h"         /* memcpy / memcmp / memset：成块复制、比较、清零 */
#include "BMI088driver.h"   /* BMI088 陀螺仪驱动和 IMU_Data_t 结构体 */
#include "bsp_dwt.h"        /* DWT 高精度计时器，给姿态解算提供 dt */
#include "gimbal_app.h"     /* 本工程自建的共享变量清单与常量定义 */
#include "FreeRTOS.h"       /* 操作系统内核：临界区等 */
#include "task.h"           /* 任务相关 API：taskENTER_CRITICAL 等 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

fp32 g_speed_kp = 1000.0f, g_speed_ki = 36.0f, g_speed_kd = 0.0f;  /* 速度环：比例/积分/微分 */
fp32 g_pos_kp   = 30.0f,   g_pos_ki   = 0.0f,  g_pos_kd   = 0.05f;  /* 位置环：比例/积分/微分 */


fp32 g_target_angle_deg = 0.0f;   /* 【度】上位机要求转到的角度；也发给 VOFA 显示 */
fp32 g_target_ecd       = 0.0f;   /* 【编码器刻度 0~8190】由上面角度换算，位置环的目标 */
fp32 g_speed_ref        = 0.0f;   /* 位置环的输出 = 速度环该追的目标转速 */
fp32 g_current_ref      = 0.0f;   /* 速度环的输出 = 最终发给电机的电流指令 */
fp32 g_gyro_damp_gain   = 0.0f;   /* 陀螺仪前馈阻尼强弱；0 = 关闭（默认，行为完全不变） */
int  g_current_limit    = 15000;  /* 电流限幅：绝对值不许超过它，防止过流烧电机 */


pid_type_def  g_speed_pid;   /* 速度环账本：存最近 3 次误差、积分、上次输出 */
gimbal_PID_t  g_pos_pid;     /* 位置环账本：多了「最短路径跨零」用的字段 */


volatile uint8_t g_motor_output_enable = 0;  /* 0=禁止下发电流；上位机发 0xA5 后置 1 */
volatile uint8_t g_zero_return_pending = 0;  /* 刚使能时置 1，控制任务把目标角清零一次再清掉它 */
volatile uint8_t g_vofa_stream_state   = 0;  /* 收 "success" 在 1/2 间切换：1 发波形，2 停发 */
volatile uint8_t g_imu_init_ok         = 0;  /* BMI088 初始化成功=1；失败=0，此时姿态任务和前馈都不读它 */



uint8_t          g_uart_rx_buf[APP_UART_FRAME_LEN] = {0};  /* DMA 硬件直接写入的原始缓冲 */
volatile uint8_t g_uart_frame_pending = 0;                 /* 1 = 有一帧等着任务处理（相当于举手） */
uint8_t          g_uart_frame[APP_UART_FRAME_LEN] = {0};  /* 帧的副本，防止被下一帧冲掉 */
volatile uint8_t g_uart_frame_len = 0;                    /* 这一帧实际收到几个字节（可能不足 7） */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


void app_uart_frame_process(void)
{
    
    uint8_t frame[APP_UART_FRAME_LEN];  /* 从共享区复制出来的这一帧，最多 7 字节 */
    uint8_t len;                        /* 这一帧实际收到几个字节 */
    fp32    value;                      /* 从帧中间 4 字节拼回的小数：角度或某个 PID 参数 */

    
    taskENTER_CRITICAL();
    len = g_uart_frame_len;
    memcpy(frame, g_uart_frame, APP_UART_FRAME_LEN);
    g_uart_frame_pending = 0;
    taskEXIT_CRITICAL();

    if ((len == APP_IMU_STREAM_KEY_LEN) &&
        (memcmp(frame, APP_IMU_STREAM_KEY, APP_IMU_STREAM_KEY_LEN) == 0))
    {
        g_vofa_stream_state++;
        if (g_vofa_stream_state > 2)
        {
            g_vofa_stream_state = 1;
        }
        return;
    }

    if ((len != APP_UART_FRAME_LEN) ||
        (frame[0] != APP_FRAME_HEAD) || (frame[6] != APP_FRAME_TAIL))
    {
        return;
    }

  
    memcpy(&value, &frame[2], sizeof(fp32));

   
    if (!((value >= APP_PARAM_VALUE_MIN) && (value <= APP_PARAM_VALUE_MAX)))
    {
        return;
    }

   
    switch (frame[1])
    {
        case APP_CMD_SET_ANGLE:
            /* 0xA1 设目标角：既存「度」给 VOFA 显示，
               又调用 angleToMotor 换算成编码器刻度给位置环当目标。 */
            g_target_angle_deg = value;
            g_target_ecd = angleToMotor(value);
            break;
        case APP_CMD_SPEED_KP:
            /* 0xA2 / 0xA3 / 0xA4 在线调参：只改旋钮数字，不清空 PID 积分账本，
               所以控制任务下一周期重装参数时输出不会突然跳一下。 */
            g_speed_kp = value;
            break;
        case APP_CMD_SPEED_KI:
            g_speed_ki = value;
            break;
        case APP_CMD_POS_KP:
            g_pos_kp = value;
            break;
        case APP_CMD_SPEED_KD:
            g_speed_kd = value;
            break;
        case APP_CMD_POS_KD:
            /* 0xA7 改位置环阻尼：修正后 kd 按 rad/s 标定。
               上板时从 0 慢慢加，越加越稳就对了；越加越晃就把值取负再试。 */
            g_pos_kd = value;
            break;
        case APP_CMD_POS_KI:
            g_pos_ki = value;
            break;
        case APP_CMD_MOTOR_ENABLE:
            /* 0xA5 电机总开关：夹带 3.0 打开、0.0 关闭。
               这是安全措施：上电默认不使能，必须电脑明确发令才给电机电流。 */
            if (value == APP_MOTOR_ON_VALUE)
            {
                g_motor_output_enable = 1;
                g_zero_return_pending = 1;  /* 由控制任务在下发前归零一次 */
            }
            else if (value == APP_MOTOR_OFF_VALUE)
            {
                g_motor_output_enable = 0;
            }
            break;
        case APP_CMD_GYRO_DAMP:
            /* 0xA6 两项功能的整合点：设置陀螺仪前馈阻尼的强弱。
               默认 0 表示完全关闭、行为与改动前一致；非 0 时 IMU 才参与控制。
               单位可理解为「每一 rad/s 的底板角速度，换算成多少电流去顶住」，
                */
            g_gyro_damp_gain = value;
            break;
        default:
            break;
    }
}
/* USER CODE END 0 */


int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/


  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */


  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_USART1_UART_Init();
  MX_SPI1_Init();
  MX_TIM10_Init();
  /* USER CODE BEGIN 2 */
  

  /*  CAN 过滤器：CAN 总线上会有很多帧，硬件过滤器只放行我们关心的 ID，
     不相关的帧直接被硬件丢掉，不打扰 CPU。 */
  can_filter_init();

  /*把两个 PID 账本清零：上电时内存里是随机值，
     不清零会让第一次计算带上一堆莫名其妙的历史误差，电机可能猛地一冲。 */
  PID_clear(&g_speed_pid);
  gimbal_PID_clear(&g_pos_pid);

  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, g_uart_rx_buf, sizeof(g_uart_rx_buf));
  __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);

  
  DWT_Init(168);


  {
      uint8_t imu_retry;                        /* 已经试了几次 */
      uint8_t imu_error = BMI088_NO_ERROR;      /* 最近一次的初始化结果 */

      for (imu_retry = 0; imu_retry < APP_BMI088_INIT_RETRY; ++imu_retry)
      {
         
          imu_error = BMI088_init(&hspi1, 1);
          if (imu_error == BMI088_NO_ERROR)
          {
              break;                            /* 成功，不用再试 */
          }
          HAL_Delay(APP_BMI088_RETRY_DELAY_MS); /* 等 100 毫秒让传感器稳一稳 */
      }
    
      g_imu_init_ok = (imu_error == BMI088_NO_ERROR) ? 1U : 0U;
  }

  /* USER CODE END 2 */

  
  MX_FREERTOS_Init();

 
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {


		
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
     
    

  }
  /* USER CODE END 3 */
}


void SystemClock_Config(void)
{

  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  
  
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
 
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  /* 把表交给 HAL 库去真正写寄存器。返回值不是 HAL_OK 说明失败，进错误处理。 */
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  /* 填「总线分频」这张表：系统时钟取自 PLL，三条总线各自按上面说的分频。 */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  /* 第二个参数 FLASH_LATENCY_5 是 Flash 等待周期数，和 168MHz 配套。 */
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    
    if (huart->Instance != USART1)
    {
        return;
    }

   
    if (Size <= APP_UART_FRAME_LEN)
    {
        /* 先清空影子缓冲，避免短帧尾部残留上一帧字节干扰解析 */
        memset(g_uart_frame, 0, sizeof(g_uart_frame));
        memcpy(g_uart_frame, g_uart_rx_buf, Size);
        g_uart_frame_len = (uint8_t)Size;
        g_uart_frame_pending = 1;
    }

    
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, g_uart_rx_buf, sizeof(g_uart_rx_buf));
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}
/* USER CODE END 4 */


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM2)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}


void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */

  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * 【函数】assert_failed —— 参数断言失败时报告「哪个文件第几行」
  *
  * 只有定义了 USE_FULL_ASSERT（开启完整参数检查）时这个函数才会被编进来，
  * 见本文件最后的 #ifdef。平时默认不开启，所以它一般不参与运行。
  * 参数：file = 出错的源文件名；line = 出错的行号。返回值：无。
  * 边界：同样是空实现，仅占位；调试时可在框内加打印。
  *
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
