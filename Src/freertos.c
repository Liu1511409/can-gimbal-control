/* USER CODE BEGIN Header */
/* ============================================================================
 * 【freertos.c 全文件白话总览】
 *
 * 这个文件只干一件事：把「要同时干的 3 件事」登记给操作系统，然后开机时
 * 由 main() 调用 MX_FREERTOS_Init() 创建它们、再启动调度器。
 *
 * 【什么是 FreeRTOS / 任务】
 *   单片机只有一个 CPU，同一瞬间只能干一件事。FreeRTOS 是个小型操作系统，
 *   它让 CPU 在几个「任务」之间飞快切换，快到看起来像同时在干几件事。
 *   每个任务就是一个「永远不返回的死循环 for(;;)」，循环末尾用 osDelay(n)
 *   主动歇 n 毫秒，把 CPU 让给别人 —— 不歇的话，低优先级任务会永远抢不到时间。
 *
 * 【本文件 4 段】
 *   ① include 与中文总说明（三任务的周期、优先级、栈为什么这么定）
 *   ② 三个任务句柄 + 函数原型声明
 *   ③ vApplicationGetIdleTaskMemory：给系统自带的空闲任务准备内存
 *   ④ MX_FREERTOS_Init：真正创建 3 个任务
 *   ⑤ 两个 __weak 空壳 + 姿态任务 StartINSTask 的真身
 *
 * 注意：本文件由 CubeMX 生成，自己写的代码要放进 USER CODE 保护框里。
 * ========================================================================== */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
/* FreeRTOS.h / task.h：操作系统内核与任务 API（临界区、任务控制等）
   main.h：芯片与 HAL 的总头文件
   cmsis_os.h：CMSIS-OS 封装层，osThreadDef / osThreadCreate / osDelay 都来自它，
               相当于给 FreeRTOS 套了一层统一说法，换别的 RTOS 也能用同一套写法。 */
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ins_task.h"
#include "gimbal_app.h"   /* 要用 g_imu_init_ok 判断陀螺仪有没有初始化成功 */

/* ===== 本文件通俗说明 =====
   FreeRTOS 就是让单片机「同时干几件事」的调度器，这里的「几件事」叫任务。
   本工程一共 3 个任务，各自循环的快慢由各自实现里的 osDelay(数字) 决定，
   数字单位是毫秒，数字越小跑得越勤：

     ① pid_count    电机控制   4 毫秒一次   实现在 my/pid_count.c
     ② USB_F        上位机通信 10 毫秒一次  实现在 my/USB_F.c
     ③ StartINSTask 姿态解算   1 毫秒一次   实现就在本文件末尾

   为什么这样定：
     · 电机控制 250Hz(4ms)：编码器通过 CAN 约 1ms 来一次数据，4ms 算一次
       既跟得上，又给别的任务留得出时间，是串级 PID 的常见节奏。
     · 上位机 100Hz(10ms)：串口 115200 波特率 1 秒最多送 11520 字节，
       一帧波形 40 字节，100Hz 只占 4000 字节/秒（三成带宽），稳；
       原来 2ms(500Hz) 要 20000 字节/秒，串口根本送不完。
     · 姿态解算 1kHz(1ms)：框架内部按 1kHz 设计（温控每 2 次跑一次 = 500Hz），
       且 EKF 的时间间隔 dt 是用 DWT 时钟实测的，任务稳定让出 CPU 即可。

   优先级：控制、通信是 Normal（普通），姿态解算是 BelowNormal（最低）。
     姿态角只用于显示和前馈，真正不能耽误的是电机控制，所以让控制优先。
   栈大小：控制 256 字、通信 1024 字、姿态 1024 字。
     控制任务要做两级 PID 和浮点运算，原来 128 字偏紧，已调到 256；
     姿态解算要跑四元数 EKF，给 1024 字。
*/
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
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* 三个「任务句柄」：可以理解成三个任务的工牌号。
   创建任务时系统会往里填一个编号，之后想暂停、恢复、删除某个任务就凭它找人。
   本工程创建完就没再用，但变量必须留着（osThreadCreate 的返回值要接住）。
   osThreadId 就是这个编号的类型名。 */
osThreadId PIDHandle;
osThreadId USBHandle;
osThreadId myTask03Handle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

/* 「函数原型声明」：先告诉编译器「有这三个函数，长这个样子，定义在别处」，
   这样本文件在上面就能调用它们，不用管真正的代码排在文件哪个位置。
   参数 void const * argument 是 FreeRTOS 统一要求的格式（一个用不上的参数）。 */
void pid_count(void const * argument);
void USB_F(void const * argument);
void StartINSTask(void const * argument);

/* 同样先声明创建函数。括号里是代码规范 MISRA 的注释，不是功能。 */
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
/* 空闲任务 = 系统自带的最低优先级任务，没别的事可做时 CPU 就跑它。
   本工程配置为「静态分配」：内存要我们提前准备好，不能让系统临时去申请。
   static 表示这两块内存只在本文件内可见，且在整个运行期一直存在。
     xIdleTaskTCBBuffer  任务控制块：记任务状态、优先级、栈位置的一张表
     xIdleStack[]        空闲任务用的栈，大小取系统规定的最小值
   下面这个函数由 FreeRTOS 在启动时自动调用，三个参数都是「带出结果的指针」：
   函数把准备好的地址与大小填回去，系统就拿到内存了。
   （两个星号 = 指针的指针，因为要修改的是「指针变量本身」。） */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * 【函数】MX_FREERTOS_Init —— 创建 3 个任务（由 main() 第 5 步调用）
  *
  * 参数：void。返回值：无。
  * 作用：调用三次 osThreadDef + osThreadCreate，把三个任务登记并创建出来。
  *       注意这里只是创建，创建完任务处于就绪状态，要等 osKernelStart()
  *       启动调度器后才真正开始跑。
  *
  * 【osThreadDef 的 5 个参数逐个解释】
  *   ① 任务名（PID / USB / myTask03）：给任务起个内部名字
  *   ② 函数入口：这个任务要循环执行的那个函数
  *   ③ 优先级：Normal / BelowNormal / AboveNormal……
  *      高优先级任务就绪时会抢先占用 CPU。这里姿态解算最低，
  *      因为它算出来的角度只用于显示和前馈，耽误一点不影响电机安全；
  *      真正不能耽误的是电机控制。
  *   ④ 实例数 0：CMSIS-OS 里 0 表示只创建 1 个实例（历史写法，照抄即可）
  *   ⑤ 栈大小：单位是「字」（本芯片 1 字 = 4 字节），不是字节！
  *      栈 = 任务干活时的临时桌面：局部变量、函数调用的现场都放这。
  *      控制任务给 256 字（约 1KB），因为它要跑两级 PID 和浮点运算，
  *      原来给 128 字偏紧，容易溢出导致 HardFault（莫名其妙死机）；
  *      通信和姿态各给 1024 字（约 4KB），姿态要跑四元数 EKF，用得多。
  *      栈给太小会踩坏别人的内存，给太大浪费 RAM，够用加余量即可。
  *
  * 【边界】osThreadCreate 返回 NULL 表示创建失败（内存不够），
  *         本工程没检查返回值；如果板子一启动就异常，可以往这里加判断。
  *
  * @brief  创建 3 个任务（CubeMX 生成，参数含义见上面那段中文说明）
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* ① 电机控制任务：普通优先级，栈 256 字。真身在 my/pid_count.c */
  osThreadDef(PID, pid_count, osPriorityNormal, 0, 256);
  PIDHandle = osThreadCreate(osThread(PID), NULL);   /* NULL = 不传参数给任务 */

  /* ② 上位机通信任务：普通优先级，栈 1024 字。真身在 my/USB_F.c */
  osThreadDef(USB, USB_F, osPriorityNormal, 0, 1024);
  USBHandle = osThreadCreate(osThread(USB), NULL);

  /* ③ 姿态解算任务：最低优先级，栈 1024 字。真身就在本文件末尾 */
  osThreadDef(myTask03, StartINSTask, osPriorityBelowNormal, 0, 1024);
  myTask03Handle = osThreadCreate(osThread(myTask03), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_pid_count */
/**
  * @brief  下面这两个是 CubeMX 自动生成的「空壳」(__weak)。
  *         真正干活的版本写在 my/pid_count.c 和 my/USB_F.c 里，
  *         链接时会自动用真版本覆盖这两个空壳。
  *         所以这里的 osDelay(1) 不会生效，不用改它，
  *         也不要往这里加代码 —— 加了也不会跑。
  *
  * 【__weak 白话】weak = 弱符号。可以想成「占位版 / 备用版」：
  *   CubeMX 先放一个空函数在这里，保证即使你没写对应文件也能编译过；
  *   一旦别处有同名且不带 weak 的「强版本」，链接器就自动选强版本。
  *   本工程 my/pid_count.c 和 my/USB_F.c 里的同名函数就是强版本。
  *   两个同名函数不会报错，正是因为其中一个是弱的。
  */
/* USER CODE END Header_pid_count */
__weak void pid_count(void const * argument)
{
  /* USER CODE BEGIN pid_count */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END pid_count */
}

/* USER CODE BEGIN Header_USB_F */
/**
* @brief Function implementing the USB thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_USB_F */
__weak void USB_F(void const * argument)
{
  /* USER CODE BEGIN USB_F */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END USB_F */
}

/* USER CODE BEGIN Header_StartINSTask */
/**
* @brief 姿态解算任务：读 BMI088、算四元数、得出横滚 / 俯仰 / 偏航角。
*        每 1 毫秒跑一次（理由见文件开头说明）。
*        陀螺仪没初始化成功时跳过，避免读到垃圾数据算出一堆假角度。
*/
/* USER CODE END Header_StartINSTask */
void StartINSTask(void const * argument)
{
  /* USER CODE BEGIN StartINSTask */
    /* INS_Init 只设置解算用的初始参数（四元数初值、噪声协方差等），
       不碰传感器，所以陀螺仪没成功也能安全调用。 */
    INS_Init();                 /* 初始化姿态解算参数，不读传感器，可以无条件调 */
    /* Infinite loop */
    for (;;)
    {
        /* 只有 BMI088 初始化成功才读传感器、跑 EKF。
           失败时若硬读，拿到的是没初始化的乱码，会算出一堆假角度，
           还会让 VOFA 上出现莫名其妙的曲线。 */
        if (g_imu_init_ok)      /* 0 = 陀螺仪没弄好，这次就不算姿态 */
        {
            INS_Task();
        }
        /* 歇 1 毫秒让出 CPU。EKF 内部用 DWT 实测真实间隔 dt，
           所以即使这一轮被别的任务稍微耽误，姿态计算仍然准确。 */
        osDelay(1);
    }
  /* USER CODE END StartINSTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
