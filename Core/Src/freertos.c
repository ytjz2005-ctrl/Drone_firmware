/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "queue.h"
#include "crsf_parse.h"
#include "usbd_cdc_if.h"
#include "icm42688_hal.h"
#include "ahrs_hal.h"
#include "ist8310.h"
#include "param_storage.h"
#include "controller.h"
#include "dshot.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TASK1_STACK_SIZE		128
#define TASK2_STACK_SIZE		512
#define TASK3_STACK_SIZE		256
#define TASK4_STACK_SIZE		1024

#define TASK1_PRIO		osPriorityLow1
#define TASK2_PRIO		osPriorityLow3
#define TASK3_PRIO		osPriorityLow2
#define TASK4_PRIO		osPriorityLow4  
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
TaskHandle_t	task1_handler;
TaskHandle_t	task2_handler;
TaskHandle_t	task3_handler;
TaskHandle_t	task4_handler;

QueueHandle_t queue_flight_state;    // 状态队列 (Task2 -> Task4)
QueueHandle_t queue_flight_setpoint; // 设定点队列 (Task3 -> Task4)

float gx, gy, gz;
float ax, ay, az;
float mx, my, mz;
/* USER CODE END Variables */
/* Definitions for DefaultTask */
osThreadId_t DefaultTaskHandle;
const osThreadAttr_t DefaultTask_attributes = {
  .name = "DefaultTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void task1(void *argument);
void task2(void *argument);
void task3(void *argument);
void task4(void *argument);
/* USER CODE END FunctionPrototypes */

void StartTask(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  need_calibration = 0;		// 校准加速度计、陀螺仪、磁力计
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

  /* Create the thread(s) */
  /* creation of DefaultTask */
  DefaultTaskHandle = osThreadNew(StartTask, NULL, &DefaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartTask */
/**
  * @brief  Function implementing the DefaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartTask */
void StartTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartTask */
  // 创建队列，深度为1，作为邮箱使用
  queue_flight_state = xQueueCreate(1, sizeof(FlightState_t));
  queue_flight_setpoint = xQueueCreate(1, sizeof(FlightSetpoint_t));
  
  // 检查创建是否成功
  if (queue_flight_state == NULL || queue_flight_setpoint == NULL) {
      // 错误处理，例如死循环或闪灯
      Error_Handler(); 
  }
	
  icm2_init();
  IST8310_INIT();
  imu_calib_init();
  AHRS_INIT();
  /* Infinite loop */
  for(;;)
  {
	taskENTER_CRITICAL();		//进入临界区（暂时退出调度器）

	/* 动态创建 */	
	xTaskCreate((TaskFunction_t         ) task1,
				(char *                 ) "task1",
				(configSTACK_DEPTH_TYPE ) TASK1_STACK_SIZE,
				(void *                 ) NULL,
				(UBaseType_t            ) TASK1_PRIO,
				(TaskHandle_t *         ) &task1_handler);
				
	xTaskCreate((TaskFunction_t         ) task2,
				(char *                 ) "task2",
				(configSTACK_DEPTH_TYPE ) TASK2_STACK_SIZE,
				(void *                 ) NULL,
				(UBaseType_t            ) TASK2_PRIO,
				(TaskHandle_t *         ) &task2_handler);
				
	xTaskCreate((TaskFunction_t         ) task3,
				(char *                 ) "task3",
				(configSTACK_DEPTH_TYPE ) TASK3_STACK_SIZE,
				(void *                 ) NULL,
				(UBaseType_t            ) TASK3_PRIO,
				(TaskHandle_t *         ) &task3_handler);
				
	xTaskCreate((TaskFunction_t         ) task4,
				(char *                 ) "task4",
				(configSTACK_DEPTH_TYPE ) TASK4_STACK_SIZE,
				(void *                 ) NULL,
				(UBaseType_t            ) TASK4_PRIO,
				(TaskHandle_t *         ) &task4_handler);
	
	taskEXIT_CRITICAL();		//退出临界区
				
	vTaskDelete(NULL);
  }
  /* USER CODE END StartTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* task1功能函数 - 指示灯 */
void task1(void *argument)
{
	static uint8_t num = 0;
	while(1)
	{
		if( num <= 6 ){
			HAL_GPIO_TogglePin( GPIOE, GPIO_PIN_3 );
			num++;
		}
		vTaskDelay(500);
	}
}
/* task2功能函数 - 姿态解算 */
void task2(void *argument)
{
	FlightState_t state_msg;
	while(1)
	{	
        icm42688_get_acc();
        icm42688_get_gyro();
//		ist8310_get_calibrated_data(&mx, &my, &mz);
        
        gx = icm42688_gyro_transition(icm42688_gyro_lpf.x) * AHRS_PI / 180.0f; // 转为弧度制
        gy = icm42688_gyro_transition(icm42688_gyro_lpf.y) * AHRS_PI / 180.0f;
        gz = icm42688_gyro_transition(icm42688_gyro_lpf.z) * AHRS_PI / 180.0f;
		
        ax = icm42688_acc_transition(icm42688_acc_lpf.x);
        ay = icm42688_acc_transition(icm42688_acc_lpf.y);
        az = icm42688_acc_transition(icm42688_acc_lpf.z);
		
//		usb_printf("%7.2f, %7.2f, %7.2f, %7.2f, %7.2f, %7.2f, %7.2f, %7.2f, %7.2f\r\n", 
//           gx, gy, gz, ax, ay, az, mx, my, mz);
		
		ahrs_update(gx, gy, gz, ax, ay, az, 0, 0, 0);
		usb_printf("%7.2f, %7.2f, %7.2f, %7.2f\r\n", current.q0, current.q1, current.q2, current.q3);
		
        // --- 数据打包与发送 ---
        state_msg.q0 = current.q0;
        state_msg.q1 = current.q1;
        state_msg.q2 = current.q2;
        state_msg.q3 = current.q3;
        state_msg.gx = gx;
        state_msg.gy = gy;
        state_msg.gz = gz;
        // 写入队列（覆盖模式），确保原子性
        xQueueOverwrite(queue_flight_state, &state_msg);
		
		vTaskDelay(1); // 1kHz
	}
}
/* task3功能函数 - 遥控器 */
void task3(void *argument)
{
    FlightSetpoint_t setpoint_msg;
	quaternion_t temp_current;
	
    // 状态机辅助变量
    uint8_t switch_armed_prev = 0; // 上一次的开关状态
    
    // 初始状态默认为上锁
    fc_state.is_armed = 0;
	while(1)
	{
		/* 测试遥控器通道数据 */
//		usb_printf("%d,%d,%d,%d,%d,%d,%d,%d\r\n",
//					CRSF_RX_packet.CH[0],CRSF_RX_packet.CH[1],
//					CRSF_RX_packet.CH[2],CRSF_RX_packet.CH[3],
//					CRSF_RX_packet.CH[4],CRSF_RX_packet.CH[5],
//					CRSF_RX_packet.CH[6],CRSF_RX_packet.CH[7]);
//		CRSF_Debug();
		
        // --- 获取当前开关状态 ---
        // 通道4: 191(上锁) -> 1792(解锁)
        // 设定阈值 997
        uint8_t switch_armed_now = (CRSF_RX_packet.CH[4] > ARM_THRESHOLD) ? 1 : 0;
        
        // 油门安全检查：只有当油门杆在低位时才允许处理解锁动作
        uint8_t throttle_safe = (CRSF_RX_packet.CH[2] < (RC_MIN + RC_THROTTLE_MIN_CHECK)) ? 1 : 0;

        // 处理油门数据
        // 将遥控器 [174, 1811] 映射到 [0.0, 1.0]
        int16_t raw_thr = CRSF_RX_packet.CH[2]; // CH2 是油门
        if (raw_thr < RC_MIN) raw_thr = RC_MIN;
        if (raw_thr > RC_MAX) raw_thr = RC_MAX;
        setpoint_msg.throttle = (float)(raw_thr - RC_MIN) / (float)(RC_MAX - RC_MIN);
		
        // --- 处理状态跳变 ---
        
        // 检测到：上锁 -> 解锁 (上升沿)
        if (switch_armed_now == 1 && switch_armed_prev == 0) {
            if (throttle_safe) {
                // 进入临界区，保护数据读取
                taskENTER_CRITICAL();
                // 快速复制全局变量 current 到局部变量 temp_current
                temp_current.q0 = current.q0;
                temp_current.q1 = current.q1;
                temp_current.q2 = current.q2;
                temp_current.q3 = current.q3;
                // 退出临界区
                taskEXIT_CRITICAL(); 
				// 将偏航角yaw更新为飞控当前状态
                reset_setpoint_to_current(&temp_current);
                
                fc_state.is_armed = 1;
                // usb_printf("ARMED!\r\n");
				HAL_GPIO_TogglePin( GPIOE, GPIO_PIN_3 );
            } else {
                // 油门不安全，拒绝解锁，保持上锁状态
                switch_armed_now = 0; // 强制视作未动作
                // usb_printf("ARM REJECTED: Throttle High\r\n");
            }
        }
        // 检测到：解锁 -> 上锁 (下降沿)
        else if (switch_armed_now == 0 && switch_armed_prev == 1) {
            fc_state.is_armed = 0;
            // usb_printf("DISARMED!\r\n");
			HAL_GPIO_TogglePin( GPIOE, GPIO_PIN_3 );
        }

        // 更新历史状态
        switch_armed_prev = switch_armed_now;
		
		calculate_setpoint(CRSF_RX_packet.CH);
		/* 测试遥控器通道映射效果 */
//		usb_printf("%7.2f, %7.2f, %7.2f, %7.2f\r\n", 
//					fc_state.target_quat.q0, 
//					fc_state.target_quat.q1, 
//					fc_state.target_quat.q2, 
//					fc_state.target_quat.q3);
		
        // --- 数据打包与发送 ---
        setpoint_msg.q0 = fc_state.target_quat.q0;
        setpoint_msg.q1 = fc_state.target_quat.q1;
        setpoint_msg.q2 = fc_state.target_quat.q2;
        setpoint_msg.q3 = fc_state.target_quat.q3;
		setpoint_msg.is_armed = fc_state.is_armed;

        // 写入队列（覆盖模式）
        xQueueOverwrite(queue_flight_setpoint, &setpoint_msg);
		
		vTaskDelay(2); // 500Hz
	}
}
/* task4功能函数 - 控制器 */
void task4(void *argument)
{
    FlightState_t current_state;
    FlightSetpoint_t target_setpoint;
    
	fc_init_pids();
	dshot_init(DSHOT600);
	
    // 初始化一个默认的目标值，防止一开始接收不到Task3数据时出错
    target_setpoint.q0 = 1.0f; 
    target_setpoint.q1 = 0.0f; 
    target_setpoint.q2 = 0.0f; 
    target_setpoint.q3 = 0.0f;
    target_setpoint.throttle = 0.0f;
    target_setpoint.is_armed = 0;
	
	while(1)
	{
        // 1. 等待传感器数据 (阻塞式)
        if (xQueueReceive(queue_flight_state, &current_state, portMAX_DELAY) == pdTRUE)
        {
            // 2. 获取最新的目标姿态 (非阻塞/Peek)
            xQueuePeek(queue_flight_setpoint, &target_setpoint, 0);
			if(target_setpoint.is_armed)
			{
				// 3. 执行控制算法 (PID)
				calculate_attitude_error(&current_state, &target_setpoint);
				control_loop(&current_state, &target_setpoint);
				// 测试打印
				// usb_printf("Ctrl: CurrQ0:%.2f TgtQ0:%.2f\r\n", current_state.q0, target_setpoint.q0);
			}
			else
			{
				// 上锁状态：重置PID积分，关电机
				pid_reset(&fc_state.pid_angle_roll);
				pid_reset(&fc_state.pid_angle_pitch);
				pid_reset(&fc_state.pid_angle_yaw);
				pid_reset(&fc_state.pid_rate_roll);
				pid_reset(&fc_state.pid_rate_pitch);
				pid_reset(&fc_state.pid_rate_yaw);
				
				fc_state.motor_out[0] = 0;
				fc_state.motor_out[1] = 0;
				fc_state.motor_out[2] = 0;
				fc_state.motor_out[3] = 0;
			}
        }
        else
        {
			// 超时保护
            fc_state.motor_out[0] = 0;
            fc_state.motor_out[1] = 0;
            fc_state.motor_out[2] = 0;
            fc_state.motor_out[3] = 0;
        }
		// 4. 更新电机数值
		motor_set_all();
	}
}
/* USER CODE END Application */

