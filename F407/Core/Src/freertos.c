/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "lwip.h"
#include "udp.h"
#include "string.h"
#include "mpu6050.h"
#include "st7789.h"
#include <stdio.h> 
#include <math.h> // 卡尔曼滤波需要用到 atan2 和 sqrt

extern I2C_HandleTypeDef hi2c1; 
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
struct udp_pcb *my_udp_pcb;
Kalman_t kalman_pitch;
Kalman_t kalman_roll;
/* USER CODE END Variables */
/* Definitions for ImuTask */
osThreadId_t ImuTaskHandle;
const osThreadAttr_t ImuTask_attributes = {
  .name = "ImuTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for GatewayTask */
osThreadId_t GatewayTaskHandle;
const osThreadAttr_t GatewayTask_attributes = {
  .name = "GatewayTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for DisplayTask */
osThreadId_t DisplayTaskHandle;
const osThreadAttr_t DisplayTask_attributes = {
  .name = "DisplayTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for UdpToCanQ */
osMessageQueueId_t UdpToCanQHandle;
const osMessageQueueAttr_t UdpToCanQ_attributes = {
  .name = "UdpToCanQ"
};
/* Definitions for CanToUdpQ */
osMessageQueueId_t CanToUdpQHandle;
const osMessageQueueAttr_t CanToUdpQ_attributes = {
  .name = "CanToUdpQ"
};
/* Definitions for ImuDataSem */
osSemaphoreId_t ImuDataSemHandle;
const osSemaphoreAttr_t ImuDataSem_attributes = {
  .name = "ImuDataSem"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void udp_receive_callback(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port) {
    if (p != NULL) {
        // 收到网络数据包，后续可以在这里使用 osMessageQueuePut 压入队列给 CAN 转发
        pbuf_free(p);
    }
}
/* USER CODE END FunctionPrototypes */

void StartImuTask(void *argument);
void StartGatewayTask(void *argument);
void StartDisplayTask(void *argument);

extern void MX_LWIP_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Create the semaphores(s) */
  /* creation of ImuDataSem */
  ImuDataSemHandle = osSemaphoreNew(1, 1, &ImuDataSem_attributes);

  /* Create the queue(s) */
  /* creation of UdpToCanQ */
  UdpToCanQHandle = osMessageQueueNew (16, sizeof(uint32_t), &UdpToCanQ_attributes);

  /* creation of CanToUdpQ */
  CanToUdpQHandle = osMessageQueueNew (16, sizeof(uint32_t), &CanToUdpQ_attributes);

  /* Create the thread(s) */
  /* creation of ImuTask */
  ImuTaskHandle = osThreadNew(StartImuTask, NULL, &ImuTask_attributes);

  /* creation of GatewayTask */
  GatewayTaskHandle = osThreadNew(StartGatewayTask, NULL, &GatewayTask_attributes);

  /* creation of DisplayTask */
  DisplayTaskHandle = osThreadNew(StartDisplayTask, NULL, &DisplayTask_attributes);
}

/* USER CODE BEGIN Header_StartImuTask */
/**
  * @brief  Function implementing the ImuTask thread.
  */
/* USER CODE END Header_StartImuTask */
void StartImuTask(void *argument)
{
  /* USER CODE BEGIN StartImuTask */
  
  // 1. 初始化 MPU6050
  if (MPU6050_Init(&hi2c1) != 0) {
      // 初始化失败处理
  }

  // 2. 初始化卡尔曼滤波器
  Kalman_Init(&kalman_pitch);
  Kalman_Init(&kalman_roll);

  // 清空可能残留的信号量
  osSemaphoreAcquire(ImuDataSemHandle, 0); 
  uint32_t last_time = osKernelGetTickCount();

  /* Infinite loop */
  for(;;)
  {
      // 3. 阻塞等待外部中断 (PE8 门铃)
      if (osSemaphoreAcquire(ImuDataSemHandle, osWaitForever) == osOK) 
      {
          uint32_t now = osKernelGetTickCount();
          float dt = (float)(now - last_time) / 1000.0f; // 计算时间差(秒)
          last_time = now;
          
          // 4. 极速读取 14 字节原始数据
          MPU6050_Read_All(&hi2c1);
          
          // 5. 获取互斥锁，进行解算并保护全局变量
          if(xSemaphoreTake(MPU6050_Mutex, portMAX_DELAY) == pdTRUE) 
          {
              // 算加速度计算初始角度
              float accel_pitch = atan2(MPU6050_Data.Accel_Y_RAW, sqrt(MPU6050_Data.Accel_X_RAW * MPU6050_Data.Accel_X_RAW + MPU6050_Data.Accel_Z_RAW * MPU6050_Data.Accel_Z_RAW)) * 180.0f / 3.14159265f;
              float accel_roll = atan2(-MPU6050_Data.Accel_X_RAW, MPU6050_Data.Accel_Z_RAW) * 180.0f / 3.14159265f;
              
              // 角速度量程±500°/s 对应的分辨率系数为 65.5 LSB/(°/s)
              float gyro_pitch_rate = MPU6050_Data.Gyro_X_RAW / 65.5f;
              float gyro_roll_rate  = MPU6050_Data.Gyro_Y_RAW / 65.5f;
              
              // 卡尔曼融合解算得出最终抗漂移姿态角
              MPU6050_Data.Kalman_Pitch = Kalman_GetAngle(&kalman_pitch, accel_pitch, gyro_pitch_rate, dt);
              MPU6050_Data.Kalman_Roll  = Kalman_GetAngle(&kalman_roll,  accel_roll,  gyro_roll_rate,  dt);
              
              xSemaphoreGive(MPU6050_Mutex);
          }
      }
  }
  /* USER CODE END StartImuTask */
}

/* USER CODE BEGIN Header_StartGatewayTask */
/**
* @brief Function implementing the GatewayTask thread.
*/
/* USER CODE END Header_StartGatewayTask */
void StartGatewayTask(void *argument)
{
  /* USER CODE BEGIN StartGatewayTask */
  
  // 1. 最高优先级的 GatewayTask 率先执行，安全初始化 LwIP
  MX_LWIP_Init();

  // 2. 配置 UDP
  ip_addr_t dest_ip;
  my_udp_pcb = udp_new();
  if (my_udp_pcb != NULL) {
      udp_bind(my_udp_pcb, IP_ADDR_ANY, 8080);
      udp_recv(my_udp_pcb, udp_receive_callback, NULL);
      IP4_ADDR(&dest_ip, 192, 168, 1, 10); 
      udp_connect(my_udp_pcb, &dest_ip, 8080);
  }

  uint32_t last_send_time = osKernelGetTickCount();

  /* Infinite loop */
  for(;;)
  {
      // 3. 定时发送以太网心跳数据测试
      if (osKernelGetTickCount() - last_send_time >= 1000) {
          last_send_time = osKernelGetTickCount();
          
          if (my_udp_pcb != NULL) {
              struct pbuf *p;
              char msg[] = "Hello from STM32 GatewayTask!\r\n";
              
              p = pbuf_alloc(PBUF_TRANSPORT, strlen(msg), PBUF_RAM);
              if (p != NULL) {
                  pbuf_take(p, msg, strlen(msg));
                  udp_send(my_udp_pcb, p);
                  pbuf_free(p);
              }
          }
      }
      
      // 延时让出 CPU，后续将被队列阻塞等待 (osMessageQueueGet) 替代
      osDelay(10);
  }
  /* USER CODE END StartGatewayTask */
}

/* USER CODE BEGIN Header_StartDisplayTask */
/**
* @brief Function implementing the DisplayTask thread.
*/
/* USER CODE END Header_StartDisplayTask */
void StartDisplayTask(void *argument)
{
  /* USER CODE BEGIN StartDisplayTask */
  
  // 1. 任务启动时初始化屏幕硬件
  LCD_Init();
  LCD_Fill(BLACK); 
  
  // 静态 UI
  LCD_ShowString_CN(10, 10, "F407 Gateway OK", GREEN, BLACK);
  LCD_ShowString_CN(10, 40, "Pitch:", CYAN, BLACK);
  LCD_ShowString_CN(10, 70, "Roll :", CYAN, BLACK);
  
  char disp_buf[32];
  float pitch = 0.0f;
  float roll = 0.0f;
  
  /* Infinite loop */
  for(;;)
  {
      // 2. 带超时机制尝试获取互斥锁读取数据（防止死锁）
      if(MPU6050_Mutex != NULL && xSemaphoreTake(MPU6050_Mutex, 10) == pdTRUE) {
          pitch = MPU6050_Data.Kalman_Pitch;
          roll  = MPU6050_Data.Kalman_Roll;
          xSemaphoreGive(MPU6050_Mutex);
      }
      
      // 3. 格式化并刷屏更新 (注意: Keil 需要在魔术棒中勾选 Use MicroLIB 才能使用 %f 打印浮点数)
      // 3. 提取角度 (使用局部变量，假设已通过互斥锁获取到了 pitch 和 roll)
      
      // ================= 处理 Pitch =================
      char p_sign = (pitch < 0) ? '-' : ' ';         // 1. 提取符号
      float p_abs = (pitch < 0) ? -pitch : pitch;    // 2. 取绝对值
      int p_val = (int)(p_abs * 10.0f + 0.5f);       // 3. 放大10倍，并加上 0.5 实现四舍五入
      
      int p_int = p_val / 10;                        // 整数部分
      int p_frac = p_val % 10;                       // 小数部分 (1位)
      
      // %c 打印符号, %3d 保证整数部分对齐, %1d 打印小数
      sprintf(disp_buf, "%c%3d.%1d ", p_sign, p_int, p_frac); 
      LCD_ShowString_CN(60, 40, disp_buf, YELLOW, BLACK);
      
      // ================= 处理 Roll =================
      char r_sign = (roll < 0) ? '-' : ' ';
      float r_abs = (roll < 0) ? -roll : roll;
      int r_val = (int)(r_abs * 10.0f + 0.5f);
      
      int r_int = r_val / 10;
      int r_frac = r_val % 10;
      
      sprintf(disp_buf, "%c%3d.%1d ", r_sign, r_int, r_frac);
      LCD_ShowString_CN(60, 70, disp_buf, YELLOW, BLACK);
      
      // 10 帧/秒的刷新率足矣，切勿频繁刷屏占用总线
      osDelay(100);
  }
  /* USER CODE END StartDisplayTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
