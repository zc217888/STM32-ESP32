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
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

#include "gpio.h"
#include "usart.h"
#include "dht11.h"
#include "atgm336h.h"
#include "oled_driver.h"
#include "adxl345.h"
#include "ldr.h"
#include "fatfs.h"
#include "rtc.h"
#include "spi.h"
#include "24cxx.h"
#include "protocol.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct {
  uint16_t year;
  uint8_t month;
  uint8_t day;
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
} TimeInfo_t;

typedef struct {
  uint8_t  temp;
  uint8_t  humi;
  int32_t  adc;
  uint32_t tick;
} SensorData_t;

typedef struct {
  uint8_t type;
  uint8_t temp;
  uint8_t humi;
  uint8_t ldr_state;
  float   adxl_x;
  float   adxl_y;
  float   adxl_z;
  float   gps_lat;
  float   gps_lon;
  float   gps_speed;
  uint8_t gps_valid;
} SensorLogData_t;

typedef struct {
  uint8_t   magic;
  uint32_t  run_count;
  uint8_t   screen_brightness;
  uint32_t  screen_off_time;
  uint8_t   screen_state;
  uint32_t  screen_on_time;
  uint32_t  screen_off_interval;
  uint8_t   screen_blink_mode;
  uint8_t   sensor_dht;
  uint8_t   sensor_adxl;
  uint8_t   sensor_ldr;
  uint8_t   sensor_gps;
  int16_t   temp_compensation;
  int16_t   humi_compensation;
  TimeInfo_t last_poweroff_time;
  uint8_t   last_error_code;
  uint8_t   last_work_state;
  uint16_t  sample_interval;
  uint8_t   config_version;
} SystemConfig_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define OLED_EVENT_UPDATE (1U << 0)
#define GPS_DEBUG_PRINT_ALL_NMEA 0

/* EEPROM 配置区地址映射 (24C02, 连续地址布局) */
#define EEPROM_MAGIC              0x5D
#define EEPROM_CONFIG_VERSION     1

#define EEPROM_ADDR_MAGIC         0x0000
#define EEPROM_ADDR_RUN_COUNT     0x0001
#define EEPROM_ADDR_BRIGHTNESS    0x0005
#define EEPROM_ADDR_SCREEN_OFF_TIME     0x0006
#define EEPROM_ADDR_SCREEN_STATE        0x000A
#define EEPROM_ADDR_SCREEN_ON_TIME      0x000B
#define EEPROM_ADDR_SCREEN_OFF_INTERVAL 0x000F
#define EEPROM_ADDR_SCREEN_BLINK_MODE   0x0013
#define EEPROM_ADDR_SENSOR_DHT          0x0014
#define EEPROM_ADDR_SENSOR_ADXL         0x0015
#define EEPROM_ADDR_SENSOR_LDR          0x0016
#define EEPROM_ADDR_SENSOR_GPS          0x0017
#define EEPROM_ADDR_TEMP_COMP           0x0018
#define EEPROM_ADDR_HUMI_COMP           0x001A
#define EEPROM_ADDR_LAST_TIME           0x001C
#define EEPROM_ADDR_ERROR_CODE          0x0023
#define EEPROM_ADDR_WORK_STATE          0x0024
#define EEPROM_ADDR_SAMPLE_INTERVAL     0x0025
#define EEPROM_ADDR_VERSION             0x0027

/* 日志类型定义 */
#define SENSOR_LOG_DHT   1
#define SENSOR_LOG_LDR   2
#define SENSOR_LOG_ADXL  3
#define SENSOR_LOG_GPS   4
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* 队列/事件对象 (用于 OLED 和日志) */
osMessageQueueId_t sensorQueueHandle;
osMessageQueueId_t csvDataQueueHandle;
osEventFlagsId_t oledEventHandle;

/* 串口命令解析缓存 (USART1) */
uint8_t uart1_rx_byte = 0;
volatile uint8_t uart1_cmd_len = 0;
volatile uint32_t uart1_last_rx_tick = 0;
char uart1_cmd_buf[64] = {0};

/* 全局配置 (EEPROM/文件同步) */
SystemConfig_t g_config = {0};
volatile uint8_t config_sync_needed = 0;


/* USER CODE END Variables */
/* Definitions for Task_OLED */
osThreadId_t Task_OLEDHandle;
const osThreadAttr_t Task_OLED_attributes = {
  .name = "Task_OLED",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Task_DHT */
osThreadId_t Task_DHTHandle;
const osThreadAttr_t Task_DHT_attributes = {
  .name = "Task_DHT",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Task_GPS */
osThreadId_t Task_GPSHandle;
const osThreadAttr_t Task_GPS_attributes = {
  .name = "Task_GPS",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Task_ADXL */
osThreadId_t Task_ADXLHandle;
const osThreadAttr_t Task_ADXL_attributes = {
  .name = "Task_ADXL",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Task_ldr */
osThreadId_t Task_ldrHandle;
const osThreadAttr_t Task_ldr_attributes = {
  .name = "Task_ldr",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Task_Storage */
osThreadId_t Task_StorageHandle;
const osThreadAttr_t Task_Storage_attributes = {
  .name = "Task_Storage",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Task_set */
osThreadId_t Task_setHandle;
const osThreadAttr_t Task_set_attributes = {
  .name = "Task_set",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow1,
};
/* Definitions for Task_WIFI */
osThreadId_t Task_WIFIHandle;
const osThreadAttr_t Task_WIFI_attributes = {
  .name = "Task_WIFI",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for myQueue01 */
osMessageQueueId_t myQueue01Handle;
const osMessageQueueAttr_t myQueue01_attributes = {
  .name = "myQueue01"
};
/* Definitions for myMutexW25Q128 */
osMutexId_t myMutexW25Q128Handle;
const osMutexAttr_t myMutexW25Q128_attributes = {
  .name = "myMutexW25Q128"
};
/* Definitions for myMutextransmit */
osMutexId_t myMutextransmitHandle;
const osMutexAttr_t myMutextransmit_attributes = {
  .name = "myMutextransmit"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void ProcessCommand(char *cmd_buf);
static void LogQueuePutOrDropOldest(const SensorLogData_t *data, const char *tag);
static uint8_t RTC_WeekdayFromDate(uint16_t year, uint8_t month, uint8_t day);
static uint32_t RecoverLastLogIndex(const char *path);
static uint8_t RecoverTimeFromCSV(const char *path, TimeInfo_t *time_info);
static uint8_t Config_LoadFromFile(void);
static void Config_LoadFromEEPROM(void);
static void Config_SaveToEEPROM(void);
static void Config_SavePoweroffTime(void);
static void Config_SaveErrorCode(uint8_t error_code);
static void Config_SaveWorkState(uint8_t state);
static void Config_UpdateRunCount(void);
static void SyncConfigToFile(void);
static void Config_Init(void);



/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);
void StartTask04(void *argument);
void StartTask05(void *argument);
void StartTask06(void *argument);
void StartTask07(void *argument);
void StartTask08(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of myMutexW25Q128 */
  myMutexW25Q128Handle = osMutexNew(&myMutexW25Q128_attributes);

  /* creation of myMutextransmit */
  myMutextransmitHandle = osMutexNew(&myMutextransmit_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of myQueue01 */
  myQueue01Handle = osMessageQueueNew (16, sizeof(uint16_t), &myQueue01_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  sensorQueueHandle = osMessageQueueNew(2, sizeof(SensorData_t), NULL);
  csvDataQueueHandle = osMessageQueueNew(64, sizeof(SensorLogData_t), NULL);


  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Task_OLED */
  Task_OLEDHandle = osThreadNew(StartDefaultTask, NULL, &Task_OLED_attributes);

  /* creation of Task_DHT */
  Task_DHTHandle = osThreadNew(StartTask02, NULL, &Task_DHT_attributes);

  /* creation of Task_GPS */
  Task_GPSHandle = osThreadNew(StartTask03, NULL, &Task_GPS_attributes);

  /* creation of Task_ADXL */
  Task_ADXLHandle = osThreadNew(StartTask04, NULL, &Task_ADXL_attributes);

  /* creation of Task_ldr */
  Task_ldrHandle = osThreadNew(StartTask05, NULL, &Task_ldr_attributes);

  /* creation of Task_Storage */
  Task_StorageHandle = osThreadNew(StartTask06, NULL, &Task_Storage_attributes);

  /* creation of Task_set */
  Task_setHandle = osThreadNew(StartTask07, NULL, &Task_set_attributes);

  /* creation of Task_WIFI */
  Task_WIFIHandle = osThreadNew(StartTask08, NULL, &Task_WIFI_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  oledEventHandle = osEventFlagsNew(NULL);
  
  AT24CXX_Init();
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the Task_OLED thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  uint8_t key_last_state = 1;
  
  // 加载配置
  Config_LoadFromEEPROM();
  
  // 更新运行计数
  Config_UpdateRunCount();
  
  // 若RTC掉电（备份寄存器无效），用EEPROM中的时间恢复
  if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1) != 0x32F2U)
  {
    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};

    if (g_config.last_poweroff_time.year >= 2000 && g_config.last_poweroff_time.year <= 2099 &&
        g_config.last_poweroff_time.month >= 1 && g_config.last_poweroff_time.month <= 12 &&
        g_config.last_poweroff_time.day >= 1 && g_config.last_poweroff_time.day <= 31 &&
        g_config.last_poweroff_time.hour <= 23 && g_config.last_poweroff_time.minute <= 59 &&
        g_config.last_poweroff_time.second <= 59)
    {
      sTime.Hours = g_config.last_poweroff_time.hour;
      sTime.Minutes = g_config.last_poweroff_time.minute;
      sTime.Seconds = g_config.last_poweroff_time.second;
      sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
      sTime.StoreOperation = RTC_STOREOPERATION_RESET;

      sDate.Year = (uint8_t)(g_config.last_poweroff_time.year - 2000);
      sDate.Month = g_config.last_poweroff_time.month;
      sDate.Date = g_config.last_poweroff_time.day;
      sDate.WeekDay = RTC_WeekdayFromDate(g_config.last_poweroff_time.year,
                                          g_config.last_poweroff_time.month,
                                          g_config.last_poweroff_time.day);

      if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) == HAL_OK &&
          HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN) == HAL_OK)
      {
        HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0x32F2U);
        char msg[100];
        sprintf(msg, "[Config] RTC restored from EEPROM: %04u-%02u-%02u %02u:%02u:%02u\r\n",
                g_config.last_poweroff_time.year, g_config.last_poweroff_time.month, g_config.last_poweroff_time.day,
                g_config.last_poweroff_time.hour, g_config.last_poweroff_time.minute, g_config.last_poweroff_time.second);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
    }
  }

  
  uint32_t key_count = 0;
  SensorData_t latest_data = {0};
  GPS_Data_t last_gps = {0};
  uint8_t gps_has_fix = 0;

  // OLED 初始化
  OLED_Init();
  OLED_Clear();
  OLED_Refresh();

  // 启动 USART1 中断接收（单字节接收模式）
  HAL_UART_Receive_IT(&huart1, &uart1_rx_byte, 1);

  /* Infinite loop */
  for(;;)
  {
    // 1. 检查串口命令超时（中断接收模式）
    if (uart1_cmd_len > 0 && (HAL_GetTick() - uart1_last_rx_tick) > 300U)
    {
      // 超时，处理命令
      uart1_cmd_buf[uart1_cmd_len] = '\0';
      ProcessCommand(uart1_cmd_buf);
      uart1_cmd_len = 0;
    }

    // 2. 按键计数（下降沿触发）

    uint8_t key_now = HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin);
    if (key_last_state == 1 && key_now == 0)
    {
      key_count++;
      char msg[50];
      sprintf(msg, "KEY0 count: %lu\r\n", key_count);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
    key_last_state = key_now;

    // 3. 等待传感器数据更新并刷新 OLED
    uint32_t flags = osEventFlagsWait(oledEventHandle, OLED_EVENT_UPDATE, osFlagsWaitAny, 10);
    if ((flags & OLED_EVENT_UPDATE) != 0U)
    {
      // 取出最新数据（队列长度小，直接读一条即可）
      if (osMessageQueueGet(sensorQueueHandle, &latest_data, NULL, 0) == osOK)
      {
        // 清屏后重绘，避免残影/字形异常
        OLED_Clear();

        // GPS 数据：有定位就更新缓存，无定位则显示上一次
        if (g_gps_data.isValid)
        {
          last_gps = g_gps_data;
          gps_has_fix = 1;
        }

        char gps_line1[20];
        char gps_line2[20];
        if (gps_has_fix)
        {
          sprintf(gps_line1, "gps %.5f", last_gps.latitude);
          sprintf(gps_line2, "gps %.5f", last_gps.longitude);
        }
        else
        {
          sprintf(gps_line1, "gps ----");
          sprintf(gps_line2, "gps ----");
        }

        // GPS 显示（上下两行）
        OLED_ShowString(0, 0, gps_line1);
        OLED_ShowString(0, 32, gps_line2);

        // 显示温度
        OLED_ShowString(0, 16, "temp");
        char temp_str[6];
        sprintf(temp_str, "%dC", latest_data.temp);
        OLED_ShowString(4 * 8, 16, temp_str);

        // 显示湿度（修正为 humi）
        OLED_ShowString(8 * 8, 16, "humi");
        char humi_str[6];
        sprintf(humi_str, "%d%%", latest_data.humi);
        OLED_ShowString(12 * 8, 16, humi_str);

        // 显示光敏电阻（DO 状态 0/1）
        OLED_ShowString(0, 48, "ldr");
        char ldr_str[4];
        uint32_t ldr_state = (latest_data.adc != 0) ? 1U : 0U;
        sprintf(ldr_str, "%lu", ldr_state);
        OLED_ShowString(4 * 8, 48, ldr_str);


        OLED_Refresh();
      }
    }

    osDelay(10);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the Task_DHT thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
  uint32_t last_read_tick = 0;
  uint8_t temp = 0;
  uint8_t humi = 0;
  uint8_t last_temp = 0;
  uint8_t last_humi = 0;
  uint8_t has_valid_dht = 0;
  uint8_t sensor_enabled_last = 0;
  uint8_t disabled_sent_once = 0;

  /* Infinite loop */
  for(;;)
  {
    uint8_t sensor_enabled = g_config.sensor_dht ? 1U : 0U;
    if (!sensor_enabled)
    {
      if (sensor_enabled_last)
      {
        char msg[60];
        sprintf(msg, "[DHT] Disabled by config\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      sensor_enabled_last = 0;

      if (!disabled_sent_once || (HAL_GetTick() - last_read_tick >= 8000))
      {
        last_read_tick = HAL_GetTick();

        // 从 myQueue01 读取最新的 LDR DO 状态
        uint16_t ldr_state = 0;
        osMessageQueueGet(myQueue01Handle, &ldr_state, NULL, 0);

        // 发送占位数据到队列，通知 OLED 刷新
        SensorData_t data = {
          .temp = 0,
          .humi = 0,
          .adc = (int32_t)ldr_state,
          .tick = HAL_GetTick()
        };
        osMessageQueuePut(sensorQueueHandle, &data, 0, 0);
        osEventFlagsSet(oledEventHandle, OLED_EVENT_UPDATE);
      }

      disabled_sent_once = 1;
      osDelay(200);
      continue;
    }

    if (!sensor_enabled_last)
    {
      DHT11_Init();
      has_valid_dht = 0;
      sensor_enabled_last = 1;
      disabled_sent_once = 0;
    }


    if (HAL_GetTick() - last_read_tick >= 8000)

    {
      last_read_tick = HAL_GetTick();

      uint8_t dht_result = DHT11_Read_Data(&temp, &humi);
      if (dht_result == 0)
      {
        // 应用温度补偿
        int16_t compensated_temp = temp * 10 + g_config.temp_compensation;
        last_temp = (compensated_temp >= 0) ? (compensated_temp / 10) : 0;
        
        // 应用湿度补偿
        int16_t compensated_humi = humi * 10 + g_config.humi_compensation;
        last_humi = (compensated_humi >= 0 && compensated_humi <= 1000) ? (compensated_humi / 10) : 0;
        
        has_valid_dht = 1;
      }
      else
      {
        char msg[60];
        sprintf(msg, "DHT11 Read Error (Code: %d)\r\n", dht_result);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }

      // 从 myQueue01 读取最新的 LDR DO 状态
      uint16_t ldr_state = 0;
      osMessageQueueGet(myQueue01Handle, &ldr_state, NULL, 0);

      // 发送到队列，通知 OLED 刷新
      SensorData_t data = {
        .temp = has_valid_dht ? last_temp : 0,
        .humi = has_valid_dht ? last_humi : 0,
        .adc = (int32_t)ldr_state,
        .tick = HAL_GetTick()
      };
      osMessageQueuePut(sensorQueueHandle, &data, 0, 0);
      osEventFlagsSet(oledEventHandle, OLED_EVENT_UPDATE);

      // 记录 DHT11 + LDR 数据到日志队列
      SensorLogData_t log_data = {0};
      log_data.type = SENSOR_LOG_DHT;
      log_data.temp = data.temp;
      log_data.humi = data.humi;
      log_data.ldr_state = ldr_state;
      LogQueuePutOrDropOldest(&log_data, "DHT");


      // 串口打印（调试）
      char msg[90];


      sprintf(msg, "Temp: %dC, Humi: %d%%, LDR_DO: %u\r\n",
              data.temp, data.humi, (unsigned int)ldr_state);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }

    osDelay(20);
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the Task_GPS thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  /* USER CODE BEGIN StartTask03 */
  uint32_t last_print = 0;
  uint32_t last_nmea_print = 0;
  uint32_t last_nmea_count = 0;
  GPS_Data_t last_valid = {0};
  uint8_t has_fix = 0;
  uint8_t fix_confirm_count = 0;
  uint8_t sensor_enabled_last = 0;

  /* Infinite loop */
  for(;;)
  {
    uint8_t sensor_enabled = g_config.sensor_gps ? 1U : 0U;
    if (!sensor_enabled)
    {
      if (sensor_enabled_last)
      {
        char msg[60];
        sprintf(msg, "[GPS] Disabled by config\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      sensor_enabled_last = 0;
      has_fix = 0;
      osDelay(200);
      continue;
    }

    if (!sensor_enabled_last)
    {
      ATGM336H_Init(&huart3);
      sensor_enabled_last = 1;
      last_print = HAL_GetTick();
      has_fix = 0;
    }

    // 周期性处理 GPS 缓冲区
    ATGM336H_Process();

    // 使用解析数据（每 8000ms 打印一次）
    if (HAL_GetTick() - last_print > 8000)

    {
      if (g_gps_data.isValid)
      {
        last_valid = g_gps_data;
        has_fix = 1;
        char msg[100];
        sprintf(msg, "GPS: %.6f, %.6f, Speed: %.1f\r\n",
                g_gps_data.latitude,
                g_gps_data.longitude,
                g_gps_data.speed);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
          fix_confirm_count = 0; // Reset counter if data is invalid
      }

      if (!g_gps_data.isValid && has_fix)
      {
        char msg[120];
        sprintf(msg, "GPS(last): %.6f, %.6f, Speed: %.1f\r\n",
                last_valid.latitude,
                last_valid.longitude,
                last_valid.speed);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        char msg[50];
        sprintf(msg, "Waiting for GPS fix...\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }

      // 记录 GPS 数据到日志队列
      SensorLogData_t log_data = {0};
      log_data.type = SENSOR_LOG_GPS;
      if (g_gps_data.isValid)
      {
        log_data.gps_lat = (float)g_gps_data.latitude;
        log_data.gps_lon = (float)g_gps_data.longitude;
        log_data.gps_speed = g_gps_data.speed;
        log_data.gps_valid = 1;
      }
      LogQueuePutOrDropOldest(&log_data, "GPS");


      last_print = HAL_GetTick();
    }



    /*
    // 打印原始 NMEA 数据（每 1000ms）
    if (HAL_GetTick() - last_nmea_print > 1000)
    {
      if (strlen(g_last_nmea_data) > 0)
      {
        char msg[200];
        sprintf(msg, "GPS Raw: %s\r\n", g_last_nmea_data);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      last_nmea_print = HAL_GetTick();
    }
    */

#if GPS_DEBUG_PRINT_ALL_NMEA
    // 逐行打印所有 NMEA（调试用）
    if (g_nmea_line_count != last_nmea_count)
    {
      last_nmea_count = g_nmea_line_count;
      if (strlen(g_last_nmea_data) > 0)
      {
        char msg[200];
        sprintf(msg, "NMEA: %s\r\n", g_last_nmea_data);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
    }
#endif

    osDelay(5);
  }
  /* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask04 */
/**
* @brief Function implementing the Task_ADXL thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask04 */
void StartTask04(void *argument)
{
  /* USER CODE BEGIN StartTask04 */
  ADXL345_Data_t accel_data;
  ADXL345_Data_Float_t accel_float;
  char msg[100];
  uint32_t last_log_send = 0;  // 上次记录 ADXL 数据的时间
  uint32_t last_adxl_print = 0;
  uint8_t sensor_enabled_last = 0;

  /* Infinite loop */
  for(;;)
  {
    uint8_t sensor_enabled = g_config.sensor_adxl ? 1U : 0U;
    if (!sensor_enabled)
    {
      if (sensor_enabled_last)
      {
        sprintf(msg, "[ADXL] Disabled by config\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      sensor_enabled_last = 0;
      osDelay(200);
      continue;
    }

    if (!sensor_enabled_last)
    {
      osDelay(100);
      uint8_t adxl_status = ADXL345_Init(&hi2c2);
      if (adxl_status != 0)
      {
        sprintf(msg, "ADXL345 Init failed! Error code: %d\r\n", adxl_status);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        osDelay(500);
        continue;
      }
      sprintf(msg, "ADXL345 Init OK!\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      sensor_enabled_last = 1;
      last_adxl_print = HAL_GetTick();
      last_log_send = HAL_GetTick();
    }

    ADXL345_Read_XYZ(&hi2c2, &accel_data);
    ADXL345_Convert_To_G(&accel_data, &accel_float);

    if (HAL_GetTick() - last_adxl_print >= 2000)
    {
      last_adxl_print = HAL_GetTick();
      sprintf(msg, "ADXL345: X=%.3fg, Y=%.3fg, Z=%.3fg\r\n", 
              accel_float.x, accel_float.y, accel_float.z);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }


    // 每8秒记录一次 ADXL + LDR 数据
    if (HAL_GetTick() - last_log_send >= 8000)

    {
      last_log_send = HAL_GetTick();
      
      // 读取 LDR 状态
      uint16_t ldr_state = 0;
      osMessageQueueGet(myQueue01Handle, &ldr_state, NULL, 0);
      
      // 组装日志数据
      SensorLogData_t log_data = {0};
      log_data.type = SENSOR_LOG_ADXL;
      log_data.ldr_state = ldr_state;
      log_data.adxl_x = accel_float.x;
      log_data.adxl_y = accel_float.y;
      log_data.adxl_z = accel_float.z;
      
      // 发送到日志队列
      if (osMessageQueuePut(csvDataQueueHandle, &log_data, 0, 0) == osOK)
      {
        sprintf(msg, "[LOG] ADXL data queued\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        LogQueuePutOrDropOldest(&log_data, "ADXL");
      }


    }


    osDelay(500);
  }
  /* USER CODE END StartTask04 */
}

/* USER CODE BEGIN Header_StartTask05 */
/**
* @brief Function implementing the Task_ldr thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask05 */
void StartTask05(void *argument)
{
  /* USER CODE BEGIN StartTask05 */
  uint32_t last_ldr_print = 0;
  uint8_t sensor_enabled_last = 0;

  /* Infinite loop */
  for(;;)
  {
    uint8_t sensor_enabled = g_config.sensor_ldr ? 1U : 0U;
    if (!sensor_enabled)
    {
      if (sensor_enabled_last)
      {
        char msg[60];
        sprintf(msg, "[LDR] Disabled by config\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      sensor_enabled_last = 0;
      osDelay(200);
      continue;
    }

    if (!sensor_enabled_last)
    {
      LDR_Init();
      sensor_enabled_last = 1;
      last_ldr_print = HAL_GetTick();
    }

    uint16_t ldr_state = LDR_ReadRaw();


    // 发送到 myQueue01 供其他任务使用
    osMessageQueuePut(myQueue01Handle, &ldr_state, 0, 0);

    // 记录 LDR 数据到日志队列
    SensorLogData_t log_data = {0};
    log_data.type = SENSOR_LOG_LDR;
    log_data.ldr_state = ldr_state;
    LogQueuePutOrDropOldest(&log_data, "LDR");


    // 串口打印 LDR 详情（可选）
    if (HAL_GetTick() - last_ldr_print >= 8000)
    {
      last_ldr_print = HAL_GetTick();
      char msg[60];
      sprintf(msg, "[Task_ldr] LDR_DO: %u\r\n", (unsigned int)ldr_state);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }

    osDelay(8000);

  }
  /* USER CODE END StartTask05 */
}

/* USER CODE BEGIN Header_StartTask06 */
/**
* @brief Function implementing the Task_Storage thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask06 */
void StartTask06(void *argument)
{
  /* USER CODE BEGIN StartTask06 */
  FRESULT fres;
  FIL log_file;
  SensorLogData_t log_data;

  char msg[150];
  char line[200];
  uint8_t fs_initialized = 0;
  uint32_t last_heartbeat = 0;
  uint32_t last_write_tick = 0;
  uint32_t write_count = 0;
  uint32_t log_index = 0;



  
  sprintf(msg, "[Storage] Task started (pre-delay)\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

  if (csvDataQueueHandle == NULL)
  {
    sprintf(msg, "[Storage] Log queue create failed!\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    for (;;)
    {
      osDelay(1000);
    }
  }

  if (myMutexW25Q128Handle == NULL)
  {
    sprintf(msg, "[Storage] Mutex create failed!\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    for (;;)
    {
      osDelay(1000);
    }
  }

  // 等待系统稳定
  osDelay(2000);

  
  sprintf(msg, "[Storage] Task started, initializing FatFs...\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

  
  // 挂载文件系统
  fres = f_mount(&USERFatFS, USERPath, 1);
  if (fres != FR_OK)
  {
    sprintf(msg, "[Storage] Mount failed (FR=%d), attempting format...\r\n", fres);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 尝试格式化
    BYTE work[512];
    fres = f_mkfs(USERPath, FM_FAT, 0, work, sizeof(work));
    if (fres == FR_OK)
    {
      sprintf(msg, "[Storage] Format OK, remounting...\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      fres = f_mount(&USERFatFS, USERPath, 1);
    }
  }
  
  if (fres == FR_OK)
  {
    fs_initialized = 1;
    sprintf(msg, "[Storage] FatFs mounted successfully!\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

    // 创建LOG文件夹
    fres = f_mkdir("0:/LOG");
    if (fres == FR_OK)
    {
      sprintf(msg, "[Storage] LOG folder created\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
    else if (fres == FR_EXIST)
    {
      sprintf(msg, "[Storage] LOG folder exists\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
    else
    {
      sprintf(msg, "[Storage] LOG folder creation failed (FR=%d)\r\n", fres);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }

    // 读取配置文件（存在则加载，不存在则生成）
    if (!Config_LoadFromFile())
    {
      SyncConfigToFile();
    }

    // 检查日志文件是否存在（8.3 文件名）
    fres = f_open(&log_file, "0:/LOG/SENSALL.CSV", FA_READ);
    if (fres == FR_NO_FILE)
    {
      // 文件不存在，创建并写入表头
      sprintf(msg, "[Storage] Creating new SENSALL.CSV...\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

      fres = f_open(&log_file, "0:/LOG/SENSALL.CSV", FA_CREATE_ALWAYS | FA_WRITE);
      if (fres == FR_OK)
      {
        f_puts("Serial,DateTime,Temp,Humi,LDR,ADXL_X,ADXL_Y,ADXL_Z,GPS_Lat,GPS_Lon\n", &log_file);

        f_sync(&log_file);
        f_close(&log_file);

        sprintf(msg, "[Storage] SENSALL.CSV created with header\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }

    }
    else if (fres == FR_OK)
    {
      f_close(&log_file);
      sprintf(msg, "[Storage] SENSALL.CSV exists, will append data\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }

    if (fs_initialized)
    {
        log_index = RecoverLastLogIndex("0:/LOG/SENSALL.CSV");
        sprintf(msg, "[Storage] Recovered Last Serial: %lu\r\n", log_index);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

        // 时间恢复改为由EEPROM在启动时处理
        sprintf(msg, "[Storage] Time recovery uses EEPROM\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }



  }

  else
  {
    sprintf(msg, "[Storage] FatFs init FAILED! (FR=%d)\r\n", fres);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  
  /* Infinite loop */
  for(;;)
  {
    if (HAL_GetTick() - last_heartbeat >= 2000)
    {
      last_heartbeat = HAL_GetTick();
      uint32_t qcount = osMessageQueueGetCount(csvDataQueueHandle);
      sprintf(msg, "[Storage] Heartbeat: fs=%u, q=%lu\r\n",
              (unsigned int)fs_initialized, (unsigned long)qcount);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }

    if (!fs_initialized)
    {
      // 文件系统初始化失败，等待
      osDelay(5000);
      continue;
    }
    
    // 根据配置的采样间隔写日志
    if (HAL_GetTick() - last_write_tick < g_config.sample_interval * 1000)
    {
      osDelay(50);
      continue;
    }
    last_write_tick = HAL_GetTick();

    // 打开文件（追加模式）
      fres = f_open(&log_file, "0:/LOG/SENSALL.CSV", FA_OPEN_APPEND | FA_WRITE);


      if (fres == FR_OK)
      {
        uint32_t wrote_any = 0;

        // 读取当前RTC时间(写入时刻)
        RTC_TimeTypeDef sTime = {0};
        RTC_DateTypeDef sDate = {0};
        char ts_buf[24];
        
        if (HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN) == HAL_OK &&
            HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN) == HAL_OK)
        {
          snprintf(ts_buf, sizeof(ts_buf), "%04u-%02u-%02u %02u:%02u:%02u",
                   2000 + sDate.Year,
                   sDate.Month,
                   sDate.Date,
                   sTime.Hours,
                   sTime.Minutes,
                   sTime.Seconds);
        }
        else
        {
          snprintf(ts_buf, sizeof(ts_buf), "0000-00-00 00:00:00");
        }

        // 读完队列剩余数据
        while (osMessageQueueGet(csvDataQueueHandle, &log_data, NULL, 0) == osOK)
        {
          const char *temp_str = "#";
          const char *humi_str = "#";
          const char *ldr_str = "#";
          const char *adxl_x_str = "#";
          const char *adxl_y_str = "#";
          const char *adxl_z_str = "#";
          const char *gps_lat_str = "#";
          const char *gps_lon_str = "#";

          char temp_buf[8];
          char humi_buf[8];
          char ldr_buf[8];
          char adxl_x_buf[16];
          char adxl_y_buf[16];
          char adxl_z_buf[16];
          char gps_lat_buf[20];
          char gps_lon_buf[20];

          if (log_data.type == SENSOR_LOG_DHT)
          {
            snprintf(temp_buf, sizeof(temp_buf), "%u", log_data.temp);
            snprintf(humi_buf, sizeof(humi_buf), "%u", log_data.humi);
            temp_str = temp_buf;
            humi_str = humi_buf;
          }
          else if (log_data.type == SENSOR_LOG_LDR)
          {
            snprintf(ldr_buf, sizeof(ldr_buf), "%u", (unsigned int)log_data.ldr_state);
            ldr_str = ldr_buf;
          }
          else if (log_data.type == SENSOR_LOG_ADXL)
          {
            snprintf(adxl_x_buf, sizeof(adxl_x_buf), "%.3f", log_data.adxl_x);
            snprintf(adxl_y_buf, sizeof(adxl_y_buf), "%.3f", log_data.adxl_y);
            snprintf(adxl_z_buf, sizeof(adxl_z_buf), "%.3f", log_data.adxl_z);
            adxl_x_str = adxl_x_buf;
            adxl_y_str = adxl_y_buf;
            adxl_z_str = adxl_z_buf;
            snprintf(ldr_buf, sizeof(ldr_buf), "%u", (unsigned int)log_data.ldr_state);
            ldr_str = ldr_buf;
          }
          else if (log_data.type == SENSOR_LOG_GPS)
          {
            snprintf(gps_lat_buf, sizeof(gps_lat_buf), "%.6f", log_data.gps_lat);
            snprintf(gps_lon_buf, sizeof(gps_lon_buf), "%.6f", log_data.gps_lon);
            gps_lat_str = gps_lat_buf;
            gps_lon_str = gps_lon_buf;
          }

          log_index++;
          snprintf(line, sizeof(line), "%lu,%s,%s,%s,%s,%s,%s,%s,%s,%s\n",
                   (unsigned long)log_index,
                   ts_buf,
                 temp_str,
                 humi_str,
                 ldr_str,
                 adxl_x_str,
                 adxl_y_str,
                 adxl_z_str,
                 gps_lat_str,
                 gps_lon_str);
        f_puts(line, &log_file);
        wrote_any = 1;
      }

      // 若无数据则写占位
      if (wrote_any == 0)
      {
        log_index++;
        snprintf(line, sizeof(line), "%lu,#,#,#,#,#,#,#,#,#\n", (unsigned long)log_index);
        f_puts(line, &log_file);
      }



      write_count++;

      // 同步数据到Flash
      f_sync(&log_file);
      f_close(&log_file);

      sprintf(msg, "[Storage] Log data written successfully! cnt=%lu\r\n", (unsigned long)write_count);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

    }
    else
    {
      sprintf(msg, "[Storage] File open failed (FR=%d)\r\n", fres);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }





    
    osDelay(10);
  }
  /* USER CODE END StartTask06 */
}

/* USER CODE BEGIN Header_StartTask07 */
/**
* @brief Function implementing the Task_set thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask07 */
void StartTask07(void *argument)
{
  /* USER CODE BEGIN StartTask07 */
  uint32_t last_config_check = 0;
  uint32_t screen_state_change_time = 0;
  uint8_t screen_state = 1;
  
  Config_LoadFromEEPROM();
  
  OLED_SetBrightness(g_config.screen_brightness);
  
  if (screen_state)
  {
    OLED_DisplayOn();
  }
  else
  {
    OLED_DisplayOff();
  }
  screen_state_change_time = HAL_GetTick();
  
  /* Infinite loop */
  for(;;)
  {
    if (HAL_GetTick() - last_config_check >= 1000)
    {
      last_config_check = HAL_GetTick();
      Config_LoadFromEEPROM();
      OLED_SetBrightness(g_config.screen_brightness);
    }
    
    if (g_config.screen_blink_mode)
    {
      if (screen_state == 1)
      {
        if (g_config.screen_on_time > 0 && HAL_GetTick() - screen_state_change_time >= g_config.screen_on_time * 1000)
        {
          OLED_DisplayOff();
          screen_state = 0;
          g_config.screen_state = 0;
          Config_SaveToEEPROM();
          config_sync_needed = 1; // 标记需要同步配置
          screen_state_change_time = HAL_GetTick();
        }
      }
      else
      {
        if (g_config.screen_off_interval > 0 && HAL_GetTick() - screen_state_change_time >= g_config.screen_off_interval * 1000)
        {
          OLED_DisplayOn();
          screen_state = 1;
          g_config.screen_state = 1;
          Config_SaveToEEPROM();
          config_sync_needed = 1; // 标记需要同步配置
          screen_state_change_time = HAL_GetTick();
        }
      }
    }
    else
    {
      if (screen_state == 1)
      {
        if (g_config.screen_off_time > 0 && HAL_GetTick() - screen_state_change_time >= g_config.screen_off_time * 1000)
        {
          OLED_DisplayOff();
          screen_state = 0;
          g_config.screen_state = 0;
          Config_SaveToEEPROM();
          config_sync_needed = 1; // 标记需要同步配置
          screen_state_change_time = HAL_GetTick();
        }
      }
    }
    
    osDelay(100);
  }
  /* USER CODE END StartTask07 */
}

/* USER CODE BEGIN Header_StartTask08 */
/**
* @brief Function implementing the myTask08Task_Wi thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask08 */
void StartTask08(void *argument)
{
  /* USER CODE BEGIN StartTask08 */
  
  /* ============================================================================
   * Task_WIFI: SPI3 主机双向通讯任务
   * 
   * 流程:
   *   1. 轮询 PB0 (握手信号输入, Active Low)
   *   2. 检测到 PB0=0 表示 ESP32 就绪
   *   3. 拉低 CS (PA15), 启动 SPI 全双工交换
   *   4. 接收数据后校验, 填充 ACK 字段
   *   5. 拉高 CS 恢复空闲
   *   6. 周期10ms循环
   * ============================================================================ */
  
  /* SPI 通讯缓冲区 (全局, 避免栈溢出) */
  static SPI_Packet_t tx_buf;  /* 待发送的帧 */
  static SPI_Packet_t rx_buf;  /* 接收到的帧 */
  
  /* 状态变量 */
  static uint8_t last_ack_status = ACK_NONE;  /* 上一次接收的校验结果 */
  static uint16_t handshake_fail_count = 0;    /* 握手失败计数 */
  static uint32_t sensor_update_count = 0;     /* 传感器数据更新计数 */
  
  /* 初始化 */
  {
    /* 初始化待发送包 (传感器数据) */
    memset(&tx_buf, 0, sizeof(SPI_Packet_t));
    tx_buf.head = PROTOCOL_HEAD;
    tx_buf.type = PKT_TYPE_SENSOR;
    tx_buf.ack_status = ACK_NONE;
    tx_buf.tail = PROTOCOL_TAIL;
    
    /* 设置传感器数据 */
    tx_buf.data.sensor.temp = 25;
    tx_buf.data.sensor.humi = 60;
    tx_buf.data.sensor.light_val = 1024;
    tx_buf.data.sensor.sensor_flags = 0;
    tx_buf.data.sensor.gps_lat = 0.0f;
    tx_buf.data.sensor.gps_lon = 0.0f;
    
    /* 计算校验和 */
    Protocol_UpdateChecksum(&tx_buf);
    
    /* 设置 CS 初始状态为高电平 */
    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
    
    /* 调试日志 */
    char init_msg[100];
    sprintf(init_msg, "[Task_WIFI] Initialized, waiting for handshake signal on PB0...\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)init_msg, strlen(init_msg), 50);
    
    /* 打印初始数据包信息 */
    char debug_msg[200];
    sprintf(debug_msg, "[Task_WIFI] 初始数据包: Head=0x%02X, Tail=0x%02X, Type=0x%02X, Checksum=0x%02X\r\n", 
            tx_buf.head, tx_buf.tail, tx_buf.type, tx_buf.checksum);
    HAL_UART_Transmit(&huart1, (uint8_t*)debug_msg, strlen(debug_msg), 50);
  }
  
  /* 主循环 */
  for(;;)
  {
    /* ========== 1. 轮询握手信号 (PB0, Active Low) ========== */
    /* 
     * ESP32 拉低 GPIO47 (连接到 STM32 PB0) 表示准备好接收/发送数据
     * 由于使用了 Pull-up, 所以平时 PB0=1 (高电平), 就绪时 PB0=0 (低电平)
     */
    if (HAL_GPIO_ReadPin(ESP_READY_GPIO_Port, ESP_READY_Pin) == GPIO_PIN_RESET)
    {
      /* PB0 = 0, ESP32 就绪，进行 SPI 交换 */
      
      /* ========== 2. 拉低 CS (PA15) 启动传输 ========== */
      HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_RESET);
      osDelay(2);  /* 增加延时到2ms，确保ESP32准备就绪 */
      
      /* ========== 2.1 打印要发送的数据包内容 ========== */
      {
        char tx_debug_msg[200];
        sprintf(tx_debug_msg, "[DEBUG] 发送数据包: Head=0x%02X, Tail=0x%02X, Type=0x%02X, ACK=%d, Checksum=0x%02X\r\n", 
                tx_buf.head, tx_buf.tail, tx_buf.type, tx_buf.ack_status, tx_buf.checksum);
        HAL_UART_Transmit(&huart1, (uint8_t*)tx_debug_msg, strlen(tx_debug_msg), 50);
        
        char tx_sensor_msg[150];
        sprintf(tx_sensor_msg, "[DEBUG] 传感器数据: 温度=%d, 湿度=%d, 光照=%d\r\n", 
                tx_buf.data.sensor.temp, tx_buf.data.sensor.humi, tx_buf.data.sensor.light_val);
        HAL_UART_Transmit(&huart1, (uint8_t*)tx_sensor_msg, strlen(tx_sensor_msg), 50);
        
        /* 打印原始数据（可选，根据需要启用） */
        /*
        char tx_raw_msg[300];
        sprintf(tx_raw_msg, "[DEBUG] 原始数据: ");
        for (int i = 0; i < sizeof(SPI_Packet_t); i++) {
          sprintf(tx_raw_msg + strlen(tx_raw_msg), "%02X ", ((uint8_t*)&tx_buf)[i]);
        }
        sprintf(tx_raw_msg + strlen(tx_raw_msg), "\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)tx_raw_msg, strlen(tx_raw_msg), 50);
        */
      }
      
      /* ========== 3. 全双工 SPI 交换 ========== */
      /* 
       * HAL_SPI_TransmitReceive 在单次调用中完成发送和接收
       * 这对于全双工 SPI 通讯很关键，确保时序正确
       */
      HAL_StatusTypeDef spi_status = HAL_SPI_TransmitReceive(
          &hspi3,                           /* SPI 句柄 */
          (uint8_t *)&tx_buf,               /* 发送缓冲 */
          (uint8_t *)&rx_buf,               /* 接收缓冲 */
          sizeof(SPI_Packet_t),             /* 数据长度 = 32字节 */
          100                               /* 超时 = 100ms */
      );
      
      /* ========== 4. 拉高 CS 完成传输 ========== */
      HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
      
      if (spi_status == HAL_OK)
      {
        /* ========== 5.1 打印接收到的数据包内容 ========== */
        {
          char rx_debug_msg[200];
          sprintf(rx_debug_msg, "[DEBUG] 接收ESP32数据包: Head=0x%02X, Tail=0x%02X, Type=0x%02X, ACK=%d, Checksum=0x%02X\r\n", 
                  rx_buf.head, rx_buf.tail, rx_buf.type, rx_buf.ack_status, rx_buf.checksum);
          HAL_UART_Transmit(&huart1, (uint8_t*)rx_debug_msg, strlen(rx_debug_msg), 50);
          
          /* 打印原始数据 */
          char rx_raw_msg[300];
          sprintf(rx_raw_msg, "[DEBUG] 原始数据: ");
          for (int i = 0; i < sizeof(SPI_Packet_t); i++) {
            sprintf(rx_raw_msg + strlen(rx_raw_msg), "%02X ", ((uint8_t*)&rx_buf)[i]);
          }
          sprintf(rx_raw_msg + strlen(rx_raw_msg), "\r\n");
          HAL_UART_Transmit(&huart1, (uint8_t*)rx_raw_msg, strlen(rx_raw_msg), 50);
        }
        
        /* ========== 5. 接收数据校验 ========== */
        if (Protocol_ValidatePacket(&rx_buf))
        {
          /* 校验成功 */
          last_ack_status = ACK_SUCCESS;
          handshake_fail_count = 0;
          
          char log_msg[150];
          sprintf(log_msg, "[Task_WIFI] RX OK: Type=0x%02X, ACK=%d\r\n",
              rx_buf.type, rx_buf.ack_status);
          HAL_UART_Transmit(&huart1, (uint8_t*)log_msg, strlen(log_msg), 50);
        }
        else
        {
          /* 校验失败 */
          last_ack_status = ACK_FAILURE;
          handshake_fail_count++;
          
          char err_msg[100];
          sprintf(err_msg, "[Task_WIFI] RX FAILED: checksum mismatch (count=%d)\r\n", handshake_fail_count);
          HAL_UART_Transmit(&huart1, (uint8_t*)err_msg, strlen(err_msg), 50);
        }
      }
      else
      {
        /* SPI 传输超时或错误 */
        last_ack_status = ACK_FAILURE;
        handshake_fail_count++;
        
        char err_msg[100];
        sprintf(err_msg, "[Task_WIFI] SPI Timeout/Error (count=%d)\r\n", handshake_fail_count);
        HAL_UART_Transmit(&huart1, (uint8_t*)err_msg, strlen(err_msg), 50);
      }
      
      /* ========== 6. 准备下一帧 ========== */
      /* 重置并重新初始化数据包 */
      memset(&tx_buf, 0, sizeof(SPI_Packet_t));
      
      /* 设置基本字段 */
      tx_buf.head = PROTOCOL_HEAD;
      tx_buf.type = PKT_TYPE_SENSOR;
      tx_buf.ack_status = last_ack_status;
      tx_buf.tail = PROTOCOL_TAIL;
      
      /* 更新传感器数据 */
      sensor_update_count++;
      
      // 读取DHT11温湿度传感器数据
      uint8_t dht_temp = 0, dht_humi = 0;
      if (HAL_GPIO_ReadPin(DHT11DATA_GPIO_Port, DHT11DATA_Pin) != GPIO_PIN_RESET) {
        if (DHT11_Read_Data(&dht_temp, &dht_humi) == 0) {
          // 读取成功，使用实际数据
          tx_buf.data.sensor.temp = dht_temp;
          tx_buf.data.sensor.humi = dht_humi;
        } else {
          // 读取失败，使用模拟数据
          tx_buf.data.sensor.temp = 25 + (sensor_update_count % 5);  // 温度 25-29°C
          tx_buf.data.sensor.humi = 60 - (sensor_update_count % 10);  // 湿度 50-60%
        }
      } else {
        // 传感器未连接，使用模拟数据
        tx_buf.data.sensor.temp = 25 + (sensor_update_count % 5);
        tx_buf.data.sensor.humi = 60 - (sensor_update_count % 10);
      }
      
      // 读取LDR光照传感器数据
      uint16_t ldr_value = 0;
      if (HAL_GPIO_ReadPin(ldr_GPIO_Port, ldr_Pin) != GPIO_PIN_RESET) {
        ldr_value = LDR_ReadRaw();
        tx_buf.data.sensor.light_val = ldr_value;
      } else {
        // 传感器未连接，使用模拟数据
        tx_buf.data.sensor.light_val = 1024 + (sensor_update_count % 512);  // 光照值 1024-1535
      }
      
      // 设置传感器标志位
      tx_buf.data.sensor.sensor_flags = 0;
      if (HAL_GPIO_ReadPin(HC_SR501_OUT_GPIO_Port, HC_SR501_OUT_Pin) == GPIO_PIN_SET) {
        tx_buf.data.sensor.sensor_flags |= 0x01;  // 人体检测
      }
      if (HAL_GPIO_ReadPin(HUOER_GPIO_Port, HUOER_Pin) == GPIO_PIN_SET) {
        tx_buf.data.sensor.sensor_flags |= 0x02;  // 霍尔传感器
      }
      
      // 读取GPS数据
      extern GPS_Data_t g_gps_data;
      if (g_gps_data.isValid) {
        tx_buf.data.sensor.gps_lat = g_gps_data.latitude;
        tx_buf.data.sensor.gps_lon = g_gps_data.longitude;
      } else {
        // GPS无信号，使用模拟数据
        tx_buf.data.sensor.gps_lat = 39.9042f + (float)(sensor_update_count % 10) / 1000.0f;
        tx_buf.data.sensor.gps_lon = 116.4074f + (float)(sensor_update_count % 10) / 1000.0f;
      }
      
      /* 重新计算校验和 */
      Protocol_UpdateChecksum(&tx_buf);
      
      /* 打印发送前的数据包信息 */
      static uint32_t packet_count = 0;
      packet_count++;
      if (packet_count % 10 == 0) {
        char debug_msg[300];
        sprintf(debug_msg, "[Task_WIFI] 发送数据包 #%lu:\r\n", packet_count);
        HAL_UART_Transmit(&huart1, (uint8_t*)debug_msg, strlen(debug_msg), 50);
        
        sprintf(debug_msg, "  基本信息: Head=0x%02X, Tail=0x%02X, Type=0x%02X, ACK=%d, Checksum=0x%02X\r\n", 
                tx_buf.head, tx_buf.tail, tx_buf.type, tx_buf.ack_status, tx_buf.checksum);
        HAL_UART_Transmit(&huart1, (uint8_t*)debug_msg, strlen(debug_msg), 50);
        
        sprintf(debug_msg, "  传感器数据: 温度=%d°C, 湿度=%d%%, 光照=%d\r\n", 
                tx_buf.data.sensor.temp, tx_buf.data.sensor.humi, tx_buf.data.sensor.light_val);
        HAL_UART_Transmit(&huart1, (uint8_t*)debug_msg, strlen(debug_msg), 50);
        
        sprintf(debug_msg, "  传感器标志: 0x%02X, GPS: %.4f, %.4f\r\n", 
                tx_buf.data.sensor.sensor_flags, tx_buf.data.sensor.gps_lat, tx_buf.data.sensor.gps_lon);
        HAL_UART_Transmit(&huart1, (uint8_t*)debug_msg, strlen(debug_msg), 50);
      }
      
      /* 重置 ACK 状态用于下一次接收 */
      last_ack_status = ACK_NONE;
      
      /* ========== 7. 错误上报 ========== */
      if (handshake_fail_count >= 5)
      {
        char alert_msg[100];
        sprintf(alert_msg, "[Task_WIFI] ALERT: Multiple handshake failures (%d)\r\n", handshake_fail_count);
        HAL_UART_Transmit(&huart1, (uint8_t*)alert_msg, strlen(alert_msg), 50);
        
        /* 可选: 重置计数器或采取其他措施 */
        handshake_fail_count = 0;
      }
    }
    
    /* ========== 8. 周期延迟 ========== */
    /* 
     * 轮询周期 200ms, 降低数据传输频率
     * 减少ESP32的处理负担
     * 平衡 CPU 占用和响应速度
     */
    osDelay(200);
  }
  
  /* USER CODE END StartTask08 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */


static void Config_LoadFromEEPROM(void)
{
  uint8_t magic = AT24CXX_ReadOneByte(EEPROM_ADDR_MAGIC);

  if (magic != EEPROM_MAGIC)
  {
    char msg[50];
    sprintf(msg, "[Config] EEPROM not initialized, using defaults\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    Config_Init();
    return;
  }

  g_config.magic = magic;
  g_config.run_count = AT24CXX_ReadLenByte(EEPROM_ADDR_RUN_COUNT, 4);
  g_config.screen_brightness = AT24CXX_ReadOneByte(EEPROM_ADDR_BRIGHTNESS);
  g_config.screen_off_time = AT24CXX_ReadLenByte(EEPROM_ADDR_SCREEN_OFF_TIME, 4);
  g_config.screen_state = AT24CXX_ReadOneByte(EEPROM_ADDR_SCREEN_STATE);
  g_config.screen_on_time = AT24CXX_ReadLenByte(EEPROM_ADDR_SCREEN_ON_TIME, 4);
  g_config.screen_off_interval = AT24CXX_ReadLenByte(EEPROM_ADDR_SCREEN_OFF_INTERVAL, 4);
  g_config.screen_blink_mode = AT24CXX_ReadOneByte(EEPROM_ADDR_SCREEN_BLINK_MODE);
  g_config.sensor_dht = AT24CXX_ReadOneByte(EEPROM_ADDR_SENSOR_DHT);
  g_config.sensor_adxl = AT24CXX_ReadOneByte(EEPROM_ADDR_SENSOR_ADXL);
  g_config.sensor_ldr = AT24CXX_ReadOneByte(EEPROM_ADDR_SENSOR_LDR);
  g_config.sensor_gps = AT24CXX_ReadOneByte(EEPROM_ADDR_SENSOR_GPS);
  g_config.temp_compensation = (int16_t)AT24CXX_ReadLenByte(EEPROM_ADDR_TEMP_COMP, 2);
  g_config.humi_compensation = (int16_t)AT24CXX_ReadLenByte(EEPROM_ADDR_HUMI_COMP, 2);
  g_config.last_poweroff_time.year = (uint16_t)AT24CXX_ReadLenByte(EEPROM_ADDR_LAST_TIME, 2);
  g_config.last_poweroff_time.month = AT24CXX_ReadOneByte(EEPROM_ADDR_LAST_TIME + 2);
  g_config.last_poweroff_time.day = AT24CXX_ReadOneByte(EEPROM_ADDR_LAST_TIME + 3);
  g_config.last_poweroff_time.hour = AT24CXX_ReadOneByte(EEPROM_ADDR_LAST_TIME + 4);
  g_config.last_poweroff_time.minute = AT24CXX_ReadOneByte(EEPROM_ADDR_LAST_TIME + 5);
  g_config.last_poweroff_time.second = AT24CXX_ReadOneByte(EEPROM_ADDR_LAST_TIME + 6);
  g_config.last_error_code = AT24CXX_ReadOneByte(EEPROM_ADDR_ERROR_CODE);
  g_config.last_work_state = AT24CXX_ReadOneByte(EEPROM_ADDR_WORK_STATE);
  g_config.sample_interval = (uint16_t)AT24CXX_ReadLenByte(EEPROM_ADDR_SAMPLE_INTERVAL, 2);
  g_config.config_version = AT24CXX_ReadOneByte(EEPROM_ADDR_VERSION);
}

static void Config_SaveToEEPROM(void)
{
  AT24CXX_WriteOneByte(EEPROM_ADDR_MAGIC, g_config.magic);
  AT24CXX_WriteLenByte(EEPROM_ADDR_RUN_COUNT, g_config.run_count, 4);
  AT24CXX_WriteOneByte(EEPROM_ADDR_BRIGHTNESS, g_config.screen_brightness);
  AT24CXX_WriteLenByte(EEPROM_ADDR_SCREEN_OFF_TIME, g_config.screen_off_time, 4);
  AT24CXX_WriteOneByte(EEPROM_ADDR_SCREEN_STATE, g_config.screen_state);
  AT24CXX_WriteLenByte(EEPROM_ADDR_SCREEN_ON_TIME, g_config.screen_on_time, 4);
  AT24CXX_WriteLenByte(EEPROM_ADDR_SCREEN_OFF_INTERVAL, g_config.screen_off_interval, 4);
  AT24CXX_WriteOneByte(EEPROM_ADDR_SCREEN_BLINK_MODE, g_config.screen_blink_mode);
  AT24CXX_WriteOneByte(EEPROM_ADDR_SENSOR_DHT, g_config.sensor_dht);
  AT24CXX_WriteOneByte(EEPROM_ADDR_SENSOR_ADXL, g_config.sensor_adxl);
  AT24CXX_WriteOneByte(EEPROM_ADDR_SENSOR_LDR, g_config.sensor_ldr);
  AT24CXX_WriteOneByte(EEPROM_ADDR_SENSOR_GPS, g_config.sensor_gps);
  AT24CXX_WriteLenByte(EEPROM_ADDR_TEMP_COMP, (uint32_t)g_config.temp_compensation, 2);
  AT24CXX_WriteLenByte(EEPROM_ADDR_HUMI_COMP, (uint32_t)g_config.humi_compensation, 2);
  AT24CXX_WriteLenByte(EEPROM_ADDR_LAST_TIME, g_config.last_poweroff_time.year, 2);
  AT24CXX_WriteOneByte(EEPROM_ADDR_LAST_TIME + 2, g_config.last_poweroff_time.month);
  AT24CXX_WriteOneByte(EEPROM_ADDR_LAST_TIME + 3, g_config.last_poweroff_time.day);
  AT24CXX_WriteOneByte(EEPROM_ADDR_LAST_TIME + 4, g_config.last_poweroff_time.hour);
  AT24CXX_WriteOneByte(EEPROM_ADDR_LAST_TIME + 5, g_config.last_poweroff_time.minute);
  AT24CXX_WriteOneByte(EEPROM_ADDR_LAST_TIME + 6, g_config.last_poweroff_time.second);
  AT24CXX_WriteOneByte(EEPROM_ADDR_ERROR_CODE, g_config.last_error_code);
  AT24CXX_WriteOneByte(EEPROM_ADDR_WORK_STATE, g_config.last_work_state);
  AT24CXX_WriteLenByte(EEPROM_ADDR_SAMPLE_INTERVAL, g_config.sample_interval, 2);
  AT24CXX_WriteOneByte(EEPROM_ADDR_VERSION, g_config.config_version);
}

static void Config_UpdateRunCount(void)
{
  g_config.run_count++;
  Config_SaveToEEPROM();
}

static void Config_SavePoweroffTime(void)
{
  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};

  HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
  HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

  g_config.last_poweroff_time.year = 2000 + sDate.Year;
  g_config.last_poweroff_time.month = sDate.Month;
  g_config.last_poweroff_time.day = sDate.Date;
  g_config.last_poweroff_time.hour = sTime.Hours;
  g_config.last_poweroff_time.minute = sTime.Minutes;
  g_config.last_poweroff_time.second = sTime.Seconds;

  AT24CXX_WriteLenByte(EEPROM_ADDR_LAST_TIME, g_config.last_poweroff_time.year, 2);
  AT24CXX_WriteOneByte(EEPROM_ADDR_LAST_TIME + 2, g_config.last_poweroff_time.month);
  AT24CXX_WriteOneByte(EEPROM_ADDR_LAST_TIME + 3, g_config.last_poweroff_time.day);
  AT24CXX_WriteOneByte(EEPROM_ADDR_LAST_TIME + 4, g_config.last_poweroff_time.hour);
  AT24CXX_WriteOneByte(EEPROM_ADDR_LAST_TIME + 5, g_config.last_poweroff_time.minute);
  AT24CXX_WriteOneByte(EEPROM_ADDR_LAST_TIME + 6, g_config.last_poweroff_time.second);
}

static void Config_SaveErrorCode(uint8_t error_code)
{
  g_config.last_error_code = error_code;
  AT24CXX_WriteOneByte(EEPROM_ADDR_ERROR_CODE, error_code);
}

static void Config_SaveWorkState(uint8_t state)
{
  g_config.last_work_state = state;
  AT24CXX_WriteOneByte(EEPROM_ADDR_WORK_STATE, state);
}

static char *TrimWhitespace(char *str)
{
  char *end = NULL;
  if (str == NULL)
  {
    return str;
  }

  while (*str == ' ' || *str == '\t' || *str == '\r' || *str == '\n')
  {
    str++;
  }

  if (*str == '\0')
  {
    return str;
  }

  end = str + strlen(str) - 1;
  while (end > str && (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n'))
  {
    *end = '\0';
    end--;
  }

  return str;
}

static void NormalizeKey(char *key)
{
  char *src = key;
  char *dst = key;
  if (key == NULL)
  {
    return;
  }

  while (*src != '\0')
  {
    if (isalnum((unsigned char)*src))
    {
      *dst++ = (char)tolower((unsigned char)*src);
    }
    src++;
  }
  *dst = '\0';
}

static int ParseBoolValue(const char *value, uint8_t *out)
{
  char buf[16] = {0};
  size_t len = 0;
  size_t i = 0;

  if (value == NULL || out == NULL)
  {
    return 0;
  }

  len = strlen(value);
  if (len >= sizeof(buf))
  {
    len = sizeof(buf) - 1;
  }
  memcpy(buf, value, len);
  buf[len] = '\0';

  for (i = 0; i < len; i++)
  {
    buf[i] = (char)tolower((unsigned char)buf[i]);
  }

  if (strcmp(buf, "1") == 0 || strcmp(buf, "on") == 0 || strcmp(buf, "true") == 0 ||
      strcmp(buf, "yes") == 0 || strcmp(buf, "enable") == 0 || strcmp(buf, "enabled") == 0)
  {
    *out = 1;
    return 1;
  }

  if (strcmp(buf, "0") == 0 || strcmp(buf, "off") == 0 || strcmp(buf, "false") == 0 ||
      strcmp(buf, "no") == 0 || strcmp(buf, "disable") == 0 || strcmp(buf, "disabled") == 0)
  {
    *out = 0;
    return 1;
  }

  return 0;
}

static int ParseDateTimeValue(const char *value, TimeInfo_t *out)
{
  int year = 0;
  int month = 0;
  int day = 0;
  int hour = 0;
  int minute = 0;
  int second = 0;

  if (value == NULL || out == NULL)
  {
    return 0;
  }

  if (sscanf(value, "%d-%d-%d %d:%d:%d", &year, &month, &day, &hour, &minute, &second) != 6)
  {
    return 0;
  }

  if (year < 2000 || year > 2099 || month < 1 || month > 12 || day < 1 || day > 31 ||
      hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59)
  {
    return 0;
  }

  out->year = (uint16_t)year;
  out->month = (uint8_t)month;
  out->day = (uint8_t)day;
  out->hour = (uint8_t)hour;
  out->minute = (uint8_t)minute;
  out->second = (uint8_t)second;
  return 1;
}

static uint8_t Config_LoadFromFile(void)
{
  FIL config_file;
  FRESULT fres;
  char line[128];
  uint8_t updated = 0;
  uint8_t magic_set = 0;
  uint8_t version_set = 0;
  SystemConfig_t temp_config = g_config;

  fres = f_open(&config_file, "0:/CONFIG.TXT", FA_READ);
  if (fres != FR_OK)
  {
    return 0;
  }

  while (f_gets(line, sizeof(line), &config_file) != NULL)
  {
    char *comment = strpbrk(line, "#;");
    if (comment != NULL)
    {
      *comment = '\0';
    }

    char *p = TrimWhitespace(line);
    if (*p == '\0')
    {
      continue;
    }

    char *sep = strchr(p, '=');
    if (sep == NULL)
    {
      sep = strchr(p, ':');
    }
    if (sep == NULL)
    {
      continue;
    }

    *sep = '\0';
    char *key = TrimWhitespace(p);
    char *value = TrimWhitespace(sep + 1);
    if (*key == '\0' || *value == '\0')
    {
      continue;
    }

    NormalizeKey(key);

    if (strcmp(key, "configversion") == 0)
    {
      long v = strtol(value, NULL, 0);
      if (v >= 0 && v <= 255)
      {
        temp_config.config_version = (uint8_t)v;
        version_set = 1;
        updated = 1;
      }
      continue;
    }

    if (strcmp(key, "magic") == 0)
    {
      long v = strtol(value, NULL, 0);
      if (v >= 0 && v <= 255)
      {
        temp_config.magic = (uint8_t)v;
        magic_set = 1;
        updated = 1;
      }
    }
    else if (strcmp(key, "runcount") == 0)
    {
      unsigned long v = strtoul(value, NULL, 0);
      if (v <= 0xFFFFFFFFUL)
      {
        temp_config.run_count = (uint32_t)v;
        updated = 1;
      }
    }
    else if (strcmp(key, "lastpowerofftime") == 0)
    {
      TimeInfo_t t = temp_config.last_poweroff_time;
      if (ParseDateTimeValue(value, &t))
      {
        temp_config.last_poweroff_time = t;
        updated = 1;
      }
    }
    else if (strcmp(key, "lasterrorcode") == 0)
    {
      long v = strtol(value, NULL, 0);
      if (v >= 0 && v <= 255)
      {
        temp_config.last_error_code = (uint8_t)v;
        updated = 1;
      }
    }
    else if (strcmp(key, "lastworkstate") == 0)
    {
      long v = strtol(value, NULL, 0);
      if (v >= 0 && v <= 255)
      {
        temp_config.last_work_state = (uint8_t)v;
        updated = 1;
      }
    }
    else if (strcmp(key, "screenbrightness") == 0)
    {
      long v = strtol(value, NULL, 10);
      if (v >= 0 && v <= 255)
      {
        temp_config.screen_brightness = (uint8_t)v;
        updated = 1;
      }
    }
    else if (strcmp(key, "screenofftime") == 0)
    {
      long v = strtol(value, NULL, 10);
      if (v >= 0)
      {
        temp_config.screen_off_time = (uint32_t)v;
        updated = 1;
      }
    }
    else if (strcmp(key, "screenstate") == 0)
    {
      uint8_t b = 0;
      if (ParseBoolValue(value, &b))
      {
        temp_config.screen_state = b;
        updated = 1;
      }
    }
    else if (strcmp(key, "screenontime") == 0)
    {
      long v = strtol(value, NULL, 10);
      if (v >= 0)
      {
        temp_config.screen_on_time = (uint32_t)v;
        updated = 1;
      }
    }
    else if (strcmp(key, "screenoffinterval") == 0)
    {
      long v = strtol(value, NULL, 10);
      if (v >= 0)
      {
        temp_config.screen_off_interval = (uint32_t)v;
        updated = 1;
      }
    }
    else if (strcmp(key, "screenblinkmode") == 0)
    {
      uint8_t b = 0;
      if (ParseBoolValue(value, &b))
      {
        temp_config.screen_blink_mode = b;
        updated = 1;
      }
    }
    else if (strcmp(key, "sensordht") == 0)
    {
      uint8_t b = 0;
      if (ParseBoolValue(value, &b))
      {
        temp_config.sensor_dht = b;
        updated = 1;
      }
    }
    else if (strcmp(key, "sensoradxl") == 0)
    {
      uint8_t b = 0;
      if (ParseBoolValue(value, &b))
      {
        temp_config.sensor_adxl = b;
        updated = 1;
      }
    }
    else if (strcmp(key, "sensorldr") == 0)
    {
      uint8_t b = 0;
      if (ParseBoolValue(value, &b))
      {
        temp_config.sensor_ldr = b;
        updated = 1;
      }
    }
    else if (strcmp(key, "sensorgps") == 0)
    {
      uint8_t b = 0;
      if (ParseBoolValue(value, &b))
      {
        temp_config.sensor_gps = b;
        updated = 1;
      }
    }
    else if (strcmp(key, "tempcompensation") == 0)
    {
      long v = strtol(value, NULL, 10);
      if (v >= -1280 && v <= 1279)
      {
        temp_config.temp_compensation = (int16_t)v;
        updated = 1;
      }
    }
    else if (strcmp(key, "humicompensation") == 0)
    {
      long v = strtol(value, NULL, 10);
      if (v >= -1280 && v <= 1279)
      {
        temp_config.humi_compensation = (int16_t)v;
        updated = 1;
      }
    }
    else if (strcmp(key, "sampleinterval") == 0)
    {
      long v = strtol(value, NULL, 10);
      if (v >= 1 && v <= 65535)
      {
        temp_config.sample_interval = (uint16_t)v;
        updated = 1;
      }
    }
  }

  f_close(&config_file);

  if (updated)
  {
    if (!magic_set)
    {
      temp_config.magic = EEPROM_MAGIC;
    }
    if (!version_set)
    {
      temp_config.config_version = EEPROM_CONFIG_VERSION;
    }

    g_config = temp_config;
    Config_SaveToEEPROM();

    char msg[80];
    sprintf(msg, "[Config] Loaded from CONFIG.TXT\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }

  return updated;
}

/**
 * @brief 同步配置到文件系统
 * @retval None
 */
static void SyncConfigToFile(void)
{
  FRESULT fres;
  FIL config_file;
  char msg[200];
  char line[120];

  // 打开或创建配置文件
  fres = f_open(&config_file, "0:/CONFIG.TXT", FA_CREATE_ALWAYS | FA_WRITE);
  if (fres == FR_OK)
  {
    f_puts("# System Configuration (key=value)\r\n", &config_file);
    f_puts("# Lines starting with # or ; are comments\r\n", &config_file);
    f_puts("# temp_compensation/humi_compensation unit: 0.1\r\n", &config_file);

    snprintf(line, sizeof(line), "magic=0x%02X\r\n", g_config.magic);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "config_version=%u\r\n", g_config.config_version);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "run_count=%lu\r\n", g_config.run_count);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "last_poweroff_time=%04u-%02u-%02u %02u:%02u:%02u\r\n",
             g_config.last_poweroff_time.year,
             g_config.last_poweroff_time.month,
             g_config.last_poweroff_time.day,
             g_config.last_poweroff_time.hour,
             g_config.last_poweroff_time.minute,
             g_config.last_poweroff_time.second);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "last_error_code=%u\r\n", g_config.last_error_code);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "last_work_state=%u\r\n", g_config.last_work_state);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "screen_brightness=%u\r\n", g_config.screen_brightness);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "screen_off_time=%lu\r\n", g_config.screen_off_time);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "screen_state=%u\r\n", g_config.screen_state);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "screen_on_time=%lu\r\n", g_config.screen_on_time);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "screen_off_interval=%lu\r\n", g_config.screen_off_interval);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "screen_blink_mode=%u\r\n", g_config.screen_blink_mode);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "sensor_dht=%u\r\n", g_config.sensor_dht);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "sensor_adxl=%u\r\n", g_config.sensor_adxl);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "sensor_ldr=%u\r\n", g_config.sensor_ldr);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "sensor_gps=%u\r\n", g_config.sensor_gps);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "temp_compensation=%d\r\n", g_config.temp_compensation);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "humi_compensation=%d\r\n", g_config.humi_compensation);
    f_puts(line, &config_file);

    snprintf(line, sizeof(line), "sample_interval=%u\r\n", g_config.sample_interval);
    f_puts(line, &config_file);

    f_sync(&config_file);
    f_close(&config_file);

    sprintf(msg, "[Config] CONFIG.TXT generated\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else
  {
    sprintf(msg, "[Config] Failed to sync to file system (FR=%d)\r\n", fres);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
}

static void Config_Init(void)
{
  g_config.magic = EEPROM_MAGIC;
  g_config.run_count = 0;
  g_config.screen_brightness = 0xFF;
  g_config.screen_off_time = 0;
  g_config.screen_state = 1; // 默认屏幕开启
  g_config.screen_on_time = 5; // 默认亮屏5秒
  g_config.screen_off_interval = 3; // 默认息屏3秒
  g_config.screen_blink_mode = 0; // 默认普通模式
  g_config.sensor_dht = 1; // 默认启用DHT11
  g_config.sensor_adxl = 1; // 默认启用ADXL345
  g_config.sensor_ldr = 1; // 默认启用LDR
  g_config.sensor_gps = 1; // 默认启用GPS
  g_config.temp_compensation = 0;
  g_config.humi_compensation = 0;
  g_config.last_poweroff_time.year = 2026;
  g_config.last_poweroff_time.month = 1;
  g_config.last_poweroff_time.day = 1;
  g_config.last_poweroff_time.hour = 0;
  g_config.last_poweroff_time.minute = 0;
  g_config.last_poweroff_time.second = 0;
  g_config.last_error_code = 0;
  g_config.last_work_state = 0;
  g_config.sample_interval = 8;
  g_config.config_version = EEPROM_CONFIG_VERSION;

  Config_SaveToEEPROM();

  char msg[50];
  sprintf(msg, "[Config] EEPROM initialized with defaults\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
}

static void ProcessCommand(char *cmd_buf)
{
  if (cmd_buf == NULL)
  {
    return;
  }

  while (*cmd_buf == ' ' || *cmd_buf == '\t')
  {
    cmd_buf++;
  }

  size_t len = strlen(cmd_buf);
  while (len > 0 && (cmd_buf[len - 1] == ' ' || cmd_buf[len - 1] == '\t' || cmd_buf[len - 1] == '\r' || cmd_buf[len - 1] == '\n'))
  {
    cmd_buf[len - 1] = '\0';
    len--;
  }

  char echo[80];
  snprintf(echo, sizeof(echo), "CMD=[%s]\r\n", cmd_buf);
  HAL_UART_Transmit(&huart1, (uint8_t*)echo, strlen(echo), 100);

  if (strcmp(cmd_buf, "1") == 0)
  {
    HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_RESET);
    char msg[32];
    sprintf(msg, "LED0 ON\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else if (strcmp(cmd_buf, "0") == 0)
  {
    HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);
    char msg[32];
    sprintf(msg, "LED0 OFF\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else if (strcmp(cmd_buf, "a") == 0 || strcmp(cmd_buf, "00") == 0)
  {
    // 命令 'a' 或 '00': 查询RTC时间
    RTC_TimeTypeDef t = {0};
    RTC_DateTypeDef d = {0};
    HAL_RTC_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &d, RTC_FORMAT_BIN);
    char msg[32];
    sprintf(msg, "%04u-%02u-%02u %02u:%02u:%02u\r\n",
            (unsigned int)(2000U + d.Year),
            (unsigned int)d.Month,
            (unsigned int)d.Date,
            (unsigned int)t.Hours,
            (unsigned int)t.Minutes,
            (unsigned int)t.Seconds);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else if (strlen(cmd_buf) == 14 && cmd_buf[0] >= '0' && cmd_buf[0] <= '9')
  {
    // 命令格式: 20260205013800 (14位纯数字)
    int yy, mm, dd, hh, mi, ss;
    if (sscanf(cmd_buf, "%4d%2d%2d%2d%2d%2d", &yy, &mm, &dd, &hh, &mi, &ss) == 6)
    {
      RTC_TimeTypeDef t = {0};
      RTC_DateTypeDef d = {0};
      t.Hours = (uint8_t)hh;
      t.Minutes = (uint8_t)mi;
      t.Seconds = (uint8_t)ss;
      t.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
      t.StoreOperation = RTC_STOREOPERATION_RESET;

      d.Year = (uint8_t)(yy >= 2000 ? (yy - 2000) : yy);
      d.Month = (uint8_t)mm;
      d.Date = (uint8_t)dd;
      d.WeekDay = RTC_WeekdayFromDate((uint16_t)yy, (uint8_t)mm, (uint8_t)dd);

      if (HAL_RTC_SetTime(&hrtc, &t, RTC_FORMAT_BIN) == HAL_OK &&
          HAL_RTC_SetDate(&hrtc, &d, RTC_FORMAT_BIN) == HAL_OK)
      {
        HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0x32F2U);
        char msg[32];
        sprintf(msg, "RTC SET OK\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        char msg[32];
        sprintf(msg, "RTC SET FAIL\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
    }
    else
    {
      HAL_UART_Transmit(&huart1, (uint8_t*)"RTC CMD ERR\r\n", 13, 100);
    }
  }
  else if (strcmp(cmd_buf, "cfg") == 0 || strcmp(cmd_buf, "config") == 0)
  {
    char msg[200];
    sprintf(msg, "=== EEPROM 配置 ===\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Magic: 0x%02X\r\n", g_config.magic);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Run Count: %lu\r\n", g_config.run_count);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Screen Brightness: %u\r\n", g_config.screen_brightness);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Screen Auto Off Time: %lu sec\r\n", g_config.screen_off_time);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Screen State: %s\r\n", g_config.screen_state ? "On" : "Off");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Screen On Time: %lu sec\r\n", g_config.screen_on_time);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Screen Off Time: %lu sec\r\n", g_config.screen_off_interval);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Blink Mode: %s\r\n", g_config.screen_blink_mode ? "On" : "Off");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Temperature Compensation: %d.%d C\r\n", g_config.temp_compensation / 10, abs(g_config.temp_compensation % 10));
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Humidity Compensation: %d.%d %%\r\n", g_config.humi_compensation / 10, abs(g_config.humi_compensation % 10));
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 显示实时时间而不是存储的关机时间
    RTC_TimeTypeDef t = {0};
    RTC_DateTypeDef d = {0};
    HAL_RTC_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &d, RTC_FORMAT_BIN);
    sprintf(msg, "Current Time: %04u-%02u-%02u %02u:%02u:%02u\r\n",
            (unsigned int)(2000U + d.Year),
            (unsigned int)d.Month,
            (unsigned int)d.Date,
            (unsigned int)t.Hours,
            (unsigned int)t.Minutes,
            (unsigned int)t.Seconds);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Error Code: %u\r\n", g_config.last_error_code);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Work State: %u\r\n", g_config.last_work_state);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Storage Interval: %u sec\r\n", g_config.sample_interval);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "DHT11 Sensor: %s\r\n", g_config.sensor_dht ? "Enabled" : "Disabled");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "ADXL345 Sensor: %s\r\n", g_config.sensor_adxl ? "Enabled" : "Disabled");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "LDR Sensor: %s\r\n", g_config.sensor_ldr ? "Enabled" : "Disabled");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "GPS Sensor: %s\r\n", g_config.sensor_gps ? "Enabled" : "Disabled");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Config Version: %u\r\n", g_config.config_version);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "====================\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else if (strcmp(cmd_buf, "erase") == 0)
  {
    // 擦除EEPROM中的所有数据
    char msg[100];
    sprintf(msg, "[Config] Erasing EEPROM...\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 擦除EEPROM的每个地址（0-255）
    for (uint16_t addr = 0; addr < 256; addr++)
    {
      AT24CXX_WriteOneByte(addr, 0xFF);
    }
    
    sprintf(msg, "[Config] EEPROM erased successfully!\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 重新初始化EEPROM数据
    sprintf(msg, "[Config] Reinitializing EEPROM...\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    Config_Init();
    
    sprintf(msg, "[Config] EEPROM reinitialized!\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else if (strcmp(cmd_buf, "screen_on") == 0 || strcmp(cmd_buf, "son") == 0)
  {
    // 开启屏幕
    g_config.screen_state = 1;
    OLED_DisplayOn();
    Config_SaveToEEPROM();
    char msg[50];
    sprintf(msg, "[Config] Screen turned on\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else if (strncmp(cmd_buf, "set", 3) == 0)
  {
    // 处理设置命令，支持两种格式：
    // 1. set <param> <value> (标准格式，有空格)
    // 2. set<param><value> (简化格式，无空格)
    char msg[100];
    char param[20];
    int value;
    
    // 尝试解析标准格式：set <param> <value>
    if (sscanf(cmd_buf + 3, " %19s %d", param, &value) == 2)
    {
      // 标准格式解析成功
    }
    // 尝试解析简化格式：set<param><value>
    else if (sscanf(cmd_buf + 3, "%19s%d", param, &value) == 2)
    {
      // 简化格式解析成功
    }
    else
    {
      HAL_UART_Transmit(&huart1, (uint8_t*)"SET CMD ERR: Invalid format\r\n", 30, 100);
      return;
    }
    
    // 根据参数名设置对应的值
    if (strcmp(param, "brightness") == 0 || strcmp(param, "bright") == 0)
    {
      if (value >= 0 && value <= 255)
      {
        g_config.screen_brightness = (uint8_t)value;
        sprintf(msg, "[Config] Set brightness to %d\r\n", value);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        HAL_UART_Transmit(&huart1, (uint8_t*)"SET CMD ERR: Brightness must be 0-255\r\n", 38, 100);
        return;
      }
    }
    else if (strcmp(param, "screen_off") == 0 || strcmp(param, "screen") == 0)
    {
      if (value >= 0)
      {
        g_config.screen_off_time = (uint32_t)value;
        sprintf(msg, "[Config] Set screen off time to %d s\r\n", value);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        HAL_UART_Transmit(&huart1, (uint8_t*)"SET CMD ERR: Screen off time must be >= 0\r\n", 43, 100);
        return;
      }
    }
    else if (strcmp(param, "temp_comp") == 0 || strcmp(param, "temp") == 0)
    {
      if (value >= -1280 && value <= 1279)
      {
        g_config.temp_compensation = (int16_t)value;
        sprintf(msg, "[Config] Set temp compensation to %d.%d C\r\n", value / 10, abs(value % 10));
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        HAL_UART_Transmit(&huart1, (uint8_t*)"SET CMD ERR: Temp compensation must be -128.0 to 127.9\r\n", 52, 100);
        return;
      }
    }
    else if (strcmp(param, "humi_comp") == 0 || strcmp(param, "humi") == 0)
    {
      if (value >= -1280 && value <= 1279)
      {
        g_config.humi_compensation = (int16_t)value;
        sprintf(msg, "[Config] Set humi compensation to %d.%d %%\r\n", value / 10, abs(value % 10));
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        HAL_UART_Transmit(&huart1, (uint8_t*)"SET CMD ERR: Humi compensation must be -128.0 to 127.9\r\n", 52, 100);
        return;
      }
    }
    else if (strcmp(param, "sample_interval") == 0 || strcmp(param, "sample") == 0)
    {
      if (value >= 1 && value <= 65535)
      {
        g_config.sample_interval = (uint16_t)value;
        sprintf(msg, "[Config] Set sample interval to %d s\r\n", value);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        HAL_UART_Transmit(&huart1, (uint8_t*)"SET CMD ERR: Sample interval must be 1-65535\r\n", 45, 100);
        return;
      }
    }
    else
    {
      sprintf(msg, "SET CMD ERR: Unknown parameter '%s'\r\n", param);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      return;
    }
    
    // 保存修改后的值到EEPROM
    Config_SaveToEEPROM();
    sprintf(msg, "[Config] Changes saved to EEPROM\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else if (strncmp(cmd_buf, "s", 1) == 0)
  {
    // 处理简短设置命令，格式：s<缩写><值>
    // 例如：sb200 表示设置亮度为200
    //       so30  表示设置屏幕关闭时间为30秒
    //       st5   表示设置温度补偿为0.5度
    //       sh-3  表示设置湿度补偿为-0.3%
    //       si10  表示设置采样间隔为10秒
    char msg[100];
    char cmd_char;
    int value;
    
    // 尝试解析简短命令格式：s<缩写><值>
    if (sscanf(cmd_buf + 1, "%c%d", &cmd_char, &value) != 2)
    {
      HAL_UART_Transmit(&huart1, (uint8_t*)"CMD ERR: Invalid format\r\n", 25, 100);
      return;
    }
    
    // 根据缩写设置对应的值
    if (cmd_char == 'b') // brightness
    {
      if (value >= 0 && value <= 255)
      {
        g_config.screen_brightness = (uint8_t)value;
        sprintf(msg, "[Config] Set brightness to %d\r\n", value);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        HAL_UART_Transmit(&huart1, (uint8_t*)"CMD ERR: Brightness must be 0-255\r\n", 36, 100);
        return;
      }
    }
    else if (cmd_char == 'o') // screen_off 或 screen_on/off cycle
    {
      // 检查是否包含逗号，支持so12,10格式
      char* comma_pos = strchr(cmd_buf + 2, ',');
      if (comma_pos)
      {
        // 格式：so<on_time>,<off_time>
        int on_time, off_time;
        if (sscanf(cmd_buf + 2, "%d,%d", &on_time, &off_time) == 2)
        {
          if (on_time >= 1 && off_time >= 1)
          {
            g_config.screen_on_time = on_time;
            g_config.screen_off_interval = off_time;
            g_config.screen_blink_mode = 1;
            g_config.screen_state = 1;
            OLED_DisplayOn();
            sprintf(msg, "[Config] Screen cycle set: on %d s, off %d s\r\n", on_time, off_time);
            HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
          }
          else
          {
            HAL_UART_Transmit(&huart1, (uint8_t*)"CMD ERR: Times must be >= 1\r\n", 33, 100);
            return;
          }
        }
        else
        {
          HAL_UART_Transmit(&huart1, (uint8_t*)"CMD ERR: Invalid format, use so<on>,<off>\r\n", 46, 100);
          return;
        }
      }
      else
      {
        // 原格式：so<value> 设置屏幕关闭时间
        if (value >= 0)
        {
          g_config.screen_off_time = (uint32_t)value;
          g_config.screen_blink_mode = 0;
          sprintf(msg, "[Config] Set screen off time to %d s\r\n", value);
          HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        }
        else
        {
          HAL_UART_Transmit(&huart1, (uint8_t*)"CMD ERR: Screen off time must be >= 0\r\n", 41, 100);
          return;
        }
      }
    }
    else if (cmd_char == 't') // temp_compensation
    {
      if (value >= -1280 && value <= 1279)
      {
        g_config.temp_compensation = (int16_t)value;
        sprintf(msg, "[Config] Set temp compensation to %d.%d C\r\n", value / 10, abs(value % 10));
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        HAL_UART_Transmit(&huart1, (uint8_t*)"CMD ERR: Temp compensation must be -128.0 to 127.9\r\n", 50, 100);
        return;
      }
    }
    else if (cmd_char == 'h') // humi_compensation
    {
      if (value >= -1280 && value <= 1279)
      {
        g_config.humi_compensation = (int16_t)value;
        sprintf(msg, "[Config] Set humi compensation to %d.%d %%\r\n", value / 10, abs(value % 10));
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        HAL_UART_Transmit(&huart1, (uint8_t*)"CMD ERR: Humi compensation must be -128.0 to 127.9\r\n", 50, 100);
        return;
      }
    }
    else if (cmd_char == 'i') // sample_interval
    {
      if (value >= 1 && value <= 65535)
      {
        g_config.sample_interval = (uint16_t)value;
        sprintf(msg, "[Config] Set sample interval to %d s\r\n", value);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        HAL_UART_Transmit(&huart1, (uint8_t*)"CMD ERR: Sample interval must be 1-65535\r\n", 43, 100);
        return;
      }
    }
    else if (cmd_char == 'd') // DHT11 sensor
    {
      g_config.sensor_dht = (value > 0) ? 1 : 0;
      sprintf(msg, "[Config] DHT11 sensor %s\r\n", g_config.sensor_dht ? "enabled" : "disabled");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
    else if (cmd_char == 'a') // ADXL345 sensor
    {
      g_config.sensor_adxl = (value > 0) ? 1 : 0;
      sprintf(msg, "[Config] ADXL345 sensor %s\r\n", g_config.sensor_adxl ? "enabled" : "disabled");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
    else if (cmd_char == 'l') // LDR sensor
    {
      g_config.sensor_ldr = (value > 0) ? 1 : 0;
      sprintf(msg, "[Config] LDR sensor %s\r\n", g_config.sensor_ldr ? "enabled" : "disabled");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
    else if (cmd_char == 'g') // GPS sensor
    {
      g_config.sensor_gps = (value > 0) ? 1 : 0;
      sprintf(msg, "[Config] GPS sensor %s\r\n", g_config.sensor_gps ? "enabled" : "disabled");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
    else if (cmd_char == 'n') // screen_on/off (sn1=常亮, sn0=常灭)
    {
      if (value == 1)
      {
        // 常亮模式
        g_config.screen_state = 1;
        g_config.screen_off_time = 0;
        g_config.screen_blink_mode = 0;
        OLED_DisplayOn();
        sprintf(msg, "[Config] Screen set to always on\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else if (value == 0)
      {
        // 常灭模式
        g_config.screen_state = 0;
        g_config.screen_off_time = 0;
        g_config.screen_blink_mode = 0;
        OLED_DisplayOff();
        sprintf(msg, "[Config] Screen set to always off\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        // 无效参数
        HAL_UART_Transmit(&huart1, (uint8_t*)"CMD ERR: sn command requires 0 or 1\r\n", 41, 100);
        return;
      }
    }
    else
    {
      sprintf(msg, "CMD ERR: Unknown command '%c'\r\n", cmd_char);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      return;
    }
    
    // 保存修改后的值到EEPROM
    Config_SaveToEEPROM();
    sprintf(msg, "[Config] Changes saved to EEPROM\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else
  {
    // 未识别的命令，输出提示
    char err_msg[80];
    sprintf(err_msg, "Unknown CMD (len=%d)\r\n", (int)strlen(cmd_buf));
    HAL_UART_Transmit(&huart1, (uint8_t*)err_msg, strlen(err_msg), 100);
  }
}



static void LogQueuePutOrDropOldest(const SensorLogData_t *data, const char *tag)
{
  if (osMessageQueuePut(csvDataQueueHandle, data, 0, 0) == osOK)
  {
    return;
  }

  SensorLogData_t drop;
  if (osMessageQueueGet(csvDataQueueHandle, &drop, NULL, 0) == osOK)
  {
    if (osMessageQueuePut(csvDataQueueHandle, data, 0, 0) == osOK)
    {
      return;
    }
  }

  if (tag != NULL)
  {
    char msg[80];
    sprintf(msg, "[%s] Log queue full!\r\n", tag);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
}

static uint8_t RTC_WeekdayFromDate(uint16_t year, uint8_t month, uint8_t day)
{
  static const uint8_t t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  if (month < 3)
  {
    year -= 1;
  }
  uint8_t w = (uint8_t)((year + year / 4 - year / 100 + year / 400 + t[month - 1] + day) % 7U);
  if (w == 0)
  {
    w = 7;
  }
  return w;
}

static uint32_t RecoverLastLogIndex(const char *path)
{
  FIL file;
  FRESULT res;
  uint32_t last_id = 0;

  res = f_open(&file, path, FA_READ);
  if (res != FR_OK) return 0;

  FSIZE_t size = f_size(&file);
  if (size == 0)
  {
    f_close(&file);
    return 0;
  }

  char buf[129] = {0};
  uint32_t br;
  FSIZE_t seek_addr = (size >= 128) ? (size - 128) : 0;

  f_lseek(&file, seek_addr);
  f_read(&file, buf, 128, (UINT*)&br);
  f_close(&file);

  if (br == 0) return 0;

  int i = br - 1;

  while (i >= 0 && (buf[i] == '\n' || buf[i] == '\r' || buf[i] == '\0' || buf[i] == ' '))
  {
    i--;
  }

  while (i >= 0 && buf[i] != '\n')
  {
    i--;
  }

  char *line_start = &buf[i + 1];

  last_id = (uint32_t)atoi(line_start);

  return last_id;
}

static uint8_t RecoverTimeFromCSV(const char *path, TimeInfo_t *time_info)
{
  FIL file;
  FRESULT res;
  uint8_t success = 0;

  res = f_open(&file, path, FA_READ);
  if (res != FR_OK) return 0;

  FSIZE_t size = f_size(&file);
  if (size == 0)
  {
    f_close(&file);
    return 0;
  }

  char buf[256] = {0};
  uint32_t br;
  FSIZE_t seek_addr = (size >= 256) ? (size - 256) : 0;

  f_lseek(&file, seek_addr);
  f_read(&file, buf, 255, (UINT*)&br);
  f_close(&file);

  if (br == 0) return 0;

  int i = br - 1;

  while (i >= 0 && (buf[i] == '\n' || buf[i] == '\r' || buf[i] == '\0' || buf[i] == ' '))
  {
    i--;
  }

  while (i >= 0 && buf[i] != '\n')
  {
    i--;
  }

  char *line_start = &buf[i + 1];

  int year, month, day, hour, minute, second;
  if (sscanf(line_start, "%*d,%d-%d-%d %d:%d:%d", &year, &month, &day, &hour, &minute, &second) == 6)
  {
    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};

    sTime.Hours = (uint8_t)hour;
    sTime.Minutes = (uint8_t)minute;
    sTime.Seconds = (uint8_t)second;
    sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
    sTime.StoreOperation = RTC_STOREOPERATION_RESET;

    sDate.Year = (uint8_t)(year >= 2000 ? (year - 2000) : year);
    sDate.Month = (uint8_t)month;
    sDate.Date = (uint8_t)day;
    sDate.WeekDay = RTC_WeekdayFromDate((uint16_t)year, (uint8_t)month, (uint8_t)day);

    if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) == HAL_OK &&
        HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN) == HAL_OK)
    {
      success = 1;
      
      // 更新时间信息
      if (time_info != NULL)
      {
        time_info->year = (uint16_t)year;
        time_info->month = (uint8_t)month;
        time_info->day = (uint8_t)day;
        time_info->hour = (uint8_t)hour;
        time_info->minute = (uint8_t)minute;
        time_info->second = (uint8_t)second;
      }
    }
  }

  return success;
}
/* USER CODE END Application */

