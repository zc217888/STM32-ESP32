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
#include <stdbool.h>

#include "gpio.h"
#include "usart.h"
#include "dht11.h"
#include "atgm336h.h"
#include "oled_driver.h"
#include "adxl345.h"
#include "ldr.h"
#include "fatfs.h"
#include "uart_comm.h"

/* 外部声明 USART6 DMA 句柄 */
extern DMA_HandleTypeDef hdma_usart6_rx;

/* 外部声明 UART DMA 缓冲区 */
extern uint8_t g_uart_dma_buffer[];

/* UART DMA 缓冲区大小 */
#define UART_DMA_BUFFER_SIZE 4096
#include "rtc.h"
#include "spi.h"
#include "24cxx.h"
#include "uart_comm.h"
#include "delay.h"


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
extern uint8_t uart1_rx_byte;
extern volatile uint8_t uart1_cmd_len;
extern volatile uint32_t uart1_last_rx_tick;
extern char uart1_cmd_buf[64];

/* 全局FatFS初始化状态 */
volatile uint8_t fs_initialized = 0;

/* OTA传输状态标志 */
volatile uint8_t ota_in_progress = 0;

/* OTA握手包待处理缓冲区 (在 uart_comm.c 中定义) */
extern OTA_Handshake_t g_pending_ota_handshake;

/* 外部声明：文件传输上下文 */
extern FileTransferContext_t g_file_transfer_ctx;

/* 外部声明：UART通信 */
extern HAL_StatusTypeDef UART_Comm_SendFileAck(uint32_t packet_index, uint8_t status);

/* 外部声明：文件句柄和上下文 */
extern FIL g_file_handle;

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
void ProcessCommand(char *cmd_buf);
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
  
  // 读取备份寄存器值
  uint32_t bkp_value = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1);
  char msg[100];
  sprintf(msg, "[Config] RTC backup register value: 0x%08X\r\n", bkp_value);
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  
  // 显示EEPROM中保存的时间
  sprintf(msg, "[Config] EEPROM time: %04u-%02u-%02u %02u:%02u:%02u\r\n",
          g_config.last_poweroff_time.year, g_config.last_poweroff_time.month, g_config.last_poweroff_time.day,
          g_config.last_poweroff_time.hour, g_config.last_poweroff_time.minute, g_config.last_poweroff_time.second);
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

  // 读取当前RTC时间，验证RTC是否正常工作
  RTC_TimeTypeDef current_time = {0};
  RTC_DateTypeDef current_date = {0};
  if (HAL_RTC_GetTime(&hrtc, &current_time, RTC_FORMAT_BIN) == HAL_OK &&
      HAL_RTC_GetDate(&hrtc, &current_date, RTC_FORMAT_BIN) == HAL_OK)
  {
    sprintf(msg, "[Config] Current RTC time: %04u-%02u-%02u %02u:%02u:%02u\r\n",
            2000 + current_date.Year, current_date.Month, current_date.Date,
            current_time.Hours, current_time.Minutes, current_time.Seconds);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else
  {
    sprintf(msg, "[Config] Failed to read current RTC time\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }

  // 检查RTC时间是否合理，即使备份寄存器有效
  uint8_t need_restore_time = 0;
  if (current_date.Year < 26 || // 2026年以前
      (current_date.Year == 0 && current_date.Month == 1 && current_date.Date == 1)) // 2000-01-01
  {
    need_restore_time = 1;
    sprintf(msg, "[Config] RTC time is invalid (too old), need to restore\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }

  // 若RTC掉电（备份寄存器无效）或时间不合理，用EEPROM中的时间恢复
  if (bkp_value != 0x32F2U || need_restore_time)
  {
    sprintf(msg, "[Config] Restoring time from EEPROM\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};

    // 检查EEPROM中的时间是否有效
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
        sprintf(msg, "[Config] RTC restored from EEPROM: %04u-%02u-%02u %02u:%02u:%02u\r\n",
                g_config.last_poweroff_time.year, g_config.last_poweroff_time.month, g_config.last_poweroff_time.day,
                g_config.last_poweroff_time.hour, g_config.last_poweroff_time.minute, g_config.last_poweroff_time.second);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
      else
      {
        sprintf(msg, "[Config] Failed to set RTC time from EEPROM\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
    }
    else
    {
      sprintf(msg, "[Config] EEPROM time is invalid, initializing with default time\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      
      // 使用默认时间
      sTime.Hours = 12;
      sTime.Minutes = 0;
      sTime.Seconds = 0;
      sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
      sTime.StoreOperation = RTC_STOREOPERATION_RESET;

      sDate.Year = 26; // 2026
      sDate.Month = 2;
      sDate.Date = 22;
      sDate.WeekDay = RTC_WeekdayFromDate(2026, 2, 22);

      if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) == HAL_OK &&
          HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN) == HAL_OK)
      {
        HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0x32F2U);
        sprintf(msg, "[Config] RTC initialized with default time: 2026-02-22 12:00:00\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        
        // 更新EEPROM中的时间
        g_config.last_poweroff_time.year = 2026;
        g_config.last_poweroff_time.month = 2;
        g_config.last_poweroff_time.day = 22;
        g_config.last_poweroff_time.hour = 12;
        g_config.last_poweroff_time.minute = 0;
        g_config.last_poweroff_time.second = 0;
        Config_SavePoweroffTime();
      }
      else
      {
        sprintf(msg, "[Config] Failed to initialize RTC with default time\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      }
    }
  }
  else
  {
    sprintf(msg, "[Config] RTC backup register valid and time is reasonable, RTC is running normally\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  
  // 再次读取RTC时间，确认最终状态
  RTC_TimeTypeDef final_time = {0};
  RTC_DateTypeDef final_date = {0};
  if (HAL_RTC_GetTime(&hrtc, &final_time, RTC_FORMAT_BIN) == HAL_OK &&
      HAL_RTC_GetDate(&hrtc, &final_date, RTC_FORMAT_BIN) == HAL_OK)
  {
    sprintf(msg, "[Config] Final RTC time: %04u-%02u-%02u %02u:%02u:%02u\r\n",
            2000 + final_date.Year, final_date.Month, final_date.Date,
            final_time.Hours, final_time.Minutes, final_time.Seconds);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else
  {
    sprintf(msg, "[Config] Failed to read final RTC time\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }

  
  uint32_t key_count = 0;
  SensorData_t latest_data = {0};
  uint32_t last_refresh_time = 0;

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

    // 3. 每 1 秒刷新一次 OLED 显示
    if (HAL_GetTick() - last_refresh_time >= 1000)
    {
      last_refresh_time = HAL_GetTick();
      
      // 取出最新传感器数据
      osMessageQueueGet(sensorQueueHandle, &latest_data, NULL, 0);
      
      // 清屏后重绘，避免残影/字形异常
      OLED_Clear();

      // 读取当前时间
      RTC_TimeTypeDef sTime = {0};
      RTC_DateTypeDef sDate = {0};
      char time_str[20];
      char date_str[20];
      
      if (HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN) == HAL_OK &&
          HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN) == HAL_OK)
      {
        sprintf(time_str, "%02u:%02u:%02u", sTime.Hours, sTime.Minutes, sTime.Seconds);
        sprintf(date_str, "%04u-%02u-%02u", 2000 + sDate.Year, sDate.Month, sDate.Date);
      }
      else
      {
        sprintf(time_str, "--:--:--");
        sprintf(date_str, "----/--/--");
      }

      // 显示时间和日期
      OLED_ShowString(0, 0, time_str);
      OLED_ShowString(0, 16, date_str);

      // 显示温度
      OLED_ShowString(0, 32, "tmp");
      char temp_str[6];
      sprintf(temp_str, "%dC", latest_data.temp);
      OLED_ShowString(4 * 8, 32, temp_str);

      // 显示湿度
      OLED_ShowString(8 * 8, 32, "humi");
      char humi_str[6];
      sprintf(humi_str, "%d%%", latest_data.humi);
      OLED_ShowString(12 * 8, 32, humi_str);

      // 显示光敏电阻状态
      OLED_ShowString(0, 48, "ldr");
      char ldr_str[4];
      uint32_t ldr_state = (latest_data.adc != 0) ? 1U : 0U;
      sprintf(ldr_str, "%lu", ldr_state);
      OLED_ShowString(4 * 8, 48, ldr_str);

      OLED_Refresh();
    }

    // 只显示接收到的数据（每 3 秒检查一次）
    // 注意：这个调试代码会清空缓冲区，干扰OTA传输，注释掉
    /*
    static uint32_t last_rx_check = 0;
    if (HAL_GetTick() - last_rx_check > 3000) {
      last_rx_check = HAL_GetTick();
      
      extern volatile uint16_t usart6_rx_index;
      extern uint8_t usart6_rx_buffer[];
      
      if (usart6_rx_index > 0) {
        char msg[100];
        sprintf(msg, "RX: ");
        for (int i = 0; i < usart6_rx_index && i < 8; i++) {
          sprintf(msg + strlen(msg), "%02X ", usart6_rx_buffer[i]);
        }
        strcat(msg, "\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        
        // 清除缓冲区
        usart6_rx_index = 0;
      }
    }
    */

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
    // 已注释掉，因为不需要打印原始 NMEA 数据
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
  
  // 上次的传感器数据，用于数据未刷新时
  SensorLogData_t last_dht_data = {0};
  SensorLogData_t last_ldr_data = {0};
  SensorLogData_t last_adxl_data = {0};
  SensorLogData_t last_gps_data = {0};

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
    
    // 检查OTA传输是否正在进行
    if (ota_in_progress) {
      osDelay(50);
      continue;
    }
    
    // 检查是否有待处理的OTA握手包
    if (g_pending_ota_handshake.ready) {
      char msg[128];
      
      g_pending_ota_handshake.ready = 0;
      ota_in_progress = 1;
      
      sprintf(msg, "[Storage] Processing OTA handshake: %s\r\n", g_pending_ota_handshake.handshake.file_name);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      
      // 调试：打印文件名hex
      sprintf(msg, "[Storage] Filename hex: ");
      for(int i=0; i<20; i++) {
        sprintf(msg+strlen(msg), "%02X ", g_pending_ota_handshake.handshake.file_name[i]);
      }
      strcat(msg, "\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      
      // 打印文件名长度和每个字符的ASCII值
      int name_len = strlen(g_pending_ota_handshake.handshake.file_name);
      sprintf(msg, "[Storage] Filename len=%d, chars: ", name_len);
      for(int i=0; i<name_len && i<19; i++) {
        sprintf(msg+strlen(msg), "%c(%02X) ", g_pending_ota_handshake.handshake.file_name[i], g_pending_ota_handshake.handshake.file_name[i]);
      }
      strcat(msg, "\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      
      // 创建OTA目录(如果不存在)
      FRESULT fres = f_mkdir("0:/OTA");
      sprintf(msg, "[Storage] f_mkdir result: %d\r\n", fres);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      
      // 重新挂载FatFS，确保工作目录正确
      extern char USERPath[4];
      fres = f_mount(&USERFatFS, USERPath, 0);  // 卸载
      fres = f_mount(&USERFatFS, USERPath, 1);   // 重新挂载
      sprintf(msg, "[Storage] f_mount result: %d\r\n", fres);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      
      if (fres != FR_OK && fres != FR_NO_PATH) {
        sprintf(msg, "[Storage] OTA mkdir failed (FR=%d)\r\n", fres);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        ota_in_progress = 0;
      }
      else {
        // 打开文件
        char file_path[100];
        sprintf(file_path, "0:/OTA/%s", g_pending_ota_handshake.handshake.file_name);
        
        // 调试：打印完整路径
        sprintf(msg, "[Storage] Opening: %s\r\n", file_path);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        
        fres = f_open(&g_file_handle, file_path, FA_CREATE_ALWAYS | FA_WRITE);
        
        if (fres != FR_OK) {
          sprintf(msg, "[Storage] OTA file open failed (FR=%d)\r\n", fres);
          HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
          ota_in_progress = 0;
        }
        else {
          // 初始化传输上下文
          g_file_transfer_ctx.state = FILE_TRANSFER_HANDSHAKE;
          g_file_transfer_ctx.file_size = g_pending_ota_handshake.handshake.file_size;
          g_file_transfer_ctx.packet_size = g_pending_ota_handshake.handshake.packet_size;
          g_file_transfer_ctx.file_crc16 = g_pending_ota_handshake.handshake.crc16;
          strncpy(g_file_transfer_ctx.file_name, g_pending_ota_handshake.handshake.file_name, sizeof(g_file_transfer_ctx.file_name) - 1);
          g_file_transfer_ctx.file_name[sizeof(g_file_transfer_ctx.file_name) - 1] = '\0';
          g_file_transfer_ctx.total_packets = (g_pending_ota_handshake.handshake.file_size + g_pending_ota_handshake.handshake.packet_size - 1) / g_pending_ota_handshake.handshake.packet_size;
          g_file_transfer_ctx.current_packet = 0;
          g_file_transfer_ctx.received_size = 0;
          g_file_transfer_ctx.calculated_crc16 = 0xFFFF;
          g_file_transfer_ctx.last_activity_time = HAL_GetTick();
          
          // 发送ACK（发送下一个期望的包索引）
          UART_Comm_SendFileAck(1, 0);
          
          // 更新状态
          g_file_transfer_ctx.state = FILE_TRANSFER_DATA_TRANSFER;
          
          sprintf(msg, "[Storage] OTA handshake done, ready for data\r\n");
          HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        }
      }
      
      // 继续循环，不写入传感器数据
      osDelay(10);
      continue;
    }
    
    // 每 10 秒存储一次数据
    if (HAL_GetTick() - last_write_tick < 10000)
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

        // 读完队列剩余数据并更新上次数据缓存
        while (osMessageQueueGet(csvDataQueueHandle, &log_data, NULL, 0) == osOK)
        {
          // 更新对应传感器的上次数据
          switch (log_data.type)
          {
            case SENSOR_LOG_DHT:
              last_dht_data = log_data;
              break;
            case SENSOR_LOG_LDR:
              last_ldr_data = log_data;
              break;
            case SENSOR_LOG_ADXL:
              last_adxl_data = log_data;
              break;
            case SENSOR_LOG_GPS:
              last_gps_data = log_data;
              break;
          }
          wrote_any = 1;
        }

        // 使用最新数据（队列数据或上次缓存）生成一行记录
        log_index++;
        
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

        // 使用上次缓存的数据
        if (last_dht_data.temp != 0 || last_dht_data.humi != 0)
        {
          snprintf(temp_buf, sizeof(temp_buf), "%u", last_dht_data.temp);
          snprintf(humi_buf, sizeof(humi_buf), "%u", last_dht_data.humi);
          temp_str = temp_buf;
          humi_str = humi_buf;
        }
        
        if (last_ldr_data.ldr_state != 0)
        {
          snprintf(ldr_buf, sizeof(ldr_buf), "%u", (unsigned int)last_ldr_data.ldr_state);
          ldr_str = ldr_buf;
        }
        else if (last_adxl_data.ldr_state != 0)
        {
          snprintf(ldr_buf, sizeof(ldr_buf), "%u", (unsigned int)last_adxl_data.ldr_state);
          ldr_str = ldr_buf;
        }
        
        if (last_adxl_data.adxl_x != 0 || last_adxl_data.adxl_y != 0 || last_adxl_data.adxl_z != 0)
        {
          snprintf(adxl_x_buf, sizeof(adxl_x_buf), "%.3f", last_adxl_data.adxl_x);
          snprintf(adxl_y_buf, sizeof(adxl_y_buf), "%.3f", last_adxl_data.adxl_y);
          snprintf(adxl_z_buf, sizeof(adxl_z_buf), "%.3f", last_adxl_data.adxl_z);
          adxl_x_str = adxl_x_buf;
          adxl_y_str = adxl_y_buf;
          adxl_z_str = adxl_z_buf;
        }
        
        if (last_gps_data.gps_valid)
        {
          snprintf(gps_lat_buf, sizeof(gps_lat_buf), "%.6f", last_gps_data.gps_lat);
          snprintf(gps_lon_buf, sizeof(gps_lon_buf), "%.6f", last_gps_data.gps_lon);
          gps_lat_str = gps_lat_buf;
          gps_lon_str = gps_lon_buf;
        }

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
  uint32_t last_time_save = 0;
  uint32_t last_time_sync = 0;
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
    
    // 每 60 秒保存一次当前时间到 EEPROM
    if (HAL_GetTick() - last_time_save >= 60000)
    {
      last_time_save = HAL_GetTick();
      Config_SavePoweroffTime();
    }
    
    // 每 30 秒请求 ESP32 同步网络时间
    if (HAL_GetTick() - last_time_sync >= 30000)
    {
      last_time_sync = HAL_GetTick();
      UART_Comm_SendTimeSyncRequest();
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
   * Task_WIFI: USART6 串口双向通讯任务
   * 
   * 流程:
   *   1. 初始化UART通信模块
   *   2. 处理接收超时
   *   3. 验证接收到的数据包
   *   4. 定期发送传感器数据
   *   5. 周期10ms循环
   * ============================================================================ */
  
  /* 初始化UART通信模块 */
  UART_Comm_Init();
  
  uint32_t last_sensor_send = 0;
  
  /* 主循环 */
  for(;;)
  {
    /* 1. 处理DMA接收的数据 */
    UART_Comm_ProcessInterruptData();
    
    /* 2. 处理接收超时 */
    UART_Comm_ProcessRxTimeout();
    
    /* 3. 处理YMODEM超时 */
    UART_Comm_ProcessYmodemTimeout();
    
    /* 4. 验证接收到的完整数据包 */
    const UART_CommState_t* state = UART_Comm_GetState();
    if (state->rx_state == UART_STATE_VALIDATE)
    {
      UART_Comm_ValidateRxPacket();
    }
    
    /* 5. 定期发送传感器数据 */
    if (HAL_GetTick() - last_sensor_send > 1000)  /* 每1秒发送一次 */
    {
      last_sensor_send = HAL_GetTick();
      
      UART_Comm_SendSensorData();
    }
    
    /* 延迟10ms，降低CPU占用 */
    osDelay(10);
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
  // 如果OTA传输正在进行，跳过配置写入
  if (ota_in_progress) {
    return;
  }
  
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

void ProcessCommand(char *cmd_buf)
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
  else if (strcmp(cmd_buf, "OTA") == 0)
  {
    // 处理OTA命令
    char msg[100];
    sprintf(msg, "OTA command received! Starting OTA update...\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 发送OTA请求到ESP32
    HAL_StatusTypeDef ota_status = UART_Comm_SendOTA_Request();
    if (ota_status == HAL_OK)
    {
      sprintf(msg, "OTA request sent successfully!\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      
      // 设置OTA更新标志位
      extern volatile uint8_t ota_update_flag;
      ota_update_flag = 1;
    }
    else
    {
      sprintf(msg, "Failed to send OTA request!\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
  }
  else if (strcmp(cmd_buf, "top") == 0 || strcmp(cmd_buf, "task") == 0 || strcmp(cmd_buf, "ps") == 0)
  {
    // FreeRTOS 系统状态命令 - 显示任务信息和内存使用
    char msg[256];
    UBaseType_t num_tasks;
    TaskStatus_t *task_array;
    uint32_t total_run_time;
    UBaseType_t i;
    
    // 获取任务数量
    num_tasks = uxTaskGetNumberOfTasks();
    
    // 分配内存
    task_array = (TaskStatus_t *)pvPortMalloc(num_tasks * sizeof(TaskStatus_t));
    if (task_array == NULL)
    {
      HAL_UART_Transmit(&huart1, (uint8_t*)"Memory alloc failed!\r\n", 24, 100);
      return;
    }
    
    // 获取所有任务状态
    num_tasks = uxTaskGetSystemState(task_array, num_tasks, &total_run_time);
    
    // 打印标题
    sprintf(msg, "\r\n========== FreeRTOS System Info ==========\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Total Tasks: %u\r\n", (unsigned int)num_tasks);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 打印内存信息
    sprintf(msg, "---------- Heap Info (bytes) ----------\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Free Heap: %lu\r\n", (unsigned long)xPortGetFreeHeapSize());
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Min Ever Free: %lu\r\n", (unsigned long)xPortGetMinimumEverFreeHeapSize());
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "Total Heap Size: %lu\r\n", (unsigned long)configTOTAL_HEAP_SIZE);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 打印任务列表
    sprintf(msg, "------------- Task List ---------------\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    sprintf(msg, "%-12s StkCur StkMin  Prio   CPU%%  State\r\n", "Name");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    sprintf(msg, "------------------------------------------------\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    for (i = 0; i < num_tasks; i++)
    {
      UBaseType_t stack_used = task_array[i].usStackHighWaterMark;
      UBaseType_t stack_min = task_array[i].usStackHighWaterMark;
      UBaseType_t priority = task_array[i].uxCurrentPriority;
      uint32_t cpu_percent = 0;
      
      if (total_run_time > 0)
      {
        cpu_percent = (task_array[i].ulRunTimeCounter * 100) / total_run_time;
      }
      
      // 获取任务状态描述
      const char *state_str;
      switch (task_array[i].eCurrentState)
      {
        case eRunning:   state_str = "Running"; break;
        case eReady:     state_str = "Ready"; break;
        case eBlocked:   state_str = "Blocked"; break;
        case eSuspended: state_str = "Suspend"; break;
        case eDeleted:   state_str = "Deleted"; break;
        default:         state_str = "Unknown"; break;
      }
      
      // 格式化输出
      if (stack_used >= 1024)
        sprintf(msg, "%-12s %5lu  %5lu  %5u   %3lu%%  %s\r\n",
                task_array[i].pcTaskName,
                (unsigned long)(task_array[i].usStackHighWaterMark * 4),
                (unsigned long)(stack_min * 4),
                (unsigned int)priority,
                cpu_percent,
                state_str);
      else
        sprintf(msg, "%-12s %5lu  %5lu  %5u   %3lu%%  %s\r\n",
                task_array[i].pcTaskName,
                (unsigned long)(task_array[i].usStackHighWaterMark * 4),
                (unsigned long)(stack_min * 4),
                (unsigned int)priority,
                cpu_percent,
                state_str);
      
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
    
    sprintf(msg, "========================================\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    sprintf(msg, "Note: StkCur/StkMin = used bytes (stack size in words * 4)\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 释放内存
    vPortFree(task_array);
  }
  else if (strcmp(cmd_buf, "ls") == 0 || strcmp(cmd_buf, "dir") == 0)
  {
    // 列出文件命令 - 显示文件夹和文件大小
    if (!fs_initialized)
    {
      HAL_UART_Transmit(&huart1, (uint8_t*)"File system not initialized!\r\n", 32, 100);
      return;
    }
    
    char msg[128];
    DIR dir;
    FILINFO fno;
    FRESULT fres;
    uint32_t total_size = 0;
    uint16_t file_count = 0;
    uint16_t dir_count = 0;
    
    // 先列出根目录
    sprintf(msg, "\r\n=== Flash File System ===\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 遍历根目录
    fres = f_opendir(&dir, "0:/");
    if (fres == FR_OK)
    {
      while (f_readdir(&dir, &fno) == FR_OK && fno.fname[0])
      {
        if (fno.fattrib & AM_DIR)
        {
          // 是文件夹
          dir_count++;
          sprintf(msg, "[DIR]  %s/\r\n", fno.fname);
          HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        }
        else
        {
          // 是文件
          file_count++;
          total_size += fno.fsize;
          
          // 格式化文件大小
          if (fno.fsize < 1024)
            sprintf(msg, "       %s (%lu B)\r\n", fno.fname, (unsigned long)fno.fsize);
          else if (fno.fsize < 1024 * 1024)
            sprintf(msg, "       %s (%lu.%lu KB)\r\n", fno.fname, (unsigned long)(fno.fsize / 1024), (unsigned long)((fno.fsize % 1024) * 10 / 1024));
          else
            sprintf(msg, "       %s (%lu.%lu MB)\r\n", fno.fname, (unsigned long)(fno.fsize / (1024 * 1024)), (unsigned long)((fno.fsize % (1024 * 1024)) * 10 / (1024 * 1024)));
          
          HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        }
      }
      f_closedir(&dir);
    }
    
    // 显示统计信息
    sprintf(msg, "----------------------\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    sprintf(msg, "Total: %u files, %u folders\r\n", file_count, dir_count);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    if (total_size < 1024)
      sprintf(msg, "Total size: %lu B\r\n", (unsigned long)total_size);
    else if (total_size < 1024 * 1024)
      sprintf(msg, "Total size: %lu.%lu KB\r\n", (unsigned long)(total_size / 1024), (unsigned long)((total_size % 1024) * 10 / 1024));
    else
      sprintf(msg, "Total size: %lu.%lu MB\r\n", (unsigned long)(total_size / (1024 * 1024)), (unsigned long)((total_size % (1024 * 1024)) * 10 / (1024 * 1024)));
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 列出各子目录
    fres = f_opendir(&dir, "0:/");
    if (fres == FR_OK)
    {
      while (f_readdir(&dir, &fno) == FR_OK && fno.fname[0])
      {
        if (fno.fattrib & AM_DIR)
        {
          char sub_dir[64];
          sprintf(sub_dir, "0:/%s", fno.fname);
          
          DIR subdir;
          uint16_t sub_file_count = 0;
          uint32_t sub_total_size = 0;
          
          fres = f_opendir(&subdir, sub_dir);
          if (fres == FR_OK)
          {
            sprintf(msg, "\n[%s/]\r\n", fno.fname);
            HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
            
            while (f_readdir(&subdir, &fno) == FR_OK && fno.fname[0])
            {
              if (!(fno.fattrib & AM_DIR))
              {
                sub_file_count++;
                sub_total_size += fno.fsize;
                
                if (fno.fsize < 1024)
                  sprintf(msg, "       %s (%lu B)\r\n", fno.fname, (unsigned long)fno.fsize);
                else if (fno.fsize < 1024 * 1024)
                  sprintf(msg, "       %s (%lu.%lu KB)\r\n", fno.fname, (unsigned long)(fno.fsize / 1024), (unsigned long)((fno.fsize % 1024) * 10 / 1024));
                else
                  sprintf(msg, "       %s (%lu.%lu MB)\r\n", fno.fname, (unsigned long)(fno.fsize / (1024 * 1024)), (unsigned long)((fno.fsize % (1024 * 1024)) * 10 / (1024 * 1024)));
                
                HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
              }
            }
            f_closedir(&subdir);
            
            sprintf(msg, "  Subtotal: %u files\r\n", sub_file_count);
            HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
          }
        }
      }
      f_closedir(&dir);
    }
    
    sprintf(msg, "======================\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  }
  else if (strncmp(cmd_buf, "rm ", 3) == 0)
  {
    // 删除文件命令 - 格式: rm <filename>
    if (!fs_initialized)
    {
      HAL_UART_Transmit(&huart1, (uint8_t*)"File system not initialized!\r\n", 32, 100);
      return;
    }
    
    char filename[64];
    char msg[128];
    
    // 解析文件名
    if (sscanf(cmd_buf + 3, "%63s", filename) != 1)
    {
      HAL_UART_Transmit(&huart1, (uint8_t*)"Usage: rm <filename>\r\n", 24, 100);
      return;
    }
    
    // 构建完整路径
    char full_path[80];
    if (filename[0] == '/')
      sprintf(full_path, "0:%s", filename);
    else
      sprintf(full_path, "0:/%s", filename);
    
    // 检查文件是否存在
    FILINFO fno;
    FRESULT fres = f_stat(full_path, &fno);
    
    if (fres == FR_NO_FILE)
    {
      sprintf(msg, "File not found: %s\r\n", filename);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      return;
    }
    else if (fres != FR_OK)
    {
      sprintf(msg, "Error checking file: %d\r\n", fres);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      return;
    }
    
    // 如果是目录，不允许直接删除
    if (fno.fattrib & AM_DIR)
    {
      sprintf(msg, "Cannot delete directory: %s (use rmdir)\r\n", filename);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      return;
    }
    
    // 删除文件
    fres = f_unlink(full_path);
    
    if (fres == FR_OK)
    {
      sprintf(msg, "Deleted: %s (%lu bytes)\r\n", filename, (unsigned long)fno.fsize);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
    else
    {
      sprintf(msg, "Delete failed! Error code: %d\r\n", fres);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
  }
  else if (strncmp(cmd_buf, "rmdir ", 6) == 0)
  {
    // 删除目录命令 - 格式: rmdir <dirname>
    if (!fs_initialized)
    {
      HAL_UART_Transmit(&huart1, (uint8_t*)"File system not initialized!\r\n", 32, 100);
      return;
    }
    
    char dirname[64];
    char msg[128];
    
    // 解析目录名
    if (sscanf(cmd_buf + 6, "%63s", dirname) != 1)
    {
      HAL_UART_Transmit(&huart1, (uint8_t*)"Usage: rmdir <dirname>\r\n", 25, 100);
      return;
    }
    
    // 构建完整路径
    char full_path[80];
    if (dirname[0] == '/')
      sprintf(full_path, "0:%s", dirname);
    else
      sprintf(full_path, "0:/%s", dirname);
    
    // 检查目录是否存在
    DIR dir;
    FRESULT fres = f_opendir(&dir, full_path);
    
    if (fres != FR_OK)
    {
      sprintf(msg, "Directory not found: %s\r\n", dirname);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
      return;
    }
    f_closedir(&dir);
    
    // 删除目录
    fres = f_unlink(full_path);
    
    if (fres == FR_OK)
    {
      sprintf(msg, "Deleted directory: %s\r\n", dirname);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
    else
    {
      sprintf(msg, "Delete failed! Error code: %d\r\n", fres);
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    }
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

