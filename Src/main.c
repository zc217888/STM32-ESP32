/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "cmsis_os.h"
#include "dac.h"
#include "dma.h"
#include "fatfs.h"
#include "i2c.h"
#include "rtc.h"
#include "spi.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "atgm336h.h"
#include "uart_comm.h"
#include "w25qxx.h"

// 函数声明

void ProcessUART1Command(void);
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
// USART6 接收缓冲区和状态机（现在在 usart.c 中定义）
extern uint8_t usart6_rx_buffer[];
extern uint8_t usart6_rx_index;
uint8_t temp = 0, humi = 0; // 全局温湿度变量
int32_t adc_value = 0;     // 全局ADC值
uint8_t flag_send_data = 0; // 发送数据标志位

// USART1 命令接收相关变量
uint8_t uart1_rx_byte = 0;
char uart1_cmd_buf[64];
volatile uint8_t uart1_cmd_len = 0;
volatile uint32_t uart1_last_rx_tick = 0;
#define UART1_CMD_TIMEOUT_MS 1000 // 命令超时时间
volatile uint8_t ota_update_flag = 0; // OTA更新标志位
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
void SendSensorData(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_I2C2_Init();
  MX_SPI2_Init();
  MX_USART3_UART_Init();
  MX_DAC_Init();
  MX_SPI3_Init();
  MX_USART6_UART_Init();
  MX_FATFS_Init();
  MX_RTC_Init();
  /* USER CODE BEGIN 2 */
  // 基础串口提示，业务初始化已迁移到各个 RTOS 任务中
  char msg[50];
  sprintf(msg, "System Init Complete!\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

  sprintf(msg, "Serial Test OK!\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  
  // 初始化外部Flash
  W25QXX_Init();
  sprintf(msg, "External Flash Initialized!\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  
  // 初始化UART通信
  UART_Comm_Init();
  sprintf(msg, "UART Communication Initialized!\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  
  // 启动 USART1 中断接收
  HAL_UART_Receive_IT(&huart1, &uart1_rx_byte, 1);
  sprintf(msg, "USART1 Command Receiver Started\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 任务调度已接管，不应运行到此处 */
    // 定期检查 UART1 命令
    ProcessUART1Command();
    
    // 检查 OTA 更新标志位
    if (ota_update_flag)
    {
      // 这里将在后续任务中实现 OTA 更新逻辑
      // 暂时只是清除标志位
      ota_update_flag = 0;
    }
    
    // 短暂延迟，避免占用过多 CPU 时间
    HAL_Delay(10);
  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
// printf 函数重定向到 USART1
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xffff);
    return ch;
}

// 发送传感器数据函数（使用模拟数据）
void SendSensorData(void)
{
	// 生成模拟数据
	float temp_float = 25.5f;  // 模拟温度：25.5°C
	float humi_float = 60.0f;  // 模拟湿度：60%
	int32_t adc_float = 1024;  // 模拟ADC值：1024
	
	// 构建数据包：Head(0xAA) + Temp(float) + Humi(float) + ADC(int32) + Tail(0x55)
	uint8_t data_packet[1 + 4 + 4 + 4 + 1];
	uint8_t index = 0;
	
	// 添加头部
	data_packet[index++] = 0xAA;
	
	// 添加温度（float）
	memcpy(&data_packet[index], &temp_float, 4);
	index += 4;
	
	// 添加湿度（float）
	memcpy(&data_packet[index], &humi_float, 4);
	index += 4;
	
	// 添加ADC值（int32）
	memcpy(&data_packet[index], &adc_float, 4);
	index += 4;
	
	// 添加尾部
	data_packet[index++] = 0x55;
	
	// 发送数据包
	HAL_UART_Transmit(&huart6, data_packet, sizeof(data_packet), 100);
	
	// 发送完成提示
	char msg[50];
	sprintf(msg, "Sensor data sent: temp=%.1fC, humi=%.1f%%, adc=%ld\r\n", temp_float, humi_float, adc_float);
	HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
}

// 处理接收到的命令
void ProcessUART1Command(void)
{
	// 检查是否有命令接收超时
	if (HAL_GetTick() - uart1_last_rx_tick > UART1_CMD_TIMEOUT_MS && uart1_cmd_len > 0)
	{
		// 命令接收完成，添加结束符
		uart1_cmd_buf[uart1_cmd_len] = '\0';
		
		char msg[100];
		sprintf(msg, "Received command: %s\r\n", uart1_cmd_buf);
		HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
		
		// 检查是否是 OTA 命令或 bin 命令
		if (strcmp(uart1_cmd_buf, "OTA") == 0 || strcmp(uart1_cmd_buf, "bin") == 0)
		{
			sprintf(msg, "%s command received! Starting OTA update...\r\n", uart1_cmd_buf);
			HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
			
			// 发送 OTA 请求到 ESP32
			HAL_StatusTypeDef ota_status = UART_Comm_SendOTA_Request();
			if (ota_status == HAL_OK)
			{
				sprintf(msg, "OTA request sent successfully!\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
				
				// 设置 OTA 更新标志位
				ota_update_flag = 1;
			}
			else
			{
				sprintf(msg, "Failed to send OTA request!\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
			}
		}
		else
		{
			sprintf(msg, "Unknown command: %s\r\n", uart1_cmd_buf);
			HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
		}
		
		// 重置命令缓冲区
		uart1_cmd_len = 0;
		memset(uart1_cmd_buf, 0, sizeof(uart1_cmd_buf));
	}
}

// HAL_UART_RxCpltCallback 现在在 usart.c 中定义
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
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
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
