/**
 * task_wifi_uart.c
 * Task_WIFI的UART通信实现
 * 
 * 这个文件包含完整的Task_WIFI实现，使用UART串口通信
 * 将此代码复制到freertos.c的StartTask08函数中
 */

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "uart_comm.h"
#include "protocol.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

/* 调试日志宏定义 */
#define UART_DEBUG_LEVEL 2  /* 0=ERROR, 1=WARN, 2=INFO, 3=DEBUG */

#define UART_LOG_ERROR(fmt, ...) \
  do { \
    if (UART_DEBUG_LEVEL >= 0) { \
      char msg[128]; \
      snprintf(msg, sizeof(msg), "[UART_ERR] " fmt "\r\n", ##__VA_ARGS__); \
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 50); \
    } \
  } while(0)

#define UART_LOG_WARN(fmt, ...) \
  do { \
    if (UART_DEBUG_LEVEL >= 1) { \
      char msg[128]; \
      snprintf(msg, sizeof(msg), "[UART_WARN] " fmt "\r\n", ##__VA_ARGS__); \
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 50); \
    } \
  } while(0)

#define UART_LOG_INFO(fmt, ...) \
  do { \
    if (UART_DEBUG_LEVEL >= 2) { \
      char msg[128]; \
      snprintf(msg, sizeof(msg), "[UART_INFO] " fmt "\r\n", ##__VA_ARGS__); \
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 50); \
    } \
  } while(0)

#define UART_LOG_DEBUG(fmt, ...) \
  do { \
    if (UART_DEBUG_LEVEL >= 3) { \
      char msg[128]; \
      snprintf(msg, sizeof(msg), "[UART_DBG] " fmt "\r\n", ##__VA_ARGS__); \
      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 50); \
    } \
  } while(0)

/**
 * Task_WIFI主函数 - UART通信版本
 * 
 * 将此函数体复制到freertos.c的StartTask08中
 */
void Task_WIFI_UART_Main(void)
{
  /* 初始化UART通信模块 */
  UART_Comm_Init();
  
  UART_LOG_INFO("UART Communication Task Started");
  UART_LOG_INFO("Hardware: STM32 USART6 (PC6/PC7) <-> ESP32 Serial2 (GPIO41/GPIO42)");
  UART_LOG_INFO("Baud Rate: 921600, 8N1");
  UART_LOG_INFO("TX Interval: %d ms", UART_TX_INTERVAL_MS);
  
  uint32_t last_tx_time = 0;
  uint32_t last_stats_print = 0;
  
  /* 主循环 */
  for(;;)
  {
    /* 1. 处理接收数据 */
    UART_Comm_ProcessInterruptData();
    
    /* 2. 处理接收超时 */
    UART_Comm_ProcessRxTimeout();
    
    /* 3. 验证接收到的完整数据包 */
    const UART_CommState_t* state = UART_Comm_GetState();
    if (state->rx_state == UART_STATE_VALIDATE)
    {
        UART_Comm_ValidateRxPacket();
      
      /* 获取验证后的状态 */
      state = UART_Comm_GetState();
      const UART_Packet_t* rx_packet = UART_Comm_GetRxPacket();
      
      if (state->last_ack_status == ACK_SUCCESS)
      {
        UART_LOG_INFO("RX OK: Type=0x%02X, ACK=%d", 
                      rx_packet->type, rx_packet->ack_status);
        
        /* 处理控制指令 */
        if (rx_packet->type == PKT_TYPE_CMD)
        {
          UART_LOG_INFO("Control: WiFi=%d, SD=%d, CmdID=%d, Time=%lu",
                        rx_packet->data.ctrl.wifi_status,
                        rx_packet->data.ctrl.sd_status,
                        rx_packet->data.ctrl.cmd_id,
                        rx_packet->data.ctrl.server_time);
        }
      }
      else
      {
        UART_LOG_ERROR("RX FAILED: Validation error");
      }
    }
    
    /* 3. 定期发送传感器数据 */
    if ((HAL_GetTick() - last_tx_time) >= UART_TX_INTERVAL_MS)
    {
      last_tx_time = HAL_GetTick();
      
      HAL_StatusTypeDef tx_status = UART_Comm_SendSensorData();
      
      if (tx_status == HAL_OK)
      {
        const UART_CommState_t* tx_state = UART_Comm_GetState();
        UART_LOG_INFO("TX OK: Temp=%d, Humi=%d, Light=%d, ACK=%d",
                      tx_state->tx_packet.data.sensor.temp,
                      tx_state->tx_packet.data.sensor.humi,
                      tx_state->tx_packet.data.sensor.light_val,
                      tx_state->tx_packet.ack_status);
      }
      else
      {
        UART_LOG_ERROR("TX Failed: HAL_Status=%d", tx_status);
      }
    }
    
    /* 4. 定期打印统计信息 */
    if (HAL_GetTick() - last_stats_print > 60000)  /* 每60秒打印一次 */
    {
      last_stats_print = HAL_GetTick();
      
      const UART_Statistics_t* stats = UART_Comm_GetStatistics();
      float success_rate = 0.0f;
      if (stats->total_transactions > 0) {
        success_rate = (float)stats->successful_rx * 100.0f / 
                       (float)stats->total_transactions;
      }
      
      UART_LOG_INFO("=== UART Statistics (60s) ===");
      UART_LOG_INFO("Total: %lu, Success: %lu, Failed: %lu", 
                    stats->total_transactions, 
                    stats->successful_rx, 
                    stats->failed_rx);
      UART_LOG_INFO("Success Rate: %.2f%%", success_rate);
      UART_LOG_INFO("Errors - Header:%lu Tail:%lu Type:%lu Checksum:%lu Timeout:%lu",
                    stats->header_errors, 
                    stats->tail_errors, 
                    stats->type_errors,
                    stats->checksum_errors, 
                    stats->timeout_errors);
    }
    
    /* 延迟10ms，降低CPU占用 */
    osDelay(10);
  }
}
