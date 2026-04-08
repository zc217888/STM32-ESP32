/**
 * uart_comm.h
 * UART通信模块头文件
 */

#ifndef __UART_COMM_H__
#define __UART_COMM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include "protocol.h"

/* UART接收状态机定义 */
typedef enum {
    UART_STATE_WAIT_HEADER,   /* 等待帧头 0xA5 */
    UART_STATE_RECEIVING,     /* 接收数据中 */
    UART_STATE_VALIDATE       /* 验证完整性 */
} UART_RxState_t;

/* UART通讯状态结构 */
typedef struct {
    UART_RxState_t rx_state;
    uint8_t rx_buffer[32];
    uint8_t rx_index;
    uint32_t last_rx_tick;
    UART_Packet_t tx_packet;
    UART_Packet_t rx_packet;
    uint8_t last_ack_status;
    UART_Statistics_t stats;
} UART_CommState_t;

/* 超时定义 */
#define UART_RX_TIMEOUT_MS 100  /* 接收超时时间 */
#define UART_TX_INTERVAL_MS 8000  /* 发送间隔 8秒 */
#define YMODEM_RX_TIMEOUT_MS 3000  /* YMODEM接收超时3秒 */

/* 函数声明 */
void UART_Comm_Init(void);
void UART_Comm_ProcessDMAData(void);
void UART_Comm_ProcessRxTimeout(void);
void UART_Comm_ValidateRxPacket(void);
void UART_Comm_ProcessYmodemTimeout(void);
HAL_StatusTypeDef UART_Comm_SendSensorData(void);
HAL_StatusTypeDef UART_Comm_SendOTA_Request(void);
HAL_StatusTypeDef UART_Comm_SendTimeSyncRequest(void);
const UART_CommState_t* UART_Comm_GetState(void);
const UART_Packet_t* UART_Comm_GetRxPacket(void);
const UART_Statistics_t* UART_Comm_GetStatistics(void);

#ifdef __cplusplus
}
#endif

#endif /* __UART_COMM_H__ */
