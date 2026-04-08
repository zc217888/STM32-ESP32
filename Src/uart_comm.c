/**
 * uart_comm.c
 * UART通信模块 - STM32与ESP32之间的串口通信实现
 */

#include "uart_comm.h"
#include "usart.h"
#include "dht11.h"
#include "ldr.h"
#include "atgm336h.h"
#include "gpio.h"
#include "w25qxx.h"
#include "fatfs.h"
#include "oled_driver.h"
#include "adxl345.h"
#include "i2c.h"
#include "freertos.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

/* 外部声明 USART6 DMA 句柄 */
extern DMA_HandleTypeDef hdma_usart6_rx;

/* 外部声明 FATFS 变量 */
extern FATFS USERFatFS;
extern char USERPath[4];
extern volatile uint8_t fs_initialized;
extern volatile uint8_t ota_in_progress;

/* OTA握手包待处理队列 */
OTA_Handshake_t g_pending_ota_handshake = {0, {0}};

/* 外部声明 W25Qxx 互斥量 */
extern osMutexId_t myMutexW25Q128Handle;

/* W25Qxx Flash OTA存储配置 */
#define OTA_STORAGE_ADDR 0x00000000  // Flash起始地址 (保留，用于FatFS)
#define SECTOR_SIZE 4096

// 函数声明
void UART_Comm_ProcessCommand(const UART_Packet_t* packet);
void UART_Comm_ProcessControlCommand(const Payload_Control_t* cmd);
HAL_StatusTypeDef UART_Comm_SendOTA_Request(void);
void UART_Comm_ProcessFileHandshake(const Payload_FileHandshake_t* handshake);
void UART_Comm_ProcessFileData(const Payload_FileData_t* data);
void UART_Comm_ProcessFileEnd(const Payload_FileEnd_t* end);
HAL_StatusTypeDef UART_Comm_SendFileAck(uint32_t packet_index, uint8_t status);

/* UART通讯状态 */
static UART_CommState_t g_uart_state = {
    .rx_state = UART_STATE_WAIT_HEADER,
    .rx_index = 0,
    .last_rx_tick = 0,
    .last_ack_status = ACK_NONE
};
static uint32_t g_sensor_update_count = 0;

/* 缓存的传感器数据 */
static uint8_t g_cached_temp = 25;
static uint8_t g_cached_humi = 60;
static uint32_t g_last_dht_read_time = 0;
#define DHT_READ_INTERVAL_MS 8000  /* DHT11读取间隔8秒 */

/* UART接收缓冲区（用于DMA接收） */
#define UART_DMA_BUFFER_SIZE 4096 // 增大缓冲区大小，避免波特率921600时溢出
uint8_t g_uart_dma_buffer[UART_DMA_BUFFER_SIZE];
uint16_t g_uart_dma_last_index = 0;

/* 文件传输上下文 */
FileTransferContext_t g_file_transfer_ctx = {
    .state = FILE_TRANSFER_IDLE,
    .file_size = 0,
    .packet_size = 23,
    .file_crc16 = 0,
    .file_name = "",
    .total_packets = 0,
    .current_packet = 0,
    .received_size = 0,
    .calculated_crc16 = 0,
    .last_activity_time = 0
};

/* OTA文件句柄 */
FIL g_file_handle;

/* 文件接收缓冲区 */
#define FILE_BUFFER_SIZE 512
static uint8_t g_file_buffer[FILE_BUFFER_SIZE];

/* YMODEM 传输相关变量 */
static YMODEM_Context_t g_ymodem_ctx = {
    .state = YMODEM_STATE_IDLE,
    .current_packet = 0,
    .file_size = 0,
    .bytes_received = 0,
    .last_activity_time = 0,
    .use_1024_packets = true,
    .file_name = "",
    .file_buffer = NULL,
    .calculated_crc16 = 0
};

/* YMODEM 接收缓冲区 */
#define YMODEM_BUFFER_SIZE 1024
static uint8_t g_ymodem_buffer[YMODEM_BUFFER_SIZE];

/* YMODEM 接收状态变量（移到全局以便重置） */
static uint8_t g_ymodem_rx_buffer[YMODEM_PACKET_1024_TOTAL_SIZE];
static uint16_t g_ymodem_rx_index = 0;
static uint32_t g_ymodem_last_rx_tick = 0;

/* YMODEM 函数声明 */
void YMODEM_ProcessReceivedData(uint8_t data);
void YMODEM_HandlePacket(YMODEM_Packet_t* packet);
void YMODEM_HandleFileInfo(YMODEM_FileInfo_t* file_info);
void YMODEM_HandleDataPacket(YMODEM_Packet_t* packet);
void YMODEM_HandleEOT(void);
void YMODEM_SendACK(void);
void YMODEM_SendNAK(void);
void YMODEM_SendCAN(void);
bool YMODEM_ValidatePacket(YMODEM_Packet_t* packet);
uint16_t YMODEM_CalcCRC16(const uint8_t* data, uint16_t length);
void YMODEM_ResetContext(void);

/**
 * UART通信初始化
 */
void UART_Comm_Init(void)
{
    g_uart_state.rx_state = UART_STATE_WAIT_HEADER;
    g_uart_state.rx_index = 0;
    g_uart_state.last_rx_tick = HAL_GetTick();
    g_uart_state.last_ack_status = ACK_NONE;
    memset(&g_uart_state.stats, 0, sizeof(UART_Statistics_t));
    
    /* 初始化待发送包 */
    memset(&g_uart_state.tx_packet, 0, sizeof(UART_Packet_t));
    Protocol_InitPacket(&g_uart_state.tx_packet, PKT_TYPE_SENSOR);
    
    /* 初始化文件传输上下文 */
    g_file_transfer_ctx.state = FILE_TRANSFER_IDLE;
    g_file_transfer_ctx.file_size = 0;
    g_file_transfer_ctx.packet_size = 23;
    g_file_transfer_ctx.file_crc16 = 0;
    memset(g_file_transfer_ctx.file_name, 0, sizeof(g_file_transfer_ctx.file_name));
    g_file_transfer_ctx.total_packets = 0;
    g_file_transfer_ctx.current_packet = 0;
    g_file_transfer_ctx.received_size = 0;
    g_file_transfer_ctx.calculated_crc16 = 0xFFFF;
    g_file_transfer_ctx.last_activity_time = 0;
    
    /* 初始化文件接收缓冲区 */
    memset(g_file_buffer, 0, FILE_BUFFER_SIZE);
    
    /* 确认USART6中断接收已启动 */
    char msg[50];
    sprintf(msg, "UART Comm Init: Interrupt mode\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
}

/**
 * 处理中断接收的数据
 */
void UART_Comm_ProcessInterruptData(void)
{
    extern uint8_t usart6_rx_buffer[];
    extern volatile uint16_t usart6_rx_index;
    static uint16_t last_processed_index = 0;
    
    /* 处理新接收的数据 */
    while (last_processed_index != usart6_rx_index)
    {
        uint8_t rx_byte = usart6_rx_buffer[last_processed_index++];
        if (last_processed_index >= 256) {
            last_processed_index = 0;  // 循环缓冲区
        }
        
        g_uart_state.last_rx_tick = HAL_GetTick();
        
        // 检查是否正在进行YMODEM传输
        if (g_ymodem_ctx.state != YMODEM_STATE_IDLE) {
            // 处理YMODEM数据
            YMODEM_ProcessReceivedData(rx_byte);
        } else {
            // 处理常规UART数据
            switch (g_uart_state.rx_state)
            {
                case UART_STATE_WAIT_HEADER:
                    /* 搜索帧头 */
                    if (rx_byte == PROTOCOL_HEAD)
                    {
                        g_uart_state.rx_buffer[0] = rx_byte;
                        g_uart_state.rx_index = 1;
                        g_uart_state.rx_state = UART_STATE_RECEIVING;
                    }
                    else if (rx_byte == YMODEM_C) {
                        // 接收到YMODEM开始字符，切换到YMODEM模式
                        YMODEM_ProcessReceivedData(rx_byte);
                    }
                    break;
                    
                case UART_STATE_RECEIVING:
                    /* 接收数据 */
                    g_uart_state.rx_buffer[g_uart_state.rx_index++] = rx_byte;
                    
                    if (g_uart_state.rx_index >= sizeof(UART_Packet_t))
                    {
                        /* 接收完整，进入验证状态 */
                        g_uart_state.rx_state = UART_STATE_VALIDATE;
                        
                        /* 验证并处理数据包 */
                        UART_Comm_ValidateRxPacket();
                    }
                    break;
                    
                case UART_STATE_VALIDATE:
                    /* 不应该在这个状态接收数据 */
                    break;
            }
        }
    }
}

/**
 * 处理接收超时
 */
void UART_Comm_ProcessRxTimeout(void)
{
    if (g_uart_state.rx_state == UART_STATE_RECEIVING)
    {
        if ((HAL_GetTick() - g_uart_state.last_rx_tick) > UART_RX_TIMEOUT_MS)
        {
            /* 接收超时，重置状态机 */
            g_uart_state.rx_state = UART_STATE_WAIT_HEADER;
            g_uart_state.rx_index = 0;
            g_uart_state.stats.timeout_errors++;
            
            /* 确保中断接收继续运行 */
    // 中断接收在USART6初始化时已经启动，并且在回调函数中会自动继续
        }
    }
}

/**
 * 处理YMODEM接收超时
 */
void UART_Comm_ProcessYmodemTimeout(void)
{
    if (g_ymodem_ctx.state != YMODEM_STATE_IDLE)
    {
        if ((HAL_GetTick() - g_ymodem_last_rx_tick) > YMODEM_RX_TIMEOUT_MS)
        {
            char msg[100];
            sprintf(msg, "[YMODEM] Timeout in state %d, resetting...\r\n", g_ymodem_ctx.state);
            HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
            
            YMODEM_SendCAN();
            YMODEM_ResetContext();
        }
    }
}

/**
 * 验证接收到的数据包
 */
void UART_Comm_ValidateRxPacket(void)
{
    if (g_uart_state.rx_state != UART_STATE_VALIDATE)
    {
        return;
    }
    
    /* 复制到数据包结构 */
    memcpy(&g_uart_state.rx_packet, g_uart_state.rx_buffer, sizeof(UART_Packet_t));
    
    /* 验证数据包 */
    ValidationError_t validation_result = Protocol_ValidatePacketEx(
        &g_uart_state.rx_packet, NULL, 0);
    
    g_uart_state.stats.total_transactions++;
    
    if (validation_result == VALIDATE_OK)
    {
        /* 校验成功 */
        g_uart_state.last_ack_status = ACK_SUCCESS;
        g_uart_state.stats.successful_rx++;
        
        /* 处理接收到的命令 */
        UART_Comm_ProcessCommand(&g_uart_state.rx_packet);
    }
    else
    {
        /* 校验失败 */
        g_uart_state.last_ack_status = ACK_FAILURE;
        g_uart_state.stats.failed_rx++;
        
        /* 更新具体错误统计 */
        switch (validation_result) {
            case VALIDATE_ERR_HEADER:
                g_uart_state.stats.header_errors++;
                break;
            case VALIDATE_ERR_TAIL:
                g_uart_state.stats.tail_errors++;
                break;
            case VALIDATE_ERR_TYPE:
                g_uart_state.stats.type_errors++;
                break;
            case VALIDATE_ERR_CHECKSUM:
                g_uart_state.stats.checksum_errors++;
                break;
            default:
                break;
        }
    }
    
    /* 重置状态机 */
    g_uart_state.rx_state = UART_STATE_WAIT_HEADER;
    g_uart_state.rx_index = 0;
    
    /* 确保中断接收继续运行 */
    // 中断接收在USART6初始化时已经启动，并且在回调函数中会自动继续
}

/**
 * 发送传感器数据包
 */
HAL_StatusTypeDef UART_Comm_SendSensorData(void)
{
    g_sensor_update_count++;
    
    /* 准备传感器数据包 */
    memset(&g_uart_state.tx_packet, 0, sizeof(UART_Packet_t));
    g_uart_state.tx_packet.head = PROTOCOL_HEAD;
    g_uart_state.tx_packet.type = PKT_TYPE_SENSOR;
    g_uart_state.tx_packet.ack_status = g_uart_state.last_ack_status;
    g_uart_state.tx_packet.tail = PROTOCOL_TAIL;
    
    /* 读取DHT11温湿度传感器数据 */
    /* 只在距离上次读取超过8秒时才重新读取 */
    if ((HAL_GetTick() - g_last_dht_read_time) >= DHT_READ_INTERVAL_MS) {
        uint8_t dht_temp = 0, dht_humi = 0;
        if (DHT11_Read_Data(&dht_temp, &dht_humi) == 0) {
            /* 读取成功，更新缓存 */
            g_cached_temp = dht_temp;
            g_cached_humi = dht_humi;
            g_last_dht_read_time = HAL_GetTick();
        }
        /* 读取失败，保持使用缓存的数据 */
    }
    
    /* 使用缓存的数据 */
    g_uart_state.tx_packet.data.sensor.temp = g_cached_temp;
    g_uart_state.tx_packet.data.sensor.humi = g_cached_humi;
    
    /* 读取LDR光照传感器数据 */
    uint16_t ldr_value = LDR_ReadRaw();
    g_uart_state.tx_packet.data.sensor.light_val = ldr_value;
    
    /* 设置传感器标志位 */
    g_uart_state.tx_packet.data.sensor.sensor_flags = 0;
    if (HAL_GPIO_ReadPin(HC_SR501_OUT_GPIO_Port, HC_SR501_OUT_Pin) == GPIO_PIN_SET) {
        g_uart_state.tx_packet.data.sensor.sensor_flags |= 0x01;  /* 人体检测 */
    }
    if (HAL_GPIO_ReadPin(HUOER_GPIO_Port, HUOER_Pin) == GPIO_PIN_SET) {
        g_uart_state.tx_packet.data.sensor.sensor_flags |= 0x04;  /* 霍尔传感器 */
    }
    
    /* 读取GPS数据 */
    extern GPS_Data_t g_gps_data;
    if (g_gps_data.isValid) {
        g_uart_state.tx_packet.data.sensor.gps_lat = g_gps_data.latitude;
        g_uart_state.tx_packet.data.sensor.gps_lon = g_gps_data.longitude;
    } else {
        /* GPS无信号，设置为0 */
        g_uart_state.tx_packet.data.sensor.gps_lat = 0.0f;
        g_uart_state.tx_packet.data.sensor.gps_lon = 0.0f;
    }
    
    /* 读取ADXL345加速度传感器数据 */
    static ADXL345_Data_Float_t last_accel_g = {0};
    static uint32_t last_accel_time = 0;
    ADXL345_Data_t accel_data;
    ADXL345_Data_Float_t accel_g;
    if (ADXL345_Read_XYZ(&hi2c2, &accel_data) == HAL_OK) {
        // 转换为g值
        ADXL345_Convert_To_G(&accel_data, &accel_g);
        
        // 只检测XY轴的变化（平面放置）
        float delta_x = fabs(accel_g.x - last_accel_g.x);
        float delta_y = fabs(accel_g.y - last_accel_g.y);
        
        // 计算XY平面的加速度变化
        float xy_change = sqrt(delta_x * delta_x + delta_y * delta_y);
        
        // 当XY轴变化超过阈值时认为有震动
        // 阈值调整为0.5g，适合检测碰撞等明显震动
        if (xy_change > 0.5f) {
            g_uart_state.tx_packet.data.sensor.sensor_flags |= 0x02;  /* 震动检测 */
        }
        
        // 更新上次数据
        last_accel_g = accel_g;
        last_accel_time = HAL_GetTick();
    }
    
    /* 计算校验和 */
    Protocol_UpdateChecksum(&g_uart_state.tx_packet);
    
    /* 确保帧尾正确设置 */
    g_uart_state.tx_packet.tail = PROTOCOL_TAIL;
    
    /* 创建正确的32字节数据包 */
    uint8_t tx_packet[32];
    
    /* 手动构建数据包，确保每个字段都在正确的位置 */
    tx_packet[0] = PROTOCOL_HEAD;        // 帧头
    tx_packet[1] = PKT_TYPE_SENSOR;      // 类型
    tx_packet[2] = g_uart_state.last_ack_status; // ACK状态
    
    /* 复制数据部分（27字节） */
    memcpy(&tx_packet[3], &g_uart_state.tx_packet.data, 27);
    
    /* 计算校验和 */
    uint8_t checksum = 0;
    for (int i = 0; i < 27; i++) {
        checksum += tx_packet[3 + i];
    }
    tx_packet[30] = checksum;            // 校验和
    tx_packet[31] = PROTOCOL_TAIL;        // 帧尾
    
    /* 发送数据包 */
    HAL_StatusTypeDef tx_status = HAL_UART_Transmit(
        &huart6,
        tx_packet,
        32,  /* 固定发送32字节 */
        100  /* 超时100ms */
    );
    
    /* 重置ACK状态 */
    if (tx_status == HAL_OK) {
        g_uart_state.last_ack_status = ACK_NONE;
    }
    
    return tx_status;
}

/**
 * 发送时间同步请求到ESP32
 * 请求ESP32获取NTP时间并返回
 */
HAL_StatusTypeDef UART_Comm_SendTimeSyncRequest(void)
{
    char msg[64];
    sprintf(msg, "[TimeSync] Requesting time from ESP32...\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    /* 准备时间同步请求数据包 */
    memset(&g_uart_state.tx_packet, 0, sizeof(UART_Packet_t));
    g_uart_state.tx_packet.head = PROTOCOL_HEAD;
    g_uart_state.tx_packet.type = PKT_TYPE_CMD;
    g_uart_state.tx_packet.ack_status = g_uart_state.last_ack_status;
    
    /* 设置时间同步请求命令 */
    g_uart_state.tx_packet.data.ctrl.cmd_id = 200;  // 时间同步请求命令ID
    g_uart_state.tx_packet.data.ctrl.wifi_status = 0;
    g_uart_state.tx_packet.data.ctrl.sd_status = 0;
    g_uart_state.tx_packet.data.ctrl.server_time = 0;  // 请求时为0
    
    g_uart_state.tx_packet.tail = PROTOCOL_TAIL;
    
    /* 计算校验和 */
    Protocol_UpdateChecksum(&g_uart_state.tx_packet);
    
    /* 确保帧尾正确设置 */
    g_uart_state.tx_packet.tail = PROTOCOL_TAIL;
    
    /* 创建正确的32字节数据包 */
    uint8_t tx_packet[32];
    
    tx_packet[0] = PROTOCOL_HEAD;
    tx_packet[1] = PKT_TYPE_CMD;
    tx_packet[2] = g_uart_state.last_ack_status;
    
    memcpy(&tx_packet[3], &g_uart_state.tx_packet.data, 27);
    
    uint8_t checksum = 0;
    for (int i = 0; i < 27; i++) {
        checksum += tx_packet[3 + i];
    }
    tx_packet[30] = checksum;
    tx_packet[31] = PROTOCOL_TAIL;
    
    /* 发送数据包 */
    HAL_StatusTypeDef tx_status = HAL_UART_Transmit(
        &huart6,
        tx_packet,
        32,
        100
    );
    
    if (tx_status == HAL_OK) {
        g_uart_state.last_ack_status = ACK_NONE;
    }
    
    return tx_status;
}

/**
 * 获取通信状态
 */
const UART_CommState_t* UART_Comm_GetState(void)
{
    return &g_uart_state;
}

/**
 * 获取接收到的数据包
 */
const UART_Packet_t* UART_Comm_GetRxPacket(void)
{
    return &g_uart_state.rx_packet;
}

/**
 * 获取统计信息
 */
const UART_Statistics_t* UART_Comm_GetStatistics(void)
{
    return &g_uart_state.stats;
}

/**
 * 发送OTA请求到ESP32
 */
HAL_StatusTypeDef UART_Comm_SendOTA_Request(void)
{
    char msg[100];
    sprintf(msg, "Sending OTA request to ESP32...\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    /* 准备OTA请求数据包 */
    memset(&g_uart_state.tx_packet, 0, sizeof(UART_Packet_t));
    g_uart_state.tx_packet.head = PROTOCOL_HEAD;
    g_uart_state.tx_packet.type = PKT_TYPE_FILE_HANDSHAKE; // 使用文件传输握手包类型
    g_uart_state.tx_packet.ack_status = g_uart_state.last_ack_status;
    g_uart_state.tx_packet.tail = PROTOCOL_TAIL;
    
    /* 设置OTA请求数据 */
    // 文件大小设为0，表示请求发送最新文件
    g_uart_state.tx_packet.data.file_handshake.file_size = 0;
    // 数据包大小设为默认值
    g_uart_state.tx_packet.data.file_handshake.packet_size = 23;
    // CRC16设为0，表示请求发送最新文件
    g_uart_state.tx_packet.data.file_handshake.crc16 = 0;
    // 文件名设为"OTA_UPDATE"，表示OTA更新请求
    strncpy(g_uart_state.tx_packet.data.file_handshake.file_name, "OTA_UPDATE", sizeof(g_uart_state.tx_packet.data.file_handshake.file_name) - 1);
    g_uart_state.tx_packet.data.file_handshake.file_name[sizeof(g_uart_state.tx_packet.data.file_handshake.file_name) - 1] = '\0';
    
    /* 计算校验和 */
    Protocol_UpdateChecksum(&g_uart_state.tx_packet);
    
    /* 确保帧尾正确设置 */
    g_uart_state.tx_packet.tail = PROTOCOL_TAIL;
    
    /* 创建正确的32字节数据包 */
    uint8_t tx_packet[32];
    
    /* 手动构建数据包，确保每个字段都在正确的位置 */
    tx_packet[0] = PROTOCOL_HEAD;        // 帧头
    tx_packet[1] = PKT_TYPE_FILE_HANDSHAKE;      // 类型
    tx_packet[2] = g_uart_state.last_ack_status; // ACK状态
    
    /* 复制数据部分（27字节） */
    memcpy(&tx_packet[3], &g_uart_state.tx_packet.data, 27);
    
    /* 计算校验和 */
    uint8_t checksum = 0;
    for (int i = 0; i < 27; i++) {
        checksum += tx_packet[3 + i];
    }
    tx_packet[30] = checksum;            // 校验和
    tx_packet[31] = PROTOCOL_TAIL;        // 帧尾
    
    /* 发送数据包 */
    HAL_StatusTypeDef tx_status = HAL_UART_Transmit(
        &huart6,
        tx_packet,
        32,  /* 固定发送32字节 */
        100  /* 超时100ms */
    );
    
    /* 重置ACK状态 */
    if (tx_status == HAL_OK) {
        g_uart_state.last_ack_status = ACK_NONE;
    }
    
    return tx_status;
}

/**
 * 处理接收到的命令
 * @param packet 接收到的数据包
 */
void UART_Comm_ProcessCommand(const UART_Packet_t* packet)
{
    if (packet == NULL)
    {
        return;
    }
    
    /* 根据数据包类型处理 */
    switch (packet->type)
    {
        case PKT_TYPE_CMD:
            UART_Comm_ProcessControlCommand(&packet->data.ctrl);
            break;
        
        case PKT_TYPE_FILE_HANDSHAKE:
            UART_Comm_ProcessFileHandshake(&packet->data.file_handshake);
            break;
        
        case PKT_TYPE_FILE_DATA:
            /* 处理文件传输数据包 */
            UART_Comm_ProcessFileData(&packet->data.file_data);
            break;
        
        case PKT_TYPE_FILE_END:
            /* 处理文件传输结束包 */
            UART_Comm_ProcessFileEnd(&packet->data.file_end);
            break;
        
        default:
            break;
    }
}

/**
 * 发送反馈给ESP32
 * @param feedback_id 反馈ID
 */
HAL_StatusTypeDef UART_Comm_SendFeedback(uint8_t feedback_id)
{
    // 发送反馈给 ESP32（不打印调试信息）
    
    /* 准备传感器数据包作为反馈 */
    memset(&g_uart_state.tx_packet, 0, sizeof(UART_Packet_t));
    g_uart_state.tx_packet.head = PROTOCOL_HEAD;
    g_uart_state.tx_packet.type = PKT_TYPE_SENSOR;
    g_uart_state.tx_packet.ack_status = g_uart_state.last_ack_status;
    g_uart_state.tx_packet.tail = PROTOCOL_TAIL;
    
    /* 使用传感器数据包发送反馈，将反馈ID存储在temp字段中 */
    g_uart_state.tx_packet.data.sensor.temp = feedback_id;
    g_uart_state.tx_packet.data.sensor.humi = g_cached_humi;
    g_uart_state.tx_packet.data.sensor.light_val = LDR_ReadRaw();
    
    /* 设置传感器标志位，bit7表示这是反馈消息 */
    g_uart_state.tx_packet.data.sensor.sensor_flags = 0x80;
    
    /* GPS数据设为0表示这是反馈消息 */
    g_uart_state.tx_packet.data.sensor.gps_lat = 0.0f;
    g_uart_state.tx_packet.data.sensor.gps_lon = 0.0f;
    
    /* 计算校验和 */
    Protocol_UpdateChecksum(&g_uart_state.tx_packet);
    
    /* 确保帧尾正确设置 */
    g_uart_state.tx_packet.tail = PROTOCOL_TAIL;
    
    /* 创建正确的32字节数据包 */
    uint8_t tx_packet[32];
    
    /* 手动构建数据包，确保每个字段都在正确的位置 */
    tx_packet[0] = PROTOCOL_HEAD;        // 帧头
    tx_packet[1] = PKT_TYPE_SENSOR;      // 类型
    tx_packet[2] = g_uart_state.last_ack_status; // ACK状态
    
    /* 复制数据部分（27字节） */
    memcpy(&tx_packet[3], &g_uart_state.tx_packet.data, 27);
    
    /* 计算校验和 */
    uint8_t checksum = 0;
    for (int i = 0; i < 27; i++) {
        checksum += tx_packet[3 + i];
    }
    tx_packet[30] = checksum;            // 校验和
    tx_packet[31] = PROTOCOL_TAIL;        // 帧尾
    
    /* 发送数据包 */
    HAL_StatusTypeDef tx_status = HAL_UART_Transmit(
        &huart6,
        tx_packet,
        32,  /* 固定发送32字节 */
        100  /* 超时100ms */
    );
    
    /* 重置ACK状态 */
    if (tx_status == HAL_OK) {
        g_uart_state.last_ack_status = ACK_NONE;
    }
    
    return tx_status;
}

/**
 * 处理控制命令
 * @param cmd 命令数据
 */
void UART_Comm_ProcessControlCommand(const Payload_Control_t* cmd)
{
    /* 处理控制命令 */
    if (cmd != NULL)
    {
        /* 处理收到的数字（不打印调试信息）*/
        
        /* 在 OLED 屏幕上显示收到的数字 */
        char oled_str[20];
        sprintf(oled_str, "RX: %d", cmd->cmd_id);
        OLED_ShowString(0, 0, oled_str);
        OLED_Refresh();
        
        // 这里可以根据cmd->cmd_id处理不同的控制命令
        switch (cmd->cmd_id)
        {
            case 1:
            case 2:
            case 3:
            case 4:
            case 5:
            case 6:
            case 7:
            case 8:
            case 9:
                /* 收到数字1-9，发送反馈 */
                UART_Comm_SendFeedback(cmd->cmd_id);
                break;
            
            case 100:
            {
                // 收到时间同步响应 (ESP32 返回的网络时间)
                uint32_t server_time = cmd->server_time;
                
                if (server_time > 0)
                {
                    // 将 Unix 时间戳转换为日期时间
                    // Unix 时间戳从 1970-01-01 00:00:00 开始
                    // STM32 RTC 使用 2000-01-01 作为基准，需要转换
                    
                    // 中国时区 UTC+8 = 8 * 3600 = 28800 秒
                    #define TIMEZONE_OFFSET_SECONDS (8 * 3600)
                    
                    // 计算相对于 2000-01-01 的秒数，并加上时区偏移
                    // 2000-01-01 00:00:00 UTC = 946684800 Unix 时间戳
                    uint32_t rtc_timestamp = server_time - 946684800U + TIMEZONE_OFFSET_SECONDS;
                    
                    // 转换为日期时间 (已加上中国时区 UTC+8)
                    uint32_t days = rtc_timestamp / 86400;
                    uint32_t seconds = rtc_timestamp % 86400;
                    uint32_t hours = seconds / 3600;
                    uint32_t minutes = (seconds % 3600) / 60;
                    uint32_t secs = seconds % 60;
                    
                    // 计算年份 (从 2000 开始)
                    uint16_t year = 2000;
                    uint8_t month = 1;
                    uint8_t day = 1;
                    
                    // 简单计算年份和天数
                    while (days >= 365)
                    {
                        if ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0))
                        {
                            if (days >= 366) { days -= 366; year++; }
                            else break;
                        }
                        else
                        {
                            days -= 365;
                            year++;
                        }
                    }
                    
                    // 计算月份
                    static const uint8_t days_in_month[] = {31,28,31,30,31,30,31,31,30,31,30,31};
                    while (days >= days_in_month[month - 1])
                    {
                        if (month == 2 && ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0)))
                        {
                            if (days >= 29) { days -= 29; month++; }
                            else break;
                        }
                        else
                        {
                            days -= days_in_month[month - 1];
                            month++;
                        }
                    }
                    day = days + 1;
                    
                    // 校准 RTC
                    RTC_TimeTypeDef t = {0};
                    RTC_DateTypeDef d = {0};
                    t.Hours = (uint8_t)hours;
                    t.Minutes = (uint8_t)minutes;
                    t.Seconds = (uint8_t)secs;
                    t.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
                    t.StoreOperation = RTC_STOREOPERATION_RESET;
                    
                    d.Year = (uint8_t)(year >= 2000 ? (year - 2000) : year);
                    d.Month = (uint8_t)month;
                    d.Date = (uint8_t)day;
                    
                    extern RTC_HandleTypeDef hrtc;
                    if (HAL_RTC_SetTime(&hrtc, &t, RTC_FORMAT_BIN) == HAL_OK &&
                        HAL_RTC_SetDate(&hrtc, &d, RTC_FORMAT_BIN) == HAL_OK)
                    {
                        HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0x32F2U);
                        
                        char msg[64];
                        sprintf(msg, "[TimeSync] RTC updated: %04u-%02u-%02u %02u:%02u:%02u\r\n",
                                (unsigned int)year, (unsigned int)month, (unsigned int)day,
                                (unsigned int)hours, (unsigned int)minutes, (unsigned int)secs);
                        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
                    }
                    else
                    {
                        HAL_UART_Transmit(&huart1, (uint8_t*)"[TimeSync] RTC set failed!\r\n", 30, 100);
                    }
                }
                else
                {
                    HAL_UART_Transmit(&huart1, (uint8_t*)"[TimeSync] Invalid server time\r\n", 33, 100);
                }
                break;
            }
            
            case 99:
            {
                /* 收到存活信号，打印调试信息 */
                char heartbeat_msg[100];
                sprintf(heartbeat_msg, "[HEARTBEAT] Received from ESP32 - WiFi:%d, SD:%d\r\n",
                        cmd->wifi_status, cmd->sd_status);
                HAL_UART_Transmit(&huart1, (uint8_t*)heartbeat_msg, strlen(heartbeat_msg), 100);
                break;
            }
            
            case 201:
            {
                /* 收到文本命令 (从ESP32 Web调试页面发送) */
                // Payload_Control_t 结构:
                //   wifi_status (offset 0) -> packet[3]
                //   sd_status (offset 1)   -> packet[4]
                //   cmd_id (offset 2)     -> packet[5]
                //   server_time (offset 3-6) -> packet[6-9]
                //   reserved (offset 7-26)   -> packet[10-29]
                // 所以 reserved 的偏移是 7
                char cmd_text[22];
                memcpy(cmd_text, (uint8_t*)cmd + 7, 20);  // 从 reserved 开始读取
                cmd_text[21] = '\0';
                
                // 移除可能的空格
                char* p = cmd_text;
                while (*p == ' ') p++;
                
                if (*p != '\0')
                {
                    // 调用 ProcessCommand 执行命令
                    extern void ProcessCommand(char *cmd_buf);
                    ProcessCommand(p);
                }
                break;
            }
            
            default:
                break;
        }
    }
}

/**
 * 处理文件传输握手包
 * 使用FatFS文件系统存放到外部Flash
 * @param handshake 握手包数据
 */
void UART_Comm_ProcessFileHandshake(const Payload_FileHandshake_t* handshake)
{
    char msg[128];
    
    if (handshake == NULL)
    {
        HAL_UART_Transmit(&huart1, (uint8_t*)"[STM32 OTA] Error: handshake is NULL\r\n", 38, 100);
        return;
    }
    
    sprintf(msg, "[STM32 OTA] ====== RX HANDSHAKE ======\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    sprintf(msg, "[STM32 OTA] File: %s\r\n", handshake->file_name);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    sprintf(msg, "[STM32 OTA] Size: %lu bytes (%lu KB)\r\n", handshake->file_size, handshake->file_size / 1024);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    sprintf(msg, "[STM32 OTA] Packet size: %d bytes\r\n", handshake->packet_size);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    sprintf(msg, "[STM32 OTA] Total packets: %lu\r\n", (handshake->file_size + handshake->packet_size - 1) / handshake->packet_size);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    // 检查FatFS是否初始化
    if (!fs_initialized) {
        HAL_UART_Transmit(&huart1, "[STM32 OTA] FatFs not ready, sending NACK\r\n", 47, 100);
        UART_Comm_SendFileAck(0, 1);
        return;
    }
    
    // 复制握手数据到待处理缓冲区，由后台任务处理文件操作
    memcpy(&g_pending_ota_handshake.handshake, handshake, sizeof(Payload_FileHandshake_t));
    g_pending_ota_handshake.ready = 1;
    
    HAL_UART_Transmit(&huart1, (uint8_t*)"[STM32 OTA] Handshake queued for background processing\r\n", 57, 100);
    
    // 注意：ACK 由 Task_Storage 在后台处理完握手包后发送
}

/**
 * 处理文件传输数据包
 * @param data 数据包数据
 */
void UART_Comm_ProcessFileData(const Payload_FileData_t* data)
{
    char msg[128];
    
    if (data == NULL)
    {
        return;
    }
    
    /* 检查传输状态 */
    if (g_file_transfer_ctx.state != FILE_TRANSFER_DATA_TRANSFER)
    {
        sprintf(msg, "[STM32 OTA] Error: bad state, cur=%d, expect=%d\r\n", 
                g_file_transfer_ctx.state, FILE_TRANSFER_DATA_TRANSFER);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        return;
    }
    
    /* 检查数据包索引 */
    if (data->packet_index != g_file_transfer_ctx.current_packet)
    {
        sprintf(msg, "[STM32 OTA] Error: packet mismatch, rx=%lu, expect=%lu\r\n", 
                data->packet_index, g_file_transfer_ctx.current_packet);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        /* 发送错误确认（发送期望的包索引） */
        UART_Comm_SendFileAck(g_file_transfer_ctx.current_packet, 1);
        return;
    }
    
    /* 检查数据长度 */
    if (data->data_length > g_file_transfer_ctx.packet_size)
    {
        sprintf(msg, "[STM32 OTA] Error: data len overflow, rx=%d, max=%d\r\n", 
                data->data_length, g_file_transfer_ctx.packet_size);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        /* 发送错误确认（发送期望的包索引） */
        UART_Comm_SendFileAck(g_file_transfer_ctx.current_packet, 1);
        return;
    }
    
    /* 验证CRC16 */
    uint16_t received_crc = data->crc16;
    uint16_t calculated_crc = Protocol_CalcCRC16(data->data, data->data_length);
    
    if (received_crc != calculated_crc)
    {
        sprintf(msg, "[STM32 OTA] CRC Error: expect=0x%04X, rx=0x%04X, pkt=%lu\r\n", 
                calculated_crc, received_crc, data->packet_index);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        
        /* 发送NACK，请求重传（发送期望的包索引） */
        UART_Comm_SendFileAck(g_file_transfer_ctx.current_packet, 1);
        return;
    }
    
    /* 直接写入FatFS文件 */
    if (g_file_transfer_ctx.state == FILE_TRANSFER_DATA_TRANSFER)
    {
        // 直接写入（OTA进行中，Storage不会写入）
        UINT bytes_written;
        FRESULT fres = f_write(&g_file_handle, data->data, data->data_length, &bytes_written);
        
        if (fres == FR_OK && bytes_written == data->data_length)
        {
            g_file_transfer_ctx.received_size += bytes_written;
        
            /* 更新CRC16 */
            g_file_transfer_ctx.calculated_crc16 = Protocol_CalcCRC16(
                data->data, data->data_length);
        
            /* 更新活动时间 */
            g_file_transfer_ctx.last_activity_time = HAL_GetTick();
        
            /* 每100个包打印一次进度 */
            if (data->packet_index % 100 == 0) {
                uint32_t progress = (g_file_transfer_ctx.received_size * 100) / g_file_transfer_ctx.file_size;
                sprintf(msg, "[STM32 OTA] RX: %lu/%lu bytes (%lu%%), pkt=%lu\r\n", 
                        g_file_transfer_ctx.received_size, g_file_transfer_ctx.file_size, 
                        progress, data->packet_index);
                HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
            }
        
            /* 更新当前数据包索引 */
            g_file_transfer_ctx.current_packet++;
        
            /* 发送ACK确认（发送下一个期望的包索引） */
            UART_Comm_SendFileAck(g_file_transfer_ctx.current_packet, 0);
        }
        else
        {
            /* 发送NACK */
            UART_Comm_SendFileAck(data->packet_index, 1);
        }
}
}

/**
 * 处理文件传输结束包
 * @param end 结束包数据
 */
void UART_Comm_ProcessFileEnd(const Payload_FileEnd_t* end)
{
    char msg[128];
    
    if (end == NULL)
    {
        return;
    }
    
    sprintf(msg, "[STM32 OTA] ====== RX FILE END ======\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    sprintf(msg, "[STM32 OTA] Status: %d, RX bytes: %lu\r\n", end->status, end->received_size);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    if (end->status == 0)
    {
        /* 验证文件大小 */
        if (g_file_transfer_ctx.received_size == g_file_transfer_ctx.file_size)
        {
            sprintf(msg, "[STM32 OTA] Size verify: OK (%lu bytes)\r\n", g_file_transfer_ctx.received_size);
            HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
            
            /* 验证CRC16 */
            if (g_file_transfer_ctx.calculated_crc16 == g_file_transfer_ctx.file_crc16)
            {
                sprintf(msg, "[STM32 OTA] CRC16 verify: OK (0x%04X)\r\n", g_file_transfer_ctx.calculated_crc16);
                HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
                
                /* 关闭FATFS文件 */
                FRESULT fres = f_close(&g_file_handle);
                
                if (fres == FR_OK)
                {
                    sprintf(msg, "[STM32 OTA] File close OK!\r\n");
                    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
                }
                else
                {
                    sprintf(msg, "[STM32 OTA] Error: file close failed, fres=%d\r\n", fres);
                    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
                }
                
                /* 提取文件后缀名用于目录列出 */
                char dir_path[50];
                char* dot_pos = strrchr(g_file_transfer_ctx.file_name, '.');
                if (dot_pos != NULL)
                {
                    /* 有后缀名 */
                    strncpy(dir_path, dot_pos + 1, sizeof(dir_path) - 1);
                    dir_path[sizeof(dir_path) - 1] = '\0';
                }
                else
                {
                    // 无后缀名，使用"other"文件夹
                    strncpy(dir_path, "other", sizeof(dir_path) - 1);
                }
                
                // 列出根目录下的文件和文件夹
                DIR dir;
                FILINFO fno;
                fres = f_opendir(&dir, "0:/");
                if (fres == FR_OK)
                {
                    while (f_readdir(&dir, &fno) == FR_OK && fno.fname[0])
                    {
                        // 遍历目录
                    }
                    f_closedir(&dir);
                }
                
                // 列出对应后缀名文件夹的内容
                char full_dir_path[60];
                sprintf(full_dir_path, "0:/%s", dir_path);
                
                fres = f_opendir(&dir, full_dir_path);
                if (fres == FR_OK)
                {
                    while (f_readdir(&dir, &fno) == FR_OK && fno.fname[0])
                    {
                        // 遍历目录
                    }
                    f_closedir(&dir);
                }
                
                g_file_transfer_ctx.state = FILE_TRANSFER_COMPLETE;
            }
            else
            {
                // CRC16 不匹配
                
                // 关闭文件
                f_close(&g_file_handle);
                g_file_transfer_ctx.state = FILE_TRANSFER_ERROR;
            }
        }
        else
        {
            // 文件大小不匹配
            
            // 关闭文件
            f_close(&g_file_handle);
            g_file_transfer_ctx.state = FILE_TRANSFER_ERROR;
        }
    }
    else
    {
        // 文件传输失败
        
        // 关闭文件
        f_close(&g_file_handle);
        g_file_transfer_ctx.state = FILE_TRANSFER_ERROR;
    }
    
    /* 重置文件传输状态 */
    if (g_file_transfer_ctx.state == FILE_TRANSFER_COMPLETE || g_file_transfer_ctx.state == FILE_TRANSFER_ERROR)
    {
        g_file_transfer_ctx.state = FILE_TRANSFER_IDLE;
        
        // 清除OTA标志位，允许Storage任务写入
        ota_in_progress = 0;
    }
}

/**
 * 发送文件传输确认包
 * @param packet_index 确认的数据包索引
 * @param status 状态：0=成功, 1=失败
 * @return HAL状态
 */
HAL_StatusTypeDef UART_Comm_SendFileAck(uint32_t packet_index, uint8_t status)
{
    /* 准备文件传输确认包 */
    memset(&g_uart_state.tx_packet, 0, sizeof(UART_Packet_t));
    g_uart_state.tx_packet.head = PROTOCOL_HEAD;
    g_uart_state.tx_packet.type = PKT_TYPE_FILE_ACK;
    g_uart_state.tx_packet.ack_status = g_uart_state.last_ack_status;
    g_uart_state.tx_packet.data.file_ack.packet_index = packet_index;
    g_uart_state.tx_packet.data.file_ack.status = status;
    g_uart_state.tx_packet.tail = PROTOCOL_TAIL;
    
    /* 计算校验和 */
    Protocol_UpdateChecksum(&g_uart_state.tx_packet);
    
    /* 确保帧尾正确设置 */
    g_uart_state.tx_packet.tail = PROTOCOL_TAIL;
    
    /* 创建正确的32字节数据包 */
    uint8_t tx_packet[32];
    
    /* 手动构建数据包，确保每个字段都在正确的位置 */
    tx_packet[0] = PROTOCOL_HEAD;        // 帧头
    tx_packet[1] = PKT_TYPE_FILE_ACK;      // 类型
    tx_packet[2] = g_uart_state.last_ack_status; // ACK状态
    
    /* 复制数据部分（27字节） */
    memcpy(&tx_packet[3], &g_uart_state.tx_packet.data, 27);
    
    /* 计算校验和 */
    uint8_t checksum = 0;
    for (int i = 0; i < 27; i++) {
        checksum += tx_packet[3 + i];
    }
    tx_packet[30] = checksum;            // 校验和
    tx_packet[31] = PROTOCOL_TAIL;        // 帧尾
    
    /* 发送数据包 */
    HAL_StatusTypeDef tx_status = HAL_UART_Transmit(
        &huart6,
        tx_packet,
        32,  /* 固定发送32字节 */
        100  /* 超时100ms */
    );
    
    /* 重置ACK状态 */
    if (tx_status == HAL_OK)
    {
        g_uart_state.last_ack_status = ACK_NONE;
    }
    
    return tx_status;
}

// ================= YMODEM 协议实现 =================

/**
 * 计算CRC16校验值
 * @param data: 数据指针
 * @param length: 数据长度
 * @return: CRC16校验值
 */
uint16_t YMODEM_CalcCRC16(const uint8_t* data, uint16_t length) {
    uint16_t crc = 0x0000;
    while (length--) {
        crc ^= (*data++) << 8;
        for (int i = 0; i < 8; i++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/**
 * 验证YMODEM数据包
 * @param packet: 数据包指针
 * @return: 是否有效
 */
bool YMODEM_ValidatePacket(YMODEM_Packet_t* packet) {
    if (!packet) {
        return false;
    }
    
    // 检查包号和包号补码
    if ((packet->packet_num + packet->packet_num_complement) != 0xFF) {
        return false;
    }
    
    // 计算CRC并验证
    uint16_t calculated_crc;
    if (packet->type == YMODEM_STX) {
        calculated_crc = YMODEM_CalcCRC16(packet->payload.data_1024, YMODEM_PACKET_SIZE_1024);
    } else {
        calculated_crc = YMODEM_CalcCRC16(packet->payload.data_128, YMODEM_PACKET_SIZE_128);
    }
    
    return (calculated_crc == packet->crc);
}

/**
 * 发送ACK响应
 */
void YMODEM_SendACK(void) {
    uint8_t ack = YMODEM_ACK;
    HAL_UART_Transmit(&huart6, &ack, 1, 100);
}

/**
 * 发送NAK响应
 */
void YMODEM_SendNAK(void) {
    uint8_t nak = YMODEM_NAK;
    HAL_UART_Transmit(&huart6, &nak, 1, 100);
}

/**
 * 发送CAN响应
 */
void YMODEM_SendCAN(void) {
    uint8_t can = YMODEM_CAN;
    HAL_UART_Transmit(&huart6, &can, 1, 100);
    HAL_Delay(10);
    HAL_UART_Transmit(&huart6, &can, 1, 100);
}

/**
 * 重置YMODEM上下文
 */
void YMODEM_ResetContext(void) {
    g_ymodem_ctx.state = YMODEM_STATE_IDLE;
    g_ymodem_ctx.current_packet = 0;
    g_ymodem_ctx.file_size = 0;
    g_ymodem_ctx.bytes_received = 0;
    g_ymodem_ctx.last_activity_time = 0;
    g_ymodem_ctx.use_1024_packets = true;
    memset(g_ymodem_ctx.file_name, 0, sizeof(g_ymodem_ctx.file_name));
    if (g_ymodem_ctx.file_buffer) {
        free(g_ymodem_ctx.file_buffer);
        g_ymodem_ctx.file_buffer = NULL;
    }
    g_ymodem_ctx.calculated_crc16 = 0;
    
    g_ymodem_rx_index = 0;
    g_ymodem_last_rx_tick = 0;
    memset(g_ymodem_rx_buffer, 0, sizeof(g_ymodem_rx_buffer));
    
    char msg[80];
    sprintf(msg, "[YMODEM] Context reset complete\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
}

/**
 * 处理文件信息包
 */
void YMODEM_HandleFileInfo(YMODEM_FileInfo_t* file_info) {
    if (!file_info) {
        return;
    }
    
    strncpy(g_ymodem_ctx.file_name, file_info->file_name, sizeof(g_ymodem_ctx.file_name) - 1);
    g_ymodem_ctx.file_name[sizeof(g_ymodem_ctx.file_name) - 1] = '\0';
    
    g_ymodem_ctx.file_size = atol(file_info->file_size);
    
    g_ymodem_ctx.file_buffer = (uint8_t*)malloc(g_ymodem_ctx.file_size);
    if (!g_ymodem_ctx.file_buffer) {
        YMODEM_SendCAN();
        YMODEM_ResetContext();
        return;
    }
    
    memset(g_ymodem_ctx.file_buffer, 0, g_ymodem_ctx.file_size);
    g_ymodem_ctx.bytes_received = 0;
    g_ymodem_ctx.calculated_crc16 = 0;
    g_ymodem_ctx.current_packet = 1;
    
    YMODEM_SendACK();
    
    g_ymodem_ctx.state = YMODEM_STATE_RECEIVE_DATA;
    
    char msg[100];
    sprintf(msg, "[YMODEM] File info - Name: %s, Size: %lu bytes\r\n", 
            g_ymodem_ctx.file_name, g_ymodem_ctx.file_size);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
}

/**
 * 处理数据数据包
 * @param packet: 数据包
 */
void YMODEM_HandleDataPacket(YMODEM_Packet_t* packet) {
    if (!packet || !g_ymodem_ctx.file_buffer) {
        return;
    }
    
    if (packet->packet_num != g_ymodem_ctx.current_packet) {
        YMODEM_SendNAK();
        return;
    }
    
    uint16_t data_size = (packet->type == YMODEM_STX) ? YMODEM_PACKET_SIZE_1024 : YMODEM_PACKET_SIZE_128;
    
    uint32_t remaining = g_ymodem_ctx.file_size - g_ymodem_ctx.bytes_received;
    uint16_t write_size = (remaining < data_size) ? remaining : data_size;
    
    if (packet->type == YMODEM_STX) {
        memcpy(&g_ymodem_ctx.file_buffer[g_ymodem_ctx.bytes_received], 
               packet->payload.data_1024, write_size);
    } else {
        memcpy(&g_ymodem_ctx.file_buffer[g_ymodem_ctx.bytes_received], 
               packet->payload.data_128, write_size);
    }
    
    g_ymodem_ctx.bytes_received += write_size;
    
    YMODEM_SendACK();
    
    g_ymodem_ctx.current_packet++;
    
    uint8_t progress = (uint8_t)((g_ymodem_ctx.bytes_received * 100) / g_ymodem_ctx.file_size);
    char msg[80];
    sprintf(msg, "[YMODEM] Receiving... %lu/%lu bytes (%d%%)\r\n", 
            g_ymodem_ctx.bytes_received, g_ymodem_ctx.file_size, progress);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
    
    if (g_ymodem_ctx.bytes_received >= g_ymodem_ctx.file_size) {
        sprintf(msg, "[YMODEM] All data received! Total: %lu bytes\r\n", g_ymodem_ctx.bytes_received);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        g_ymodem_ctx.state = YMODEM_STATE_FINISH;
    }
}

/**
 * 处理EOT（传输结束）
 */
void YMODEM_HandleEOT(void) {
    // 发送NAK，要求发送方再次发送EOT
    YMODEM_SendNAK();
    
    // 更新状态
    g_ymodem_ctx.state = YMODEM_STATE_WAIT_PACKET;
}

/**
 * 处理YMODEM数据包
 * @param packet: 数据包
 */
void YMODEM_HandlePacket(YMODEM_Packet_t* packet) {
    if (!packet) {
        return;
    }
    
    switch (packet->type) {
        case YMODEM_STX:
        case YMODEM_SOH:
            if (YMODEM_ValidatePacket(packet)) {
                if (packet->packet_num == 0) {
                    if (packet->payload.file_info.file_name[0] == '\0') {
                        char msg[100];
                        sprintf(msg, "[YMODEM] End session packet received\r\n");
                        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
                        
                        YMODEM_SendACK();
                        g_ymodem_ctx.state = YMODEM_STATE_FINISH;
                    } else {
                        YMODEM_HandleFileInfo(&packet->payload.file_info);
                    }
                } else {
                    YMODEM_HandleDataPacket(packet);
                }
            } else {
                YMODEM_SendNAK();
            }
            break;
        
        case YMODEM_EOT:
            YMODEM_HandleEOT();
            break;
        
        default:
            YMODEM_SendNAK();
            break;
    }
}

/**
 * 处理接收到的YMODEM数据
 * @param data: 接收到的数据
 */
void YMODEM_ProcessReceivedData(uint8_t data) {
    g_ymodem_last_rx_tick = HAL_GetTick();
    
    switch (g_ymodem_ctx.state) {
        case YMODEM_STATE_IDLE:
            if (data == YMODEM_C) {
                g_ymodem_ctx.state = YMODEM_STATE_RECEIVE_FILE_INFO;
                g_ymodem_rx_index = 0;
                
                char msg[80];
                sprintf(msg, "[YMODEM] Received 'C', waiting for file info...\r\n");
                HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
            }
            break;
        
        case YMODEM_STATE_RECEIVE_FILE_INFO:
        case YMODEM_STATE_RECEIVE_DATA:
            g_ymodem_rx_buffer[g_ymodem_rx_index++] = data;
            
            if (g_ymodem_rx_index >= YMODEM_PACKET_1024_TOTAL_SIZE) {
                g_ymodem_rx_index = YMODEM_PACKET_1024_TOTAL_SIZE - 1;
            }
            
            if (data == YMODEM_EOT && g_ymodem_rx_index == 1) {
                YMODEM_HandleEOT();
                g_ymodem_rx_index = 0;
            }
            else if ((g_ymodem_rx_buffer[0] == YMODEM_STX && g_ymodem_rx_index >= YMODEM_PACKET_1024_TOTAL_SIZE) ||
                     (g_ymodem_rx_buffer[0] == YMODEM_SOH && g_ymodem_rx_index >= YMODEM_PACKET_128_TOTAL_SIZE)) {
                YMODEM_HandlePacket((YMODEM_Packet_t*)g_ymodem_rx_buffer);
                g_ymodem_rx_index = 0;
            }
            break;
        
        case YMODEM_STATE_WAIT_PACKET:
            if (data == YMODEM_EOT) {
                YMODEM_SendACK();
                
                char msg[100];
                sprintf(msg, "[YMODEM] EOT received, sending ACK and 'C'...\r\n");
                HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
                
                HAL_Delay(100);
                
                uint8_t c_char = YMODEM_C;
                HAL_UART_Transmit(&huart6, &c_char, 1, 100);
                
                g_ymodem_ctx.state = YMODEM_STATE_RECEIVE_FILE_INFO;
                g_ymodem_rx_index = 0;
            }
            break;
        
        case YMODEM_STATE_FINISH:
            {
                char msg[100];
                sprintf(msg, "[YMODEM] Transfer complete! Saving file...\r\n");
                HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
                
                if (g_ymodem_ctx.file_buffer && g_ymodem_ctx.bytes_received > 0) {
                    char file_path[100];
                    sprintf(file_path, "0:/%s", g_ymodem_ctx.file_name);
                    
                    FIL file;
                    FRESULT fres = f_open(&file, file_path, FA_CREATE_ALWAYS | FA_WRITE);
                    if (fres == FR_OK) {
                        UINT bytes_written;
                        fres = f_write(&file, g_ymodem_ctx.file_buffer, g_ymodem_ctx.bytes_received, &bytes_written);
                        if (fres == FR_OK && bytes_written == g_ymodem_ctx.bytes_received) {
                            sprintf(msg, "[YMODEM] File saved - %s (%lu bytes)\r\n", 
                                    g_ymodem_ctx.file_name, bytes_written);
                            HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
                        } else {
                            sprintf(msg, "[YMODEM] File write failed - %d\r\n", fres);
                            HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
                        }
                        f_close(&file);
                    } else {
                        sprintf(msg, "[YMODEM] File open failed - %d\r\n", fres);
                        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
                    }
                }
                
                YMODEM_ResetContext();
            }
            break;
        
        default:
            break;
    }
}



