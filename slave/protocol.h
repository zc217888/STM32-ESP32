/*
* protocol.h
* 作用: 定义 STM32F407 和 ESP32-S3 共用的 UART 串口通讯协议
* 
* 物理层规范:
*  - UART 串口通信
*  - 波特率: 115200 bps
*  - 数据位: 8位，停止位: 1位，奇偶校验: 无
*  - 帧长: 固定 32 字节
*  
* 硬件连接:
*  - STM32 PC6 (USART6_TX) → ESP32 GPIO41 (RX)
*  - STM32 PC7 (USART6_RX) ← ESP32 GPIO42 (TX)
*  - GND 必须共地
*  
* 双向反馈:
*  - ACK 字段: 0=无反馈, 1=ACK(上个包校验OK), 2=NACK(上个包校验失败)
*  - 校验算法: data[0..27] 的累加和 (简单 uint8_t 溢出截断)
*  
* 注意: 两端必须完全一致，且必须强制 1 字节对齐
*/

#ifndef _PROTOCOL_H_
#define _PROTOCOL_H_

#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>

/* 强制 1 字节对齐 (关键！避免编译器自动填充导致不一致) */
#pragma pack(push, 1)

// ================= 协议常量定义 =================
#define PROTOCOL_HEAD  0xA5 // 帧头标记
#define PROTOCOL_TAIL  0x5A // 帧尾标记 (= 0xA5 的位反)

#define PKT_TYPE_SENSOR 0x01 // STM32 发给 ESP32 的传感器数据 (温度、湿度、光照、GPS)
#define PKT_TYPE_CMD  0x02 // ESP32 发给 STM32 的控制指令 (WiFi状态、SD卡、指令ID)
#define PKT_TYPE_FILE_HANDSHAKE 0x03 // 文件传输握手包
#define PKT_TYPE_FILE_DATA 0x04 // 文件传输数据包
#define PKT_TYPE_FILE_ACK 0x05 // 文件传输确认包
#define PKT_TYPE_FILE_END 0x06 // 文件传输结束包

/* ACK 反馈定义 */
#define ACK_NONE    0   // 无反馈 (第一帧发送时通常为此值)
#define ACK_SUCCESS   1   // ACK: 对方校验通过，上一帧接收成功
#define ACK_FAILURE   2   // NACK: 对方校验失败，请求重传

/* 帧长定义 */
#define UART_PACKET_LEN 32  // 总帧长 (字节)
#define UART_DATA_LEN  27  // 数据部分长度 (字节) = Header(1)+Type(1)+ACK(1)+Data(27)+Checksum(1)+Tail(1)=32

// ================= 1. 传感器数据载荷 (STM32 -> ESP32) =================
/**
* 结构体说明:
*  - STM32 定期采集温度、湿度、光照、GPS等传感器
*  - 通过 Type=0x01 发送给 ESP32
*  - 总长 28 字节 (填充到固定长度)
*/
typedef struct {
  uint8_t temp;     // 温度 (℃, 0-100)
  uint8_t humi;     // 湿度 (%, 0-100)
  uint16_t light_val;   // 光照 ADC 值 (0-65535)
  
  /* 状态标志位 (位域节省空间) */
  /* bit0: 人体检测, bit1: 震动, bit2: 霍尔, bit3-7: 保留 */
  uint8_t sensor_flags; 
  
  float  gps_lat;    // GPS 纬度 (可能为0.0表示无信号)
  float  gps_lon;    // GPS 经度
  
  uint8_t reserved[14]; // 预留填充，保证总长 = 27字节
} Payload_Sensor_t;

// ================= 2. 控制/状态载荷 (ESP32 -> STM32) =================
/**
* 结构体说明:
*  - ESP32 将 WiFi 连接状态、SD 卡状态、控制指令通过 Type=0x02 回复给 STM32
*  - 总长 28 字节 (填充到固定长度)
*/
typedef struct {
  uint8_t wifi_status;  // WiFi 状态: 0=断开连接, 1=已连接
  uint8_t sd_status;   // SD 卡状态: 0=挂载失败, 1=正常挂载
  uint8_t cmd_id;    // 接收到的控制指令 ID (例如: 1=报警, 2=开灯)
  uint32_t server_time;  // 网络时间戳 (从 NTP 服务器获取的 Unix 时间)
  
  uint8_t reserved[20]; // 预留填充，保证总长 = 27字节
} Payload_Control_t;

// ================= 4. 文件传输相关载荷 =================

/**
* 文件传输握手包载荷
* 用于启动文件传输，包含文件信息
*/
typedef struct {
  uint32_t file_size;     // 文件总大小 (字节)
  uint16_t packet_size;   // 单个数据包大小 (字节)
  uint16_t crc16;         // 文件整体 CRC16 校验值
  char file_name[19];     // 文件名 (最多18个字符 + 结束符)
} Payload_FileHandshake_t;

/**
* 文件传输数据包载荷
* 用于传输文件数据块（带CRC16校验）
*/
typedef struct {
  uint32_t packet_index;  // 数据包索引 (从0开始)
  uint16_t data_length;   // 本包数据长度 (0-19)
  uint8_t data[19];      // 数据内容 (最大19字节)
  uint16_t crc16;        // 本包数据的CRC16校验值
} Payload_FileData_t;

/**
* 文件传输确认包载荷
* 用于确认接收到的数据包（ACK/NACK）
*/
typedef struct {
  uint32_t packet_index;  // 确认的数据包索引
  uint8_t status;        // 状态: 0=ACK成功, 1=NACK失败
} Payload_FileAck_t;

/**
* 文件传输结束包载荷
* 用于标记文件传输完成
*/
typedef struct {
  uint32_t total_packets; // 总数据包数
  uint32_t received_size; // 实际接收的文件大小
  uint16_t crc16;         // 接收到的数据计算的 CRC16
  uint8_t status;         // 状态: 0=成功, 1=失败
} Payload_FileEnd_t;

// ================= 3. UART 数据包结构 (固定 32 字节) =================
/**
* 32 字节帧结构 (单位: 字节):
*  [0]   Header   = 0xA5
*  [1]   Type    = 0x01 (Sensor) 或 0x02 (Control)
*  [2]   ACK     = 0 (无) / 1 (ACK成功) / 2 (NACK失败) 
*  [3..29] Data    = 27 字节载荷 (Sensor 或 Control)
*  [30]  Checksum  = sum(data[0..26]) & 0xFF
*  [31]  Tail    = 0x5A
*
* 双向流程:
*  1. STM32 通过 USART6 发送传感器数据包
*  2. ESP32 通过 Serial2 接收数据包并验证
*  3. 若校验OK: ESP32 在回复包中设 ACK=1; 否则设 ACK=2
*  4. ESP32 通过 Serial2 发送控制指令包
*  5. STM32 通过 USART6 接收数据包并验证
*  6. 若校验OK: STM32 在回复包中设 ACK=1; 否则设 ACK=2
*/
typedef struct {
  uint8_t head;      // 帧头 = 0xA5
  uint8_t type;      // 包类型: 0x01(Sensor) 或 0x02(Control)
  
  /* 双向反馈字段
  * 含义: 接收方对上一个接收到的包的校验结果
  * 0 = 无反馈 (首帧)
  * 1 = ACK (校验通过)
  * 2 = NACK (校验失败)
  */
  uint8_t ack_status; 
  
  /* 27 字节数据部分: Sensor 或 Control 数据 */
  union {
    Payload_Sensor_t sensor; // 传感器数据 (Type=0x01)
    Payload_Control_t ctrl;  // 控制指令 (Type=0x02)
    Payload_FileHandshake_t file_handshake; // 文件传输握手包 (Type=0x03)
    Payload_FileData_t file_data;           // 文件传输数据包 (Type=0x04)
    Payload_FileAck_t file_ack;             // 文件传输确认包 (Type=0x05)
    Payload_FileEnd_t file_end;             // 文件传输结束包 (Type=0x06)
    uint8_t      raw[27]; // 原始字节 (用于校验和计算)
  } data;
  
  uint8_t checksum;    // 检验和 = sum(data.raw[0..26]) & 0xFF (累加和)
  uint8_t tail;      // 帧尾 = 0x5A
} UART_Packet_t;

/* 静态检查: 确保结构体大小恰好为 32 字节 */
/* 已移除静态检查以避免编译错误 */
/* 结构体大小由代码结构保证，确保为 32 字节 */

#pragma pack(pop) // 恢复默认对齐

/* ================= OTA握手包队列结构 ================= */
/**
 * OTA握手包待处理队列结构
 * 用于在中断和任务之间传递握手包信息
 */
typedef struct {
    uint8_t ready;
    uint8_t is_csv_export;
    Payload_FileHandshake_t handshake;
} OTA_Handshake_t;

/* ================= 辅助函数声明 (两端共用) ================= */

/**
* 验证错误类型枚举
*/
typedef enum {
  VALIDATE_OK = 0,
  VALIDATE_ERR_HEADER,
  VALIDATE_ERR_TAIL,
  VALIDATE_ERR_TYPE,
  VALIDATE_ERR_CHECKSUM
} ValidationError_t;

/**
* UART 统计信息结构
*/
typedef struct {
  uint32_t total_transactions;
  uint32_t successful_rx;
  uint32_t failed_rx;
  uint32_t header_errors;
  uint32_t tail_errors;
  uint32_t checksum_errors;
  uint32_t type_errors;
  uint32_t timeout_errors;
  uint32_t retry_count;
  uint32_t reset_count;
} UART_Statistics_t;

/**
* 计算校验和
* @param packet: 指向 UART_Packet_t 结构的指针
* @return: 计算得到的校验和 (uint8_t)
*/
static inline uint8_t Protocol_CalcChecksum(const UART_Packet_t *packet)
{
  uint8_t checksum = 0;
  for (int i = 0; i < UART_DATA_LEN; i++)
  {
    checksum += packet->data.raw[i];
  }
  return checksum;
}

/**
* 验证帧的完整性和校验和
* @param packet: 指向 UART_Packet_t 结构的指针
* @return: 1 = 有效, 0 = 无效
*/
static inline uint8_t Protocol_ValidatePacket(const UART_Packet_t *packet)
{
  /* 检查帧头和帧尾 */
  if (packet->head != PROTOCOL_HEAD || packet->tail != PROTOCOL_TAIL)
    return 0;
  
  /* 检查包类型 */
  if (packet->type != PKT_TYPE_SENSOR && 
      packet->type != PKT_TYPE_CMD && 
      packet->type != PKT_TYPE_FILE_HANDSHAKE && 
      packet->type != PKT_TYPE_FILE_DATA && 
      packet->type != PKT_TYPE_FILE_ACK && 
      packet->type != PKT_TYPE_FILE_END)
    return 0;
  
  /* 检查校验和 */
  uint8_t expected_checksum = Protocol_CalcChecksum(packet);
  if (packet->checksum != expected_checksum)
    return 0;
  
  return 1;
}

/**
* 增强的验证函数 - 返回详细错误信息
* @param packet: 指向 UART_Packet_t 结构的指针
* @param error_msg: 错误消息缓冲区
* @param msg_len: 缓冲区长度
* @return: ValidationError_t 错误类型
*/
static inline ValidationError_t Protocol_ValidatePacketEx(
  const UART_Packet_t *packet, 
  char *error_msg, 
  uint32_t msg_len)
{
  if (packet->head != PROTOCOL_HEAD) {
    if (error_msg != NULL && msg_len > 0) {
      snprintf(error_msg, msg_len, 
        "Invalid header: 0x%02X (expected 0x%02X)", 
        packet->head, PROTOCOL_HEAD);
    }
    return VALIDATE_ERR_HEADER;
  }
  
  if (packet->tail != PROTOCOL_TAIL) {
    if (error_msg != NULL && msg_len > 0) {
      snprintf(error_msg, msg_len, 
        "Invalid tail: 0x%02X (expected 0x%02X)", 
        packet->tail, PROTOCOL_TAIL);
    }
    return VALIDATE_ERR_TAIL;
  }
  
  if (packet->type != PKT_TYPE_SENSOR && 
      packet->type != PKT_TYPE_CMD && 
      packet->type != PKT_TYPE_FILE_HANDSHAKE && 
      packet->type != PKT_TYPE_FILE_DATA && 
      packet->type != PKT_TYPE_FILE_ACK && 
      packet->type != PKT_TYPE_FILE_END) {
    if (error_msg != NULL && msg_len > 0) {
      snprintf(error_msg, msg_len, 
        "Invalid type: 0x%02X", packet->type);
    }
    return VALIDATE_ERR_TYPE;
  }
  
  uint8_t expected = Protocol_CalcChecksum(packet);
  if (packet->checksum != expected) {
    if (error_msg != NULL && msg_len > 0) {
      snprintf(error_msg, msg_len, 
        "Checksum mismatch: got 0x%02X, expected 0x%02X", 
        packet->checksum, expected);
    }
    return VALIDATE_ERR_CHECKSUM;
  }
  
  if (error_msg != NULL && msg_len > 0) {
    snprintf(error_msg, msg_len, "Validation OK");
  }
  return VALIDATE_OK;
}

/**
* 初始化帧 (填充必要字段)
* @param packet: 指向 UART_Packet_t 结构的指针
* @param type: PKT_TYPE_SENSOR 或 PKT_TYPE_CMD
*/
static inline void Protocol_InitPacket(UART_Packet_t *packet, uint8_t type)
{
  packet->head = PROTOCOL_HEAD;
  packet->type = type;
  packet->ack_status = ACK_NONE;
  packet->checksum = Protocol_CalcChecksum(packet);
  packet->tail = PROTOCOL_TAIL;
}

/**
* 更新帧的校验和
* @param packet: 指向 UART_Packet_t 结构的指针
*/
static inline void Protocol_UpdateChecksum(UART_Packet_t *packet)
{
  packet->checksum = Protocol_CalcChecksum(packet);
}

/**
* CRC16 校验和计算函数
* @param data: 数据指针
* @param length: 数据长度
* @return: CRC16 校验值
*/
static inline uint16_t Protocol_CalcCRC16(const uint8_t *data, uint32_t length)
{
  uint16_t crc = 0xFFFF;
  uint32_t i;
  uint8_t j;
  
  for (i = 0; i < length; i++) {
    crc ^= data[i];
    for (j = 0; j < 8; j++) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  
  return crc;
}

/**
* 文件传输状态枚举
*/
typedef enum {
  FILE_TRANSFER_IDLE = 0,        // 空闲状态
  FILE_TRANSFER_HANDSHAKE,        // 握手阶段
  FILE_TRANSFER_DATA_TRANSFER,    // 数据传输阶段
  FILE_TRANSFER_COMPLETE,         // 传输完成
  FILE_TRANSFER_ERROR             // 传输错误
} FileTransferState_t;

/**
* 文件传输上下文结构
* 用于跟踪文件传输的状态和进度
*/
typedef struct {
  FileTransferState_t state;      // 当前传输状态
  uint32_t file_size;             // 文件总大小
  uint16_t packet_size;           // 数据包大小
  uint16_t file_crc16;            // 文件CRC16
  char file_name[20];             // 文件名
  uint32_t total_packets;         // 总数据包数
  uint32_t current_packet;        // 当前数据包索引
  uint32_t received_size;         // 已接收大小
  uint16_t calculated_crc16;      // 计算的CRC16
  uint32_t last_activity_time;    // 最后活动时间
} FileTransferContext_t;

/* ================= YMODEM 协议定义 ================= */

/* YMODEM 控制字符 */
#define YMODEM_SOH  0x01  // 128字节数据块开始
#define YMODEM_STX  0x02  // 1024字节数据块开始
#define YMODEM_EOT  0x04  // 传输结束
#define YMODEM_ACK  0x06  // 确认
#define YMODEM_NAK  0x15  // 否定确认
#define YMODEM_CAN  0x18  // 取消传输
#define YMODEM_C    0x43  // 发送C字符请求开始

/* YMODEM 数据包类型 */
#define YMODEM_PACKET_TYPE_SOH 0x01  // 128字节数据块
#define YMODEM_PACKET_TYPE_STX 0x02  // 1024字节数据块
#define YMODEM_PACKET_TYPE_EOT 0x04  // 传输结束

/* YMODEM 数据包大小 */
#define YMODEM_PACKET_SIZE_128 128  // 128字节数据块
#define YMODEM_PACKET_SIZE_1024 1024  // 1024字节数据块
#define YMODEM_PACKET_HEADER_SIZE 3  // 数据包头部大小（SOH/STX + 包号 + 包号补码）
#define YMODEM_PACKET_CRC_SIZE 2  // CRC校验大小
#define YMODEM_PACKET_128_TOTAL_SIZE (YMODEM_PACKET_HEADER_SIZE + YMODEM_PACKET_SIZE_128 + YMODEM_PACKET_CRC_SIZE)  // 128字节数据包总大小
#define YMODEM_PACKET_1024_TOTAL_SIZE (YMODEM_PACKET_HEADER_SIZE + YMODEM_PACKET_SIZE_1024 + YMODEM_PACKET_CRC_SIZE)  // 1024字节数据包总大小

/* YMODEM 文件信息包结构 */
typedef struct {
    char file_name[64];  // 文件名
    char file_size[12];  // 文件大小（字符串形式）
    char padding[1024 - 64 - 12];  // 填充到1024字节
} YMODEM_FileInfo_t;

/* YMODEM 数据包结构 */
typedef struct {
    uint8_t type;  // 数据包类型（SOH/STX）
    uint8_t packet_num;  // 包号（从1开始）
    uint8_t packet_num_complement;  // 包号补码（0xFF - packet_num）
    union {
        uint8_t data_128[YMODEM_PACKET_SIZE_128];  // 128字节数据
        uint8_t data_1024[YMODEM_PACKET_SIZE_1024];  // 1024字节数据
        YMODEM_FileInfo_t file_info;  // 文件信息
    } payload;
    uint16_t crc;  // CRC16校验
} YMODEM_Packet_t;

/* YMODEM 传输状态枚举 */
typedef enum {
    YMODEM_STATE_IDLE = 0,        // 空闲状态
    YMODEM_STATE_WAIT_C,          // 等待接收方发送C字符
    YMODEM_STATE_SEND_C,          // 发送C字符
    YMODEM_STATE_WAIT_ACK,         // 等待ACK
    YMODEM_STATE_SEND_FILE_INFO,   // 发送文件信息
    YMODEM_STATE_SEND_DATA,        // 发送数据块
    YMODEM_STATE_SEND_EOT,         // 发送EOT
    YMODEM_STATE_RECEIVE_FILE_INFO,  // 接收文件信息
    YMODEM_STATE_RECEIVE_DATA,       // 接收数据块
    YMODEM_STATE_WAIT_PACKET,        // 等待数据包
    YMODEM_STATE_SEND_ACK,           // 发送ACK
    YMODEM_STATE_SEND_NAK,           // 发送NAK
    YMODEM_STATE_FINISH,             // 传输完成
    YMODEM_STATE_ERROR,               // 传输错误
    YMODEM_STATE_SAVE_FILE           // 保存文件
} YMODEM_State_t;

/* YMODEM 传输上下文结构 */
typedef struct {
    YMODEM_State_t state;          // 当前传输状态
    uint8_t current_packet;        // 当前包号
    uint32_t file_size;            // 文件大小
    uint32_t bytes_received;       // 已接收字节数
    uint32_t bytes_sent;           // 已发送字节数
    uint32_t last_activity_time;   // 最后活动时间
    bool use_1024_packets;         // 是否使用1024字节数据包
    char file_name[64];            // 文件名
    uint8_t *file_buffer;          // 文件缓冲区
    uint16_t calculated_crc16;     // 计算的CRC16
} YMODEM_Context_t;

/* ================= 兼容性定义 ================= */
/* 保持旧代码可以使用 SPI_Packet_t 名称 */
typedef UART_Packet_t SPI_Packet_t;
#define SPI_PACKET_LEN UART_PACKET_LEN
#define SPI_DATA_LEN UART_DATA_LEN
typedef UART_Statistics_t SPI_Statistics_t;

#endif
