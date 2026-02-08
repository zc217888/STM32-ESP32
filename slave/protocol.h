/*
 * protocol.h
 * 作用: 定义 STM32F407 和 ESP32-S3 共用的 SPI 全双工通讯协议
 * 
 * 物理层规范:
 *   - SPI Mode 0 (CPOL=0, CPHA=0, MSB First)
 *   - 主频: 2MHz (STM32 主机控制)
 *   - 帧长: 固定 32 字节
 *   
 * 握手机制 (Active Low):
 *   - ESP32 GPIO47 (输出): 空闲高电平, 就绪时拉低
 *   - STM32 PB0 (输入): 检测 GPIO47 的低电平触发
 *   - STM32 PA15 (CS输出): 软件控制, 高电平空闲, 低电平传输
 *   
 * 双向反馈:
 *   - ACK 字段: 0=无反馈, 1=ACK(上个包校验OK), 2=NACK(上个包校验失败)
 *   - 校验算法: data[0..27] 的累加和 (简单 uint8_t 溢出截断)
 *   
 * 注意: 两端必须完全一致，且必须强制 1 字节对齐
 */

#ifndef _PROTOCOL_H_
#define _PROTOCOL_H_

#include <stdint.h>

/* 强制 1 字节对齐 (关键！避免编译器自动填充导致不一致) */
#pragma pack(push, 1)

// ================= 协议常量定义 =================
#define PROTOCOL_HEAD   0xA5  // 帧头标记
#define PROTOCOL_TAIL   0x5A  // 帧尾标记 (= 0xA5 的位反)

#define PKT_TYPE_SENSOR 0x01  // STM32 发给 ESP32 的传感器数据 (温度、湿度、光照、GPS)
#define PKT_TYPE_CMD    0x02  // ESP32 发给 STM32 的控制指令 (WiFi状态、SD卡、指令ID)

/* ACK 反馈定义 */
#define ACK_NONE        0     // 无反馈 (第一帧发送时通常为此值)
#define ACK_SUCCESS     1     // ACK: 对方校验通过，上一帧接收成功
#define ACK_FAILURE     2     // NACK: 对方校验失败，请求重传

/* 帧长定义 */
#define SPI_PACKET_LEN  32    // 总帧长 (字节)
#define SPI_DATA_LEN    27    // 数据部分长度 (字节) = Header(1)+Type(1)+ACK(1)+Data(27)+Checksum(1)+Tail(1)=32

// ================= 1. 传感器数据载荷 (STM32 -> ESP32) =================
/**
 * 结构体说明:
 *   - STM32 定期采集温度、湿度、光照、GPS等传感器
 *   - 通过 Type=0x01 发送给 ESP32
 *   - 总长 28 字节 (填充到固定长度)
 */
typedef struct {
    uint8_t  temp;          // 温度 (℃, 0-100)
    uint8_t  humi;          // 湿度 (%, 0-100)
    uint16_t light_val;     // 光照 ADC 值 (0-65535)
    
    /* 状态标志位 (位域节省空间) */
    /* bit0: 人体检测, bit1: 震动, bit2: 霍尔, bit3-7: 保留 */
    uint8_t  sensor_flags;  
    
    float    gps_lat;       // GPS 纬度 (可能为0.0表示无信号)
    float    gps_lon;       // GPS 经度
    
    uint8_t  reserved[14];  // 预留填充，保证总长 = 27字节
} Payload_Sensor_t;

// ================= 2. 控制/状态载荷 (ESP32 -> STM32) =================
/**
 * 结构体说明:
 *   - ESP32 将 WiFi 连接状态、SD 卡状态、控制指令通过 Type=0x02 回复给 STM32
 *   - 总长 28 字节 (填充到固定长度)
 */
typedef struct {
    uint8_t  wifi_status;   // WiFi 状态: 0=断开连接, 1=已连接
    uint8_t  sd_status;     // SD 卡状态: 0=挂载失败, 1=正常挂载
    uint8_t  cmd_id;        // 接收到的控制指令 ID (例如: 1=报警, 2=开灯)
    uint32_t server_time;   // 网络时间戳 (从 NTP 服务器获取的 Unix 时间)
    
    uint8_t  reserved[20];  // 预留填充，保证总长 = 27字节
} Payload_Control_t;

// ================= 3. SPI 总包结构 (固定 32 字节) =================
/**
 * 32 字节帧结构 (单位: 字节):
 *   [0]     Header      = 0xA5
 *   [1]     Type        = 0x01 (Sensor) 或 0x02 (Control)
 *   [2]     ACK         = 0 (无) / 1 (ACK成功) / 2 (NACK失败) 
 *   [3..29] Data        = 27 字节载荷 (Sensor 或 Control)
 *   [30]    Checksum    = sum(data[0..26]) & 0xFF
 *   [31]    Tail        = 0x5A
 *
 * 双向流程:
 *   1. STM32 检测 PB0 低电平 (ESP32 就绪)
 *   2. STM32 拉低 CS (PA15), 发送帧 + 接收帧 (全双工)
 *   3. STM32 拉高 CS, 解析接收到的帧
 *   4. 若校验OK: 下一帧设 ACK=1; 否则设 ACK=2
 *   5. ESP32 在接收每个帧后的回调 post_trans_cb 中:
 *      - 校验接收到的帧
 *      - 填充本帧的 ACK 字段 (反映对上一帧的校验结果)
 *      - 拉高 GPIO47 恢复空闲
 */
typedef struct {
    uint8_t head;           // 帧头 = 0xA5
    uint8_t type;           // 包类型: 0x01(Sensor) 或 0x02(Control)
    
    /* 双向反馈字段
     * 含义: 接收方对上一个接收到的包的校验结果
     * 0 = 无反馈 (首帧)
     * 1 = ACK (校验通过)
     * 2 = NACK (校验失败)
     */
    uint8_t ack_status; 
    
    /* 27 字节数据部分: Sensor 或 Control 数据 */
    union {
        Payload_Sensor_t  sensor;  // 传感器数据 (Type=0x01)
        Payload_Control_t ctrl;    // 控制指令 (Type=0x02)
        uint8_t           raw[27]; // 原始字节 (用于校验和计算)
    } data;
    
    uint8_t checksum;       // 检验和 = sum(data.raw[0..26]) & 0xFF (累加和)
    uint8_t tail;           // 帧尾 = 0x5A
} SPI_Packet_t;

/* 静态检查: 确保结构体大小恰好为 32 字节 */
typedef struct { char check[sizeof(SPI_Packet_t) == 32 ? 1 : -1]; } _size_check_t;

#pragma pack(pop) // 恢复默认对齐

/* ================= 辅助函数声明 (两端共用) ================= */

/**
 * 计算校验和
 * @param packet: 指向 SPI_Packet_t 结构的指针
 * @return: 计算得到的校验和 (uint8_t)
 */
static inline uint8_t Protocol_CalcChecksum(const SPI_Packet_t *packet)
{
    uint8_t checksum = 0;
    for (int i = 0; i < SPI_DATA_LEN; i++)
    {
        checksum += packet->data.raw[i];
    }
    return checksum;
}

/**
 * 验证帧的完整性和校验和
 * @param packet: 指向 SPI_Packet_t 结构的指针
 * @return: 1 = 有效, 0 = 无效
 */
static inline uint8_t Protocol_ValidatePacket(const SPI_Packet_t *packet)
{
    /* 检查帧头和帧尾 */
    if (packet->head != PROTOCOL_HEAD || packet->tail != PROTOCOL_TAIL)
        return 0;
    
    /* 检查包类型 */
    if (packet->type != PKT_TYPE_SENSOR && packet->type != PKT_TYPE_CMD)
        return 0;
    
    /* 检查校验和 */
    uint8_t expected_checksum = Protocol_CalcChecksum(packet);
    if (packet->checksum != expected_checksum)
        return 0;
    
    return 1;
}

/**
 * 初始化帧 (填充必要字段)
 * @param packet: 指向 SPI_Packet_t 结构的指针
 * @param type: PKT_TYPE_SENSOR 或 PKT_TYPE_CMD
 */
static inline void Protocol_InitPacket(SPI_Packet_t *packet, uint8_t type)
{
    packet->head = PROTOCOL_HEAD;
    packet->type = type;
    packet->ack_status = ACK_NONE;
    packet->checksum = Protocol_CalcChecksum(packet);
    packet->tail = PROTOCOL_TAIL;
}

/**
 * 更新帧的校验和
 * @param packet: 指向 SPI_Packet_t 结构的指针
 */
static inline void Protocol_UpdateChecksum(SPI_Packet_t *packet)
{
    packet->checksum = Protocol_CalcChecksum(packet);
}

#endif
