# SPI双芯片通讯 - 快速开始指南

## 5分钟快速检查清单

### 硬件连接验证
```
STM32F407                      ESP32-S3
├─ PA15 (CS)      ────────────> GPIO41 (CS)
├─ PB0 (输入)     <──────────── GPIO47 (握手)
├─ PC10 (SCK)     ────────────> GPIO42 (SCK)
├─ PC11 (MISO)    <──────────── GPIO21 (MISO)
└─ PC12 (MOSI)    ────────────> GPIO14 (MOSI)
└─ GND            ────────────> GND
```

### 编译与烧写

**STM32侧**:
```bash
# 使用Keil uVision或CubeIDE
# 1. 打开项目
# 2. Build → Rebuild
# 3. 连接STLink，Flash Download
# 4. 打开串口 (COM*, 115200, 8N1)
```

**ESP32侧**:
```bash
# 使用 Arduino IDE 或 ESP-IDF
idf.py -p COM3 flash monitor
# 或 Arduino IDE: 选择板 ESP32-S3, 编译并上传
```

### 启动后预期日志

**STM32 UART1** (115200):
```
[Task_WIFI] Initialized, waiting for handshake signal on PB0...
[Task_WIFI] RX OK: Type=0x02, ACK=1, ...
```

**ESP32 Serial** (115200):
```
[ESP32-SPI] SPI Slave initialized
[RX] Sensor: Temp=25, Humi=60, Light=512, ACK=0
```

## 通讯协议速查

### 帧结构 (32字节)
```
[0]     Header    = 0xA5
[1]     Type      = 0x01 (传感器) 或 0x02 (控制)
[2]     ACK       = 0 (无) / 1 (成功) / 2 (失败)
[3..30] Data      = 28字节载荷
[31]    Checksum  = 累加和
[31]    Tail      = 0x5A
```

### 握手信号 (Active Low)
- **空闲**: GPIO47=高, PB0=高
- **就绪**: GPIO47=低 → STM32检测 → PA15(CS)=低 → SPI交换
- **完成**: SPI交换后 → GPIO47=高 → PA15(CS)=高

## 关键宏定义 (protocol.h)

```c
#define PROTOCOL_HEAD       0xA5      // 帧头
#define PROTOCOL_TAIL       0x5A      // 帧尾
#define PKT_TYPE_SENSOR     0x01      // 传感器数据
#define PKT_TYPE_CMD        0x02      // 控制指令
#define ACK_NONE            0         // 无反馈
#define ACK_SUCCESS         1         // 成功
#define ACK_FAILURE         2         // 失败
#define SPI_PACKET_LEN      32        // 帧长
```

## 常用函数 (protocol.h)

```c
/* 校验和计算 */
uint8_t checksum = Protocol_CalcChecksum(&packet);

/* 帧有效性验证 */
if (Protocol_ValidatePacket(&packet)) { /* OK */ }

/* 初始化新帧 */
Protocol_InitPacket(&packet, PKT_TYPE_SENSOR);

/* 更新校验和 */
Protocol_UpdateChecksum(&packet);
```

## STM32 Task_WIFI 流程

```c
/* freertos.c - StartTask08 */
for(;;)
{
    if (HAL_GPIO_ReadPin(ESP_READY_GPIO_Port, ESP_READY_Pin) == GPIO_PIN_RESET)
    {
        // 1. PB0低电平 → ESP32准备好
        HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_RESET);
        
        // 2. 全双工SPI交换
        HAL_SPI_TransmitReceive(&hspi3, (uint8_t *)&tx_buf, 
                                (uint8_t *)&rx_buf, 32, 100);
        
        // 3. 拉高CS完成传输
        HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
        
        // 4. 验证接收数据 & 更新ACK
        if (Protocol_ValidatePacket(&rx_buf))
            last_ack_status = ACK_SUCCESS;
        else
            last_ack_status = ACK_FAILURE;
        
        // 5. 为下一帧填充ACK字段
        tx_buf.ack_status = last_ack_status;
        Protocol_UpdateChecksum(&tx_buf);
    }
    
    osDelay(10);  // 轮询周期10ms
}
```

## ESP32 slave.ino 流程

```cpp
/* 握手就绪回调 (传输前) */
void spi_slave_post_setup_cb(spi_slave_handle_t handle)
{
    gpio_set_level(SPI_HANDSHAKE_GPIO, 0);  // 拉低GPIO47通知STM32
}

/* 传输完成回调 */
void spi_slave_post_trans_cb(spi_slave_handle_t handle)
{
    // 1. 校验接收数据
    memcpy(&rx_packet, current_rx_buf, sizeof(SPI_Packet_t));
    if (Protocol_ValidatePacket(&rx_packet))
        last_rx_ack_status = ACK_SUCCESS;
    else
        last_rx_ack_status = ACK_FAILURE;
    
    // 2. 填充下一帧的ACK字段
    tx_packet.ack_status = last_rx_ack_status;
    Protocol_UpdateChecksum(&tx_packet);
    memcpy(current_tx_buf, &tx_packet, sizeof(SPI_Packet_t));
    
    // 3. 切换双缓冲
    current_rx_buf = (current_rx_buf == spi_rx_buf1) ? spi_rx_buf2 : spi_rx_buf1;
    current_tx_buf = (current_tx_buf == spi_tx_buf1) ? spi_tx_buf2 : spi_tx_buf1;
    
    // 4. 拉高GPIO47恢复空闲
    gpio_set_level(SPI_HANDSHAKE_GPIO, 1);
}
```

## 故障排除速查表

| 现象 | 原因 | 解决方法 |
|------|------|---------|
| PB0始终为高 | GPIO47未拉低 | 检查ESP32 GPIO初始化、连接 |
| SPI超时 | 时钟过快 | 改为 SPI_BAUDRATEPRESCALER_16 |
| 校验失败 | 字节对齐问题 | 确保两端都有 #pragma pack(1) |
| CS无反应 | 轮询或任务优先级 | 检查Task_WIFI是否运行 |
| ESP32无日志 | 串口未连接 | 检查USB→UART驱动 |

## 性能目标

- **帧率**: ≈ 100 fps (10ms轮询)
- **吞吐量**: ≈ 10.3 KB/s (单向)
- **延迟**: 握手到完成 ≈ 200µs
- **可靠性**: ACK成功率 > 99.9%
- **稳定性**: 24小时无错误传输

## 文件位置速查

```
d:/desktop/CUBEMXBSHE1/
├─ Inc/
│  └─ protocol.h                 (共用协议定义)
├─ Src/
│  ├─ freertos.c                 (STM32主任务)
│  ├─ spi.c                       (SPI配置, 已改2.6MHz)
│  └─ gpio.c                      (GPIO配置)
├─ slave/
│  └─ slave.ino                   (ESP32从机程序)
├─ SPI_INTEGRATION_GUIDE.md       (完整集成指南)
└─ QUICK_START.md                 (本文件)
```

## 下一步

1. ✅ 硬件连接检查
2. ✅ STM32 & ESP32编译烧写
3. ✅ 查看串口日志验证通讯
4. 📖 参考 SPI_INTEGRATION_GUIDE.md 进行详细调试
5. 🔧 根据需要修改传感器数据和控制指令

---

**版本**: 1.0 | **更新**: 2026-02-06
