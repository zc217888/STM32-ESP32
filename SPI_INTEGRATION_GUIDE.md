# SPI双芯片全双工通讯 - 集成测试指南

## 系统概览

本文档为STM32F407与ESP32-S3的SPI全双工通讯系统提供集成测试、调试和验证步骤。

### 关键特性
- ✅ **全双工通讯**: 单次HAL_SPI_TransmitReceive完成32字节发送+接收
- ✅ **硬件握手流控**: Active Low机制，GPIO47(ESP32)↔PB0(STM32)
- ✅ **双向ACK反馈**: 校验通过/失败状态互相反馈
- ✅ **DMA支持**: ESP32双缓冲Ping-Pong，高效数据传输
- ✅ **校验机制**: 简单累加和 + Header/Tail验证

---

## 硬件接线检查清单

### STM32F407侧
```
STM32F407 (Master)
├─ PA15(CS)        → ESP32 GPIO41(CS)          [推挽输出, Pull-up, 初始高]
├─ PB0(Handshake)  ← ESP32 GPIO47(Handshake)   [输入, Pull-up, Active Low]
├─ PC10(SCK)       → ESP32 GPIO42(SCK)         [SPI3, 2.6MHz]
├─ PC11(MISO)      ← ESP32 GPIO21(MISO)        [SPI3]
└─ PC12(MOSI)      → ESP32 GPIO14(MOSI)        [SPI3]
```

### ESP32-S3侧
```
ESP32-S3 (Slave)
├─ GPIO41(CS)      ← STM32 PA15(CS)
├─ GPIO47(HS)      → STM32 PB0(Handshake)      [推挽输出, 初始高]
├─ GPIO42(SCK)     ← STM32 PC10(SCK)
├─ GPIO21(MISO)    → STM32 PC11(MISO)
└─ GPIO14(MOSI)    ← STM32 PC12(MOSI)
```

⚠️ **检查事项**:
- [ ] 所有SPI信号线无反向或交叉
- [ ] 握手信号(PB0↔GPIO47)正确连接
- [ ] CS信号(PA15↔GPIO41)正确连接
- [ ] GND 已连接 (共地)
- [ ] 无悬空或浮动引脚

---

## 编译与烧写

### STM32侧

1. **打开项目**: 使用Keil uVision或CubeIDE打开CUBEMXBSHE.uvprojx
2. **确保包含protocol.h**: freertos.c已包含 `#include "protocol.h"`
3. **编译**: Build → Rebuild
4. **烧写**: 连接STLink → Flash Download
5. **验证**: 打开串口调试工具，查看Task_WIFI初始化日志

```
[Task_WIFI] Initialized, waiting for handshake signal on PB0...
```

### ESP32侧

1. **环境配置**:
   ```bash
   # 安装ESP-IDF (如未安装)
   git clone https://github.com/espressif/esp-idf.git
   cd esp-idf
   ./install.sh
   . ./export.sh
   ```

2. **编译**:
   ```bash
   idf.py build
   ```

3. **烧写** (USB转串口连接ESP32):
   ```bash
   idf.py -p COM3 flash monitor  # Windows
   # 或
   idf.py -p /dev/ttyUSB0 flash monitor  # Linux
   ```

4. **验证**: 查看串口输出
   ```
   ========================================
   ESP32-S3 SPI Slave Initialization
   ========================================
   [ESP32-SPI] SPI Slave initialized
     MOSI: GPIO14, MISO: GPIO21
     SCK: GPIO42, CS: GPIO41
     Handshake: GPIO47 (Active Low)
   [Setup] Complete, starting communication task...
   ```

---

## 分步调试流程

### 阶段1: 硬件握手验证

#### 目标
验证GPIO47(ESP32)能正确拉低并被STM32 PB0检测到

#### 测试步骤

1. **使用示波器观察波形**:
   - 探针1: STM32 PB0 (握手输入)
   - 探针2: ESP32 GPIO47 (握手输出)
   - 探针3: PA15(CS) (可选)

2. **预期波形**:
   ```
   GPIO47 (ESP32):  ___    ___    ___
                   |   |  |   |  |   |
                   |___|  |___|  |___|
                    ↑      ↑      ↑
                   拉低   拉高   (重复)
   
   PB0 (STM32):     ___    ___    ___
                   |   |  |   |  |   |
                   |___|  |___|  |___|
                    (同步跟随 GPIO47)
   
   PA15(CS):        _         _         _
                   |_________|_________|_
                   (跟随 PB0 下降沿)
   ```

3. **故障排除**:
   - PB0不变低 → 检查GPIO47输出、连接、上拉电阻
   - PA15不响应 → STM32代码未运行或任务优先级问题
   - 波形抖动 → 可能有噪声，增加滤波或检查连接

### 阶段2: SPI数据同步验证

#### 目标
验证SPI全双工交换能正常完成，数据同步

#### 测试步骤

1. **启用STM32日志** (freertos.c):
   ```c
   /* 取消注释以启用详细日志 */
   char log_msg[150];
   sprintf(log_msg, "[Task_WIFI] RX OK: Type=0x%02X, ACK=%d, Temp=%d, Humi=%d\r\n",
       rx_buf.type, rx_buf.ack_status, rx_buf.data.sensor.temp, rx_buf.data.sensor.humi);
   HAL_UART_Transmit(&huart1, (uint8_t*)log_msg, strlen(log_msg), 50);
   ```

2. **启用ESP32日志** (slave.ino):
   ```c
   /* 已在主循环中启用 */
   if (rx_packet.type == PKT_TYPE_SENSOR)
   {
       printf("[RX] Sensor: Temp=%d, Humi=%d, Light=%d, ACK=%d\n",
              rx_packet.data.sensor.temp,
              rx_packet.data.sensor.humi,
              rx_packet.data.sensor.light_val,
              rx_packet.ack_status);
   }
   ```

3. **使用逻辑分析仪观察SPI总线**:
   - MOSI (PC12 → GPIO14): 应看到32字节数据
   - MISO (PC11 ← GPIO21): 应看到32字节回复
   - SCK (PC10 ← GPIO42): 256个时钟脉冲 (32字节×8)
   - CS (PA15 ↔ GPIO41): 应与握手同步

4. **预期结果**:
   ```
   [STM32 UART1]:
   [Task_WIFI] RX OK: Type=0x02, ACK=1, ...
   
   [ESP32 Serial]:
   [RX] Sensor: Temp=25, Humi=60, Light=512, ACK=0
   ```

### 阶段3: 校验与ACK机制验证

#### 目标
验证双向校验和ACK反馈正常工作

#### 测试步骤

1. **正常情况下的ACK流程**:
   ```
   Frame N:    STM32 → ESP32 (ACK=0 for first frame)
               ↓ (校验成功)
               ESP32 → STM32 (Frame N+1 with ACK=1)
   
   Frame N+1:  STM32收到ACK=1，校验成功
               ↓
               STM32 → ESP32 (Frame N+2 with ACK=1)
               ↓
               ESP32 → STM32 (Frame N+3 with ACK=1)
   ```

2. **测试故意破坏校验**:
   - 在STM32 freertos.c中修改tx_buf的数据（不更新checksum）
   - 观察ESP32是否返回 ACK=2
   - 在下一帧观察STM32是否检测到 ACK=2

3. **测试帧头/尾验证**:
   - 修改protocol.h中PROTOCOL_HEAD或PROTOCOL_TAIL的值
   - 验证两端都正确检查

### 阶段4: 完整端到端集成测试

#### 测试场景1: 连续传感器数据上传

```c
/* STM32 freertos.c 中添加 */
static uint32_t frame_count = 0;

/* 在 StartTask08 中定期更新传感器数据 */
if (++frame_count % 10 == 0)  /* 每100ms更新一次 */
{
    /* 读取DHT11温度湿度 */
    uint8_t temp = 25 + (frame_count % 5);  /* 模拟变化 */
    uint8_t humi = 60 - (frame_count % 10);
    
    tx_buf.data.sensor.temp = temp;
    tx_buf.data.sensor.humi = humi;
    tx_buf.data.sensor.light_val = 1024;
}
```

**预期结果**:
- ESP32每秒接收约10帧数据
- ACK值在帧之间正确传递
- 无数据丢失或错误

#### 测试场景2: 握手信号可靠性

```c
/* STM32 freertos.c - 监控握手失败 */
if (handshake_fail_count >= 5)
{
    /* 设置报警或自动重启 */
    char alert_msg[100];
    sprintf(alert_msg, "[Task_WIFI] CRITICAL: Handshake failed 5 times\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)alert_msg, strlen(alert_msg), 50);
    /* 可选: HAL_NVIC_SystemReset(); */
}
```

**测试方法**:
- 断开GPIO47连接 → 观察STM32握手失败计数增加
- 重新连接 → 握手恢复，计数清零

#### 测试场景3: 长时间稳定性测试

1. **运行时间**: 至少1小时连续通讯
2. **监控指标**:
   - 帧数计数: `frame_count` 应持续递增
   - ACK错误率: 应 < 0.1%
   - 握手失败率: 应 = 0
   - 内存泄漏: 堆使用量应稳定

3. **测试脚本** (Python):
   ```python
   import serial
   import time
   
   ser = serial.Serial('COM1', 115200, timeout=1)
   frame_count = 0
   error_count = 0
   
   start_time = time.time()
   test_duration = 3600  # 1 hour
   
   while (time.time() - start_time) < test_duration:
       line = ser.readline().decode('utf-8', errors='ignore')
       
       if '[Task_WIFI] RX OK' in line:
           frame_count += 1
       elif 'FAILED' in line or 'Timeout' in line:
           error_count += 1
       
       if frame_count % 100 == 0:
           elapsed = time.time() - start_time
           fps = frame_count / elapsed
           error_rate = (error_count / frame_count * 100) if frame_count > 0 else 0
           print(f"[{int(elapsed)}s] Frames: {frame_count}, FPS: {fps:.1f}, Errors: {error_rate:.2f}%")
   
   print(f"\nTest Complete:")
   print(f"  Total Frames: {frame_count}")
   print(f"  Total Errors: {error_count}")
   print(f"  Error Rate: {(error_count/frame_count*100):.2f}%")
   ```

---

## 常见问题排查

### Q1: STM32无法检测握手信号 (PB0始终为高)

**原因**:
1. ESP32 GPIO47未正确初始化为输出
2. GPIO47初始化为输入而非输出
3. 连接故障或断开

**排查步骤**:
```c
/* ESP32 slave.ino 中验证 */
gpio_config_t handshake_conf = {
    .pin_bit_mask = (1ULL << SPI_HANDSHAKE_GPIO),  // GPIO47
    .mode = GPIO_MODE_OUTPUT,  // ✓ 必须是输出
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
};
gpio_config(&handshake_conf);
gpio_set_level(SPI_HANDSHAKE_GPIO, 1);  // 初始高电平

/* 手动测试 */
gpio_set_level(SPI_HANDSHAKE_GPIO, 0);  // 应拉低
vTaskDelay(100 / portTICK_PERIOD_MS);
gpio_set_level(SPI_HANDSHAKE_GPIO, 1);  // 应拉高
```

### Q2: SPI数据交换超时

**原因**:
1. 时钟频率太高，ESP32无法跟上
2. CS信号时序不正确
3. STM32 SPI初始化错误

**排查步骤**:
```c
/* STM32 spi.c - 检查时钟配置 */
hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;  // ✓ 应为16
// 实际频率 = 42MHz / 16 = 2.625MHz

/* 增加超时时间 (freertos.c) */
HAL_SPI_TransmitReceive(&hspi3, ..., 500);  // 从100ms改为500ms
```

### Q3: 校验和不匹配

**原因**:
1. 字节对齐问题 (#pragma pack 不一致)
2. 校验算法不匹配
3. 数据在传输中被修改

**排查步骤**:
```c
/* 两端都验证 */
/* protocol.h 中 */
typedef struct { char check[sizeof(SPI_Packet_t) == 32 ? 1 : -1]; } _size_check_t;

/* freertos.c 中添加调试 */
for (int i = 0; i < 28; i++) {
    printf("  [%d] = 0x%02X\r\n", i, tx_buf.data.raw[i]);
}
uint8_t calc_cs = Protocol_CalcChecksum(&tx_buf);
printf("  Checksum: expected=0x%02X, calculated=0x%02X\r\n", 
       tx_buf.checksum, calc_cs);
```

### Q4: ESP32 SPI从机无响应

**原因**:
1. SPI 总线未正确初始化
2. DMA 缓冲区对齐错误
3. ESP-IDF 版本不兼容

**排查步骤**:
```c
/* slave.ino 验证初始化 */
printf("SPI Bus: %d\n", SPI2_HOST);  // 应为 SPI2_HOST
printf("MOSI: GPIO%d, MISO: GPIO%d\n", SPI_SLAVE_MOSI_GPIO, SPI_SLAVE_MISO_GPIO);

/* 检查 DMA 对齐 */
printf("RX Buf1 addr: 0x%X (mod 4 = %d)\n", (uint32_t)spi_rx_buf1, (uint32_t)spi_rx_buf1 % 4);
// 应为 0 (4字节对齐)
```

---

## 性能指标

### 预期参数

| 指标 | 值 |
|------|-----|
| SPI 时钟频率 | 2.625 MHz |
| 单帧传输时间 | 32字节 × 8bit / 2.625MHz ≈ 97µs |
| 握手延迟 | PB0→CS→SPI完成 ≈ 150-200µs |
| 吞吐量 | 单向 ≈ 10.3 KB/s |
| 帧率 (10ms轮询) | ≈ 100 帧/秒 (最多) |
| ACK 准确率 | > 99.9% |

### 测试结果记录

```
日期: ____________________
编译版本: STM32____ | ESP32____

握手测试:
  [ ] GPIO47 能正确拉低
  [ ] PB0 能检测信号
  [ ] PA15(CS) 响应正确

数据交换测试:
  [ ] 32字节正确传输
  [ ] MOSI 数据正确
  [ ] MISO 数据正确
  [ ] 无数据丢失

校验测试:
  [ ] Checksum 正确计算
  [ ] Header/Tail 验证
  [ ] ACK 值正确反馈

长期稳定性 (运行时间):
  [ ] 1小时 ✓ / ✗
  [ ] 8小时 ✓ / ✗
  [ ] 24小时 ✓ / ✗
  
错误率: _____% (目标 < 0.1%)
```

---

## 优化建议

### 1. 降低轮询延迟 (提高响应速度)

```c
/* freertos.c 中 StartTask08 */
osDelay(10);  // 改为 5ms
// 提高帧率从 100 fps 到 200 fps
```

### 2. 启用 SPI DMA (STM32侧)

```c
/* spi.c 中添加 DMA 配置 */
// 目前使用轮询模式，可改为中断+DMA加速
```

### 3. 实现重传机制

```c
/* freertos.c 中 */
if (last_ack_status == ACK_FAILURE)
{
    /* 重试发送前一帧 */
    retry_count++;
    if (retry_count >= 3)
    {
        /* 放弃此帧，继续下一帧 */
        retry_count = 0;
    }
}
```

### 4. 数据压缩

对于时间戳或冗余数据可考虑压缩，以增加有效负载。

---

## 参考资源

- [STM32F4 HAL SPI 文档](https://www.st.com/content/dam/en/en/web/common/resources/firmware/stm32cubef4_user_manual.pdf)
- [ESP32-S3 SPI从机驱动](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/peripherals/spi_master_slave.html)
- [SPI通讯协议标准](https://en.wikipedia.org/wiki/Serial_Peripheral_Interface)

---

**文档版本**: 1.0  
**最后更新**: 2026-02-06  
**联系方式**: [项目维护者]
