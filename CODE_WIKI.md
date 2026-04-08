# STM32F407 嵌入式系统 Code Wiki

## 1. 项目概述

这是一个基于 STM32F407 微控制器的嵌入式系统项目，集成了多种传感器和通信功能，使用 FreeRTOS 进行任务管理。系统具有传感器数据采集、存储、显示和远程通信能力，支持 OTA 更新和时间同步功能。

### 主要功能
- 温湿度传感器（DHT11）数据采集
- 加速度传感器（ADXL345）数据采集
- 光照传感器（LDR）数据采集
- GPS 定位数据采集
- OLED 显示系统状态和传感器数据
- 外部 Flash 存储（W25Q128）
- FATFS 文件系统管理
- UART 通信（与 ESP32 通信）
- OTA 远程更新
- 时间同步（通过 ESP32 获取网络时间）
- 数据记录（CSV 格式）

## 2. 系统架构

### 硬件架构
- **主控芯片**：STM32F407VET6
- **传感器**：
  - DHT11（温湿度）
  - ADXL345（加速度）
  - LDR（光照）
  - ATGM336H（GPS）
  - 人体红外传感器
  - 霍尔传感器
- **通信接口**：
  - USART1（调试/命令输入）
  - USART3（GPS 模块）
  - USART6（ESP32 通信）
  - I2C1/I2C2（传感器通信）
  - SPI1/SPI2/SPI3（外部 Flash 通信）
- **存储**：
  - W25Q128 外部 Flash（16MB）
  - 24C02 EEPROM（2KB）
- **显示**：OLED 屏幕

### 软件架构
- **操作系统**：FreeRTOS
- **文件系统**：FATFS
- **通信协议**：
  - 自定义 UART 协议
  - YMODEM 协议（文件传输）
- **任务管理**：8 个核心任务
- **数据存储**：CSV 格式日志

## 3. 目录结构

```
├── Drivers/            # STM32 驱动库
│   ├── CMSIS/          # ARM CMSIS 库
│   └── STM32F4xx_HAL_Driver/  # STM32 HAL 驱动
├── HEX/                # 编译输出目录
├── Inc/                # 头文件目录
├── MDK-ARM/            # Keil MDK 项目文件
├── Middlewares/        # 中间件
│   ├── ST/             # ST 中间件
│   └── Third_Party/     # 第三方库（FreeRTOS, FatFS）
├── Src/                # 源代码目录
├── slave/              # 从机代码（ESP32 相关）
└── *.md                # 项目文档
```

### 核心文件说明

| 文件                | 功能描述                              | 位置                   |
|--------------------|-----------------------------------|------------------------|
| main.c             | 主程序入口，系统初始化                  | [Src/main.c](file:///workspace/Src/main.c) |
| freertos.c         | FreeRTOS 任务定义和实现                | [Src/freertos.c](file:///workspace/Src/freertos.c) |
| uart_comm.c        | UART 通信协议实现（与 ESP32 通信）      | [Src/uart_comm.c](file:///workspace/Src/uart_comm.c) |
| dht11.c            | DHT11 温湿度传感器驱动                | [Src/dht11.c](file:///workspace/Src/dht11.c) |
| adxl345.c          | ADXL345 加速度传感器驱动              | [Src/adxl345.c](file:///workspace/Src/adxl345.c) |
| ldr.c              | LDR 光照传感器驱动                    | [Src/ldr.c](file:///workspace/Src/ldr.c) |
| atgm336h.c         | ATGM336H GPS 模块驱动                | [Src/atgm336h.c](file:///workspace/Src/atgm336h.c) |
| oled_driver.c      | OLED 显示驱动                        | [Src/oled_driver.c](file:///workspace/Src/oled_driver.c) |
| w25qxx.c           | W25Q128 外部 Flash 驱动              | [Src/w25qxx.c](file:///workspace/Src/w25qxx.c) |
| fatfs.c            | FatFS 文件系统实现                    | [Src/fatfs.c](file:///workspace/Src/fatfs.c) |
| rtc.c              | RTC 实时时钟实现                      | [Src/rtc.c](file:///workspace/Src/rtc.c) |
| spi.c              | SPI 通信实现                         | [Src/spi.c](file:///workspace/Src/spi.c) |
| i2c.c              | I2C 通信实现                         | [Src/i2c.c](file:///workspace/Src/i2c.c) |
| usart.c            | USART 通信实现                       | [Src/usart.c](file:///workspace/Src/usart.c) |

## 4. 核心模块

### 4.1 任务系统

项目使用 FreeRTOS 创建了 8 个核心任务，负责不同的系统功能：

| 任务名称      | 优先级 | 功能描述                                    |
|-------------|--------|------------------------------------------|
| Task_OLED   | 正常   | OLED 显示、RTC 时间管理、命令处理              |
| Task_DHT    | 正常   | DHT11 温湿度传感器数据采集                    |
| Task_GPS    | 正常   | GPS 数据解析和处理                          |
| Task_ADXL   | 正常   | ADXL345 加速度传感器数据采集                  |
| Task_ldr    | 正常   | LDR 光照传感器数据采集                      |
| Task_Storage| 低     | 文件存储、OTA 更新处理                      |
| Task_set    | 低1    | 系统配置管理                                |
| Task_WIFI   | 低     | 与 ESP32 的 UART 通信                      |

### 4.2 通信系统

- **UART 通信**：实现了与 ESP32 的双向数据传输
- **协议实现**：
  - 自定义 32 字节数据包协议
  - YMODEM 文件传输协议
- **OTA 更新**：支持通过 ESP32 进行固件更新

### 4.3 传感器系统

- **DHT11**：温湿度传感器，每 8 秒采集一次数据
- **ADXL345**：加速度传感器，检测震动和姿态
- **LDR**：光照传感器，检测环境光强度
- **GPS**：定位模块，获取位置和速度信息
- **人体红外**：检测人体存在
- **霍尔传感器**：检测磁场变化

### 4.4 存储系统

- **FATFS**：实现了文件系统管理
- **日志记录**：将传感器数据记录到 CSV 文件
- **OTA 文件管理**：处理 OTA 更新文件的存储

### 4.5 时间管理

- **RTC**：实时时钟管理
- **时间同步**：通过 ESP32 获取网络时间
- **时间恢复**：从 EEPROM 恢复时间

## 5. 关键数据结构

### 5.1 时间信息结构

```c
typedef struct {
  uint16_t year;
  uint8_t month;
  uint8_t day;
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
} TimeInfo_t;
```

### 5.2 传感器数据结构

```c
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
```

### 5.3 系统配置结构

```c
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
```

### 5.4 UART 通信结构

```c
// UART 通信状态
typedef struct {
  UART_RX_State_t rx_state;
  uint8_t rx_buffer[UART_PACKET_SIZE];
  uint8_t rx_index;
  uint32_t last_rx_tick;
  UART_Packet_t tx_packet;
  UART_Packet_t rx_packet;
  ACK_Status_t last_ack_status;
  UART_Statistics_t stats;
} UART_CommState_t;

// 文件传输上下文
typedef struct {
  FileTransferState_t state;
  uint32_t file_size;
  uint16_t packet_size;
  uint16_t file_crc16;
  char file_name[32];
  uint32_t total_packets;
  uint32_t current_packet;
  uint32_t received_size;
  uint16_t calculated_crc16;
  uint32_t last_activity_time;
} FileTransferContext_t;
```

## 6. 关键函数

### 6.1 系统初始化函数

#### main()
- **功能**：主程序入口，系统初始化
- **参数**：无
- **返回值**：int
- **位置**：[Src/main.c](file:///workspace/Src/main.c#L95-L189)

#### MX_FREERTOS_Init()
- **功能**：FreeRTOS 初始化，创建任务和队列
- **参数**：无
- **返回值**：无
- **位置**：[Src/freertos.c](file:///workspace/Src/freertos.c#307-376)

### 6.2 任务函数

#### StartDefaultTask()
- **功能**：OLED 显示任务，处理命令和显示系统状态
- **参数**：void *argument
- **返回值**：无
- **位置**：[Src/freertos.c](file:///workspace/Src/freertos.c#385-662)

#### StartTask02()
- **功能**：DHT11 温湿度传感器数据采集任务
- **参数**：void *argument
- **返回值**：无
- **位置**：[Src/freertos.c](file:///workspace/Src/freertos.c#672-790)

#### StartTask03()
- **功能**：GPS 数据处理任务
- **参数**：void *argument
- **返回值**：无
- **位置**：[Src/freertos.c](file:///workspace/Src/freertos.c#800-914)

#### StartTask04()
- **功能**：ADXL345 加速度传感器数据采集任务
- **参数**：void *argument
- **返回值**：无
- **位置**：[Src/freertos.c](file:///workspace/Src/freertos.c#924-1015)

#### StartTask05()
- **功能**：LDR 光照传感器数据采集任务
- **参数**：void *argument
- **返回值**：无
- **位置**：[Src/freertos.c](file:///workspace/Src/freertos.c#1025-1080)

#### StartTask06()
- **功能**：存储任务，处理文件存储和 OTA 更新
- **参数**：void *argument
- **返回值**：无
- **位置**：[Src/freertos.c](file:///workspace/Src/freertos.c#1090-1513)

#### StartTask07()
- **功能**：系统配置管理任务
- **参数**：void *argument
- **返回值**：无
- **位置**：[Src/freertos.c](file:///workspace/Src/freertos.c#1523-1615)

#### StartTask08()
- **功能**：与 ESP32 的 UART 通信任务
- **参数**：void *argument
- **返回值**：无
- **位置**：[Src/freertos.c](file:///workspace/Src/freertos.c#1625-1677)

### 6.3 通信函数

#### UART_Comm_Init()
- **功能**：UART 通信初始化
- **参数**：无
- **返回值**：无
- **位置**：[Src/uart_comm.c](file:///workspace/Src/uart_comm.c#129-160)

#### UART_Comm_SendSensorData()
- **功能**：发送传感器数据到 ESP32
- **参数**：无
- **返回值**：HAL_StatusTypeDef
- **位置**：[Src/uart_comm.c](file:///workspace/Src/uart_comm.c#328-446)

#### UART_Comm_SendOTA_Request()
- **功能**：发送 OTA 更新请求到 ESP32
- **参数**：无
- **返回值**：HAL_StatusTypeDef
- **位置**：[Src/uart_comm.c](file:///workspace/Src/uart_comm.c#536-599)

#### UART_Comm_ProcessCommand()
- **功能**：处理接收到的命令
- **参数**：const UART_Packet_t* packet
- **返回值**：无
- **位置**：[Src/uart_comm.c](file:///workspace/Src/uart_comm.c#605-636)

### 6.4 传感器函数

#### DHT11_Read_Data()
- **功能**：读取 DHT11 温湿度数据
- **参数**：uint8_t *temp, uint8_t *humi
- **返回值**：uint8_t（错误码）
- **位置**：[Src/dht11.c]

#### ADXL345_Init()
- **功能**：初始化 ADXL345 加速度传感器
- **参数**：I2C_HandleTypeDef *hi2c
- **返回值**：uint8_t（错误码）
- **位置**：[Src/adxl345.c]

#### ADXL345_Read_XYZ()
- **功能**：读取 ADXL345 三轴加速度数据
- **参数**：I2C_HandleTypeDef *hi2c, ADXL345_Data_t *data
- **返回值**：HAL_StatusTypeDef
- **位置**：[Src/adxl345.c]

#### LDR_ReadRaw()
- **功能**：读取 LDR 原始值
- **参数**：无
- **返回值**：uint16_t
- **位置**：[Src/ldr.c]

#### ATGM336H_Process()
- **功能**：处理 GPS 数据
- **参数**：无
- **返回值**：无
- **位置**：[Src/atgm336h.c]

### 6.5 存储函数

#### W25QXX_Init()
- **功能**：初始化 W25Q128 外部 Flash
- **参数**：无
- **返回值**：无
- **位置**：[Src/w25qxx.c]

#### Config_LoadFromEEPROM()
- **功能**：从 EEPROM 加载配置
- **参数**：无
- **返回值**：无
- **位置**：[Src/freertos.c](file:///workspace/Src/freertos.c#1683-1694)

#### Config_SaveToEEPROM()
- **功能**：保存配置到 EEPROM
- **参数**：无
- **返回值**：无
- **位置**：[Src/freertos.c]

## 7. 任务管理

### 7.1 任务创建和优先级

| 任务名称      | 任务句柄         | 优先级     | 堆栈大小   |
|-------------|----------------|-----------|-----------|
| Task_OLED   | Task_OLEDHandle | osPriorityNormal | 256 * 4 |
| Task_DHT    | Task_DHTHandle  | osPriorityNormal | 256 * 4 |
| Task_GPS    | Task_GPSHandle  | osPriorityNormal | 256 * 4 |
| Task_ADXL   | Task_ADXLHandle | osPriorityNormal | 256 * 4 |
| Task_ldr    | Task_ldrHandle  | osPriorityNormal | 256 * 4 |
| Task_Storage| Task_StorageHandle | osPriorityLow | 1024 * 4 |
| Task_set    | Task_setHandle  | osPriorityLow1 | 256 * 4 |
| Task_WIFI   | Task_WIFIHandle | osPriorityLow | 256 * 4 |

### 7.2 任务间通信

- **消息队列**：
  - sensorQueueHandle：传感器数据队列
  - csvDataQueueHandle：CSV 日志数据队列
  - myQueue01Handle：LDR 数据队列
- **事件标志**：
  - oledEventHandle：OLED 更新事件
- **互斥量**：
  - myMutexW25Q128Handle：W25Q128 访问互斥量
  - myMutextransmitHandle：传输互斥量

## 8. 通信协议

### 8.1 自定义 UART 协议

- **数据包大小**：32 字节
- **帧格式**：
  - 帧头：0xAA
  - 类型：1 字节
  - ACK 状态：1 字节
  - 数据：27 字节
  - 校验和：1 字节
  - 帧尾：0x55

- **数据包类型**：
  - PKT_TYPE_SENSOR：传感器数据
  - PKT_TYPE_CMD：控制命令
  - PKT_TYPE_FILE_HANDSHAKE：文件传输握手
  - PKT_TYPE_FILE_DATA：文件传输数据
  - PKT_TYPE_FILE_END：文件传输结束
  - PKT_TYPE_FILE_ACK：文件传输确认

### 8.2 YMODEM 协议

- **用途**：文件传输
- **支持包大小**：128 字节和 1024 字节
- **错误处理**：CRC16 校验

## 9. 传感器系统

### 9.1 传感器配置

| 传感器     | 使能配置       | 采集间隔  | 数据存储 |
|-----------|---------------|----------|----------|
| DHT11     | sensor_dht    | 8 秒     | CSV 文件 |
| ADXL345   | sensor_adxl   | 8 秒     | CSV 文件 |
| LDR       | sensor_ldr    | 8 秒     | CSV 文件 |
| GPS       | sensor_gps    | 8 秒     | CSV 文件 |

### 9.2 传感器数据处理

- **DHT11**：读取温湿度数据，应用温度和湿度补偿
- **ADXL345**：读取三轴加速度数据，检测震动
- **LDR**：读取光照强度，用于环境光检测
- **GPS**：解析 NMEA 协议，获取位置和速度信息
- **人体红外**：检测人体存在
- **霍尔传感器**：检测磁场变化

## 10. 存储系统

### 10.1 文件系统

- **文件系统**：FATFS
- **存储设备**：W25Q128 外部 Flash
- **目录结构**：
  - /LOG：存储传感器日志
  - /OTA：存储 OTA 更新文件

### 10.2 日志记录

- **文件名**：SENSALL.CSV
- **格式**：CSV
- **字段**：Serial, DateTime, Temp, Humi, LDR, ADXL_X, ADXL_Y, ADXL_Z, GPS_Lat, GPS_Lon
- **记录间隔**：10 秒

### 10.3 OTA 更新

- **文件存储**：/OTA 目录
- **传输协议**：自定义 UART 协议
- **校验**：CRC16

## 11. 运行方式

### 11.1 系统启动流程

1. **硬件初始化**：HAL_Init()
2. **系统时钟配置**：SystemClock_Config()
3. **外设初始化**：GPIO, DMA, I2C, SPI, USART 等
4. **外部 Flash 初始化**：W25QXX_Init()
5. **UART 通信初始化**：UART_Comm_Init()
6. **FreeRTOS 初始化**：osKernelInitialize()
7. **任务创建**：MX_FREERTOS_Init()
8. **启动调度器**：osKernelStart()

### 11.2 正常运行

- **传感器数据采集**：各传感器任务定期采集数据
- **数据存储**：存储任务定期将数据写入 CSV 文件
- **显示更新**：OLED 任务每 1 秒刷新一次显示
- **通信**：与 ESP32 定期通信，发送传感器数据，接收控制命令
- **时间同步**：每 30 秒请求 ESP32 同步网络时间
- **配置管理**：定期保存配置到 EEPROM

### 11.3 OTA 更新流程

1. **发送 OTA 请求**：通过 USART1 发送 "OTA" 命令
2. **握手**：与 ESP32 进行文件传输握手
3. **数据传输**：接收文件数据并写入 Flash
4. **验证**：验证文件大小和 CRC16
5. **完成**：关闭文件，更新状态

## 12. 构建流程

### 12.1 开发环境

- **IDE**：Keil MDK-ARM
- **编译器**：ARM Compiler 6
- **调试器**：ST-Link

### 12.2 构建配置

- **内存布局**：
  - 代码区：0x08000000 - 0x0807FFFF (512KB)
  - 数据区：0x20000000 - 0x2001FFFF (128KB)

- **编译选项**：
  - 优化级别：Level 3
  - 警告级别：All

### 12.3 编译输出

- **HEX 文件**：HEX/CUBEMXBSHE.hex
- **BIN 文件**：通过 post-build 命令生成
- **调试信息**：包含在 .axf 文件中

## 13. 依赖关系

### 13.1 主系统依赖

| 模块       | 依赖项                                |
|-----------|--------------------------------------|
| main.c    | cmsis_os.h, 各外设驱动, uart_comm.h    |
| freertos.c| FreeRTOS.h, task.h, 各传感器驱动       |
| uart_comm.c| usart.h, 各传感器驱动, fatfs.h        |

### 13.2 任务间依赖

| 任务名称      | 依赖任务          | 依赖方式      |
|-------------|------------------|--------------|
| Task_OLED   | 所有传感器任务    | 消息队列      |
| Task_Storage| 所有传感器任务    | 消息队列      |
| Task_WIFI   | Task_Storage     | OTA 标志位    |

### 13.3 通信依赖

| 模块       | 依赖项                  |
|-----------|------------------------|
| uart_comm.c| usart.h, protocol.h     |
| protocol.h| 无                      |

### 13.4 存储依赖

| 模块       | 依赖项                  |
|-----------|------------------------|
| fatfs.c   | ff.h, user_diskio.h     |
| w25qxx.c  | spi.h                  |
| user_diskio.c| diskio.h            |

### 13.5 传感器依赖

| 模块       | 依赖项                  |
|-----------|------------------------|
| dht11.c   | gpio.h                 |
| adxl345.c | i2c.h                  |
| ldr.c     | adc.h                  |
| atgm336h.c| usart.h                |

## 14. 总结与亮点

### 14.1 系统特点

1. **模块化设计**：清晰的任务划分和功能模块
2. **实时操作系统**：使用 FreeRTOS 实现任务调度
3. **多协议支持**：自定义协议和 YMODEM 协议
4. **数据存储**：FATFS 文件系统和 CSV 日志
5. **OTA 更新**：支持远程固件更新
6. **时间同步**：通过 ESP32 获取网络时间
7. **传感器集成**：多种传感器的数据采集和处理
8. **错误处理**：完善的错误检测和处理机制

### 14.2 技术亮点

1. **任务调度**：合理的任务优先级和调度策略
2. **通信协议**：自定义高效的 UART 通信协议
3. **数据存储**：使用 FATFS 实现文件系统管理
4. **时间管理**：RTC 时间同步和恢复机制
5. **传感器数据处理**：多传感器数据融合和处理
6. **OTA 更新**：安全可靠的远程更新机制
7. **低功耗设计**：OLED 屏幕自动开关控制
8. **系统稳定性**：完善的错误检测和恢复机制

### 14.3 应用场景

- **环境监测**：温湿度、光照、震动监测
- **位置追踪**：GPS 定位和轨迹记录
- **远程监控**：通过 ESP32 实现远程数据传输
- **智能控制**：基于传感器数据的智能控制
- **数据采集**：长期数据采集和分析

## 15. 附录

### 15.1 配置参数

| 配置项                | 默认值 | 说明                          |
|----------------------|--------|-------------------------------|
| screen_brightness    | 100    | OLED 亮度（0-255）            |
| screen_off_time      | 60     | 屏幕自动关闭时间（秒）        |
| screen_blink_mode    | 0      | 屏幕闪烁模式（0=关闭，1=开启）| 
| sensor_dht           | 1      | DHT11 传感器使能              |
| sensor_adxl          | 1      | ADXL345 传感器使能            |
| sensor_ldr           | 1      | LDR 传感器使能                |
| sensor_gps           | 1      | GPS 传感器使能                |
| temp_compensation    | 0      | 温度补偿（0.1°C 单位）        |
| humi_compensation    | 0      | 湿度补偿（0.1% 单位）         |
| sample_interval      | 10     | 采样间隔（秒）                |

### 15.2 命令说明

| 命令    | 功能                      |
|--------|---------------------------|
| OTA    | 启动 OTA 更新             |
| bin    | 启动 OTA 更新             |
| 1-9    | 测试命令，发送反馈         |
| sync   | 同步时间                  |

### 15.3 错误码

| 错误码 | 说明                      |
|--------|---------------------------|
| 0      | 成功                      |
| 1      | DHT11 读取错误            |
| 2      | ADXL345 初始化失败        |
| 3      | GPS 无信号                |
| 4      | 文件系统初始化失败        |
| 5      | OTA 更新失败              |

### 15.4 系统限制

- **内存限制**：RAM 大小 128KB，需要合理分配
- **存储限制**：外部 Flash 16MB，需注意文件大小
- **通信限制**：UART 波特率最高 921600
- **传感器限制**：DHT11 采样间隔至少 2 秒
- **GPS 限制**：需要户外开阔环境才能定位

## 16. 开发指南

### 16.1 环境搭建

1. **安装 Keil MDK-ARM**
2. **安装 STM32F4 系列支持包**
3. **克隆项目代码**
4. **打开 MDK-ARM/CUBEMXBSHE/CUBEMXBSHE.uvprojx**
5. **编译项目**

### 16.2 调试方法

1. **使用 ST-Link 调试器**
2. **串口调试**：USART1（波特率 115200）
3. **OLED 显示**：实时显示系统状态
4. **日志文件**：/LOG/SENSALL.CSV

### 16.3 扩展建议

1. **添加更多传感器**：如气压传感器、气体传感器等
2. **增加无线通信**：如 LoRa、NB-IoT 等
3. **优化功耗**：添加低功耗模式
4. **增强安全**：添加加密功能
5. **完善 OTA**：支持固件验证和回滚

### 16.4 维护注意事项

1. **定期备份**：定期备份 EEPROM 配置和日志文件
2. **检查传感器**：定期校准传感器
3. **更新固件**：及时更新 ESP32 和 STM32 固件
4. **监控存储**：定期检查 Flash 存储状态
5. **电源管理**：确保稳定的电源供应

---

**文档版本**：1.0
**最后更新**：2026-04-08
**适用项目**：STM32F407 嵌入式系统
