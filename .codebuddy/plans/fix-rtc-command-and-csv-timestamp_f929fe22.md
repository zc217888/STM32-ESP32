---
name: fix-rtc-command-and-csv-timestamp
overview: 修复两个问题:1)串口命令超时时间过短导致长命令被截断;2)CSV文件的时间列使用HAL_GetTick而非RTC时间
todos:
  - id: modify-sensor-data-struct
    content: 修改SensorLogData_t结构体,将timestamp字段替换为RTC时间字段(年月日时分秒)
    status: completed
  - id: add-fillrtctime-function
    content: 新增FillRTCTime辅助函数,读取RTC时间并填充到log_data结构体
    status: completed
    dependencies:
      - modify-sensor-data-struct
  - id: update-sensor-tasks
    content: 更新4个传感器任务(DHT/GPS/ADXL/LDR),将timestamp赋值改为调用FillRTCTime函数
    status: completed
    dependencies:
      - add-fillrtctime-function
  - id: update-csv-header-and-format
    content: 修改CSV表头和时间格式化逻辑,将时间显示为YYYY-MM-DD HH:MM:SS格式
    status: completed
    dependencies:
      - modify-sensor-data-struct
  - id: increase-uart-timeout
    content: 将串口命令解析超时时间从80ms延长至500ms
    status: completed
---

## 用户需求

### 问题1: 串口命令接收不完整

用户通过串口工具手动输入RTC设置命令`b20260205013800`,但系统只接收到`CMD=[b8]`就超时报错`RTC CMD ERR`。原因是当前超时时间设置为80ms,手动输入15个字符需要更长时间。

### 问题2: CSV时间列显示错误

CSV文件的Timestamp列当前显示的是`HAL_GetTick()`返回的毫秒数,用户需要改为RTC实时时钟时间,格式为`YYYY-MM-DD HH:MM:SS`。

## 核心功能

### 串口命令超时优化

将串口命令解析的超时时间从80ms延长至500ms,以适应手动输入长命令的场景。

### CSV时间列改为RTC时间

- 修改`SensorLogData_t`结构体,增加RTC时间字段(年、月、日、时、分、秒)
- 在各传感器任务记录数据时,读取RTC时间并存储
- CSV文件表头将Timestamp改为DateTime
- CSV写入时,将RTC时间格式化为`YYYY-MM-DD HH:MM:SS`字符串

### 涉及位置

- Task_uart任务:第286行超时判断逻辑
- Task_DHT任务:第427行记录timestamp
- Task_GPS任务:第514行记录timestamp
- Task_ADXL任务:第626行记录timestamp
- Task_ldr任务:第678行记录timestamp
- Task_Storage任务:第790行CSV表头,第875行timestamp写入逻辑
- SensorLogData_t结构体:第75-88行定义

## 技术栈

- 嵌入式C语言
- STM32 HAL库
- FreeRTOS实时操作系统
- FatFs文件系统
- RTC实时时钟

## 实现方案

### 1. 串口命令超时延长

**位置**: `freertos.c`第286行

**修改方案**: 将超时判断从80ms改为500ms

```c
// 修改前
if (cmd_len > 0 && (HAL_GetTick() - last_rx_tick) > 80U)

// 修改后
if (cmd_len > 0 && (HAL_GetTick() - last_rx_tick) > 500U)
```

**理由**: 用户手动输入15个字符的命令需要更长时间,500ms可以满足正常手动输入速度。

### 2. CSV时间列改为RTC时间

#### 2.1 数据结构修改

**位置**: `freertos.c`第75-88行

**修改方案**: 在`SensorLogData_t`结构体中,将`uint32_t timestamp`替换为RTC时间字段

```c
typedef struct {
  SensorLogType_t type;
  // RTC 时间字段
  uint16_t rtc_year;     // 完整年份 (如2026)
  uint8_t rtc_month;     // 月 (1-12)
  uint8_t rtc_date;      // 日 (1-31)
  uint8_t rtc_hour;      // 时 (0-23)
  uint8_t rtc_minute;    // 分 (0-59)
  uint8_t rtc_second;    // 秒 (0-59)
  // 传感器数据字段
  uint8_t temp;
  uint8_t humi;
  uint16_t ldr_state;
  float adxl_x;
  float adxl_y;
  float adxl_z;
  float gps_lat;
  float gps_lon;
  float gps_speed;
  uint8_t gps_valid;
} SensorLogData_t;
```

#### 2.2 辅助函数

**位置**: 在`freertos.c`的函数原型声明区域(第150行附近)

**新增函数**: 读取RTC时间并填充到结构体

```c
static void FillRTCTime(SensorLogData_t *log_data);
```

**实现位置**: 在ProcessCommand函数之后

**功能**: 读取RTC时间并填充到log_data的RTC字段中,复用现有的`HAL_RTC_GetTime`和`HAL_RTC_GetDate` API

#### 2.3 传感器任务修改

**位置**:

- Task_DHT: 第427行
- Task_GPS: 第514行
- Task_ADXL: 第626行
- Task_ldr: 第678行

**修改方案**: 将所有`log_data.timestamp = HAL_GetTick()`替换为调用`FillRTCTime(&log_data)`

#### 2.4 CSV表头修改

**位置**: `freertos.c`第790行

**修改方案**:

```c
// 修改前
f_puts("Serial,Timestamp,Temp,Humi,LDR,ADXL_X,ADXL_Y,ADXL_Z,GPS_Lat,GPS_Lon\n", &log_file);

// 修改后
f_puts("Serial,DateTime,Temp,Humi,LDR,ADXL_X,ADXL_Y,ADXL_Z,GPS_Lat,GPS_Lon\n", &log_file);
```

#### 2.5 CSV时间写入逻辑修改

**位置**: `freertos.c`第875行

**修改方案**: 将时间戳格式化从毫秒数改为RTC时间字符串

```c
// 修改前
snprintf(ts_buf, sizeof(ts_buf), "%lu", (unsigned long)log_data.timestamp);

// 修改后
snprintf(ts_buf, sizeof(ts_buf), "%04u-%02u-%02u %02u:%02u:%02u",
         log_data.rtc_year,
         log_data.rtc_month,
         log_data.rtc_date,
         log_data.rtc_hour,
         log_data.rtc_minute,
         log_data.rtc_second);
```

**时间缓冲区大小调整**: 第865行将`char ts_buf[16]`改为`char ts_buf[24]`以容纳完整日期时间字符串

## 实现细节

### 性能考虑

- RTC读取操作通过I2C/SPI总线进行,耗时约100-500us,对系统性能影响可忽略
- 每次记录数据时都读取RTC确保时间准确性,不会产生累积误差

### 兼容性

- 修改后CSV文件格式向下不兼容,建议在部署前清空旧数据或更改文件名
- RTC时间依赖于RTC硬件初始化,如果RTC未设置会显示默认时间(需通过`b`命令先设置)

### 错误处理

- FillRTCTime函数内部处理HAL_RTC_GetTime/GetDate的返回值,如果读取失败则填充默认值(2000-01-01 00:00:00)

## 架构设计

### 数据流

```mermaid
graph LR
    A[传感器任务] --> B[读取传感器数据]
    B --> C[调用FillRTCTime]
    C --> D[读取RTC时间]
    D --> E[填充log_data]
    E --> F[放入csvDataQueue]
    F --> G[Task_Storage]
    G --> H[格式化RTC时间字符串]
    H --> I[写入CSV文件]
```

### 关键修改点

1. **数据结构层**: SensorLogData_t增加RTC字段
2. **数据采集层**: 各传感器任务调用FillRTCTime
3. **数据持久化层**: Task_Storage格式化RTC时间写入CSV

## 目录结构

```
d:/desktop/CUBEMXBSHE1/
└── Src/
    └── freertos.c  # [MODIFY] 主要修改文件
        - 第75-88行: 修改SensorLogData_t结构体,将timestamp字段替换为RTC时间字段(rtc_year/month/date/hour/minute/second)
        - 第150行附近: 新增FillRTCTime函数声明
        - 第286行: 修改串口命令超时时间从80ms改为500ms
        - 第427行: Task_DHT任务中将timestamp赋值改为调用FillRTCTime
        - 第514行: Task_GPS任务中将timestamp赋值改为调用FillRTCTime
        - 第626行: Task_ADXL任务中将timestamp赋值改为调用FillRTCTime
        - 第678行: Task_ldr任务中将timestamp赋值改为调用FillRTCTime
        - 第790行: 修改CSV表头,将Timestamp改为DateTime
        - 第865行: 修改ts_buf缓冲区大小从16改为24字节
        - 第875行: 修改时间格式化逻辑,从毫秒数改为YYYY-MM-DD HH:MM:SS格式
        - 第1050行附近: 新增FillRTCTime函数实现,读取RTC时间并填充到log_data
```