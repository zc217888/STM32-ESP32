---
name: W25Q128传感器数据CSV记录系统
overview: 实现每15秒将ADXL345加速度计和LDR光敏传感器的数据通过FatFs文件系统以CSV格式写入W25Q128 Flash。核心任务包括完成FatFs底层驱动对接、实现数据采集逻辑、CSV文件操作和任务同步机制。
todos:
  - id: diskio-driver
    content: 实现user_diskio.c底层驱动对接，完成USER_initialize、USER_read、USER_write、USER_ioctl函数，建立FatFs与W25Q128的连接
    status: completed
  - id: csv-data-struct
    content: 在freertos.c中定义SensorCSVData_t结构体和csvDataQueueHandle队列，创建传感器数据传输通道
    status: completed
  - id: sensor-collection
    content: 修改Task_ADXL任务，实现每15秒采集ADXL345和LDR数据并发送到CSV队列
    status: completed
    dependencies:
      - csv-data-struct
  - id: storage-task
    content: 实现Task_Storage任务，完成FatFs挂载、CSV文件初始化和定时写入逻辑
    status: completed
    dependencies:
      - diskio-driver
      - csv-data-struct
  - id: fattime-impl
    content: 在fatfs.c中实现get_fattime()函数，为文件提供时间戳支持
    status: completed
---

## 用户需求

用户希望在STM32F4 + FreeRTOS环境下，实现每15秒将传感器数据以CSV格式存入W25Q128 Flash芯片的功能。

## 核心功能

### 数据采集

- 采集ADXL345三轴加速度计数据（X、Y、Z轴，单位g）
- 采集LDR光敏电阻数字输出状态（0或1）
- 通过FreeRTOS队列传递传感器数据到存储任务

### 数据存储

- 使用FatFs文件系统管理W25Q128 Flash
- 数据格式为CSV文件，包含表头：`时间戳,ADXL345_X,ADXL345_Y,ADXL345_Z,LDR_Value`
- 每15秒追加一行新数据到CSV文件
- 使用互斥锁保护SPI Flash访问，确保线程安全

### 系统架构

- 传感器任务（Task_ADXL和Task_ldr）定期采集数据
- 数据通过队列发送到存储任务（Task_Storage）
- 存储任务接收数据后写入W25Q128的FatFs文件系统

## 技术栈

### 硬件平台

- MCU: STM32F4系列
- Flash: W25Q128 (16MB，SPI接口，片选PD6)
- 传感器: ADXL345 (I2C2接口)，LDR (GPIO数字输出)

### 软件框架

- RTOS: FreeRTOS (CMSIS-RTOS v2)
- 文件系统: FatFs R0.12c
- HAL库: STM32F4 HAL
- 编译器: ARM Keil MDK

## 实现方案

### 1. FatFs底层驱动对接

**核心问题**: `user_diskio.c`中的所有函数均为空实现，需要将FatFs的磁盘I/O接口连接到W25Q128驱动。

**实现策略**:

- **扇区映射**: FatFs扇区512字节，W25Q128物理扇区4KB，映射关系为8:1
- **读操作**: 直接调用`W25QXX_Read()`，计算物理地址 = 扇区号 × 512
- **写操作**: 由于Flash写入前需要擦除，需要实现读-改-写流程：

1. 读取整个4KB物理扇区到缓冲区
2. 修改缓冲区中对应的512字节
3. 擦除物理扇区
4. 写回整个4KB数据

- **互斥保护**: 使用已有的`myMutexW25Q128Handle`保护所有Flash访问
- **扇区容量**: W25Q128共4096个物理扇区，映射为32768个FatFs逻辑扇区

**关键函数实现**:

```c
// USER_initialize: 调用W25QXX_Init()初始化Flash
// USER_status: 返回Flash就绪状态
// USER_read: 调用W25QXX_Read()读取数据
// USER_write: 实现扇区读-改-写逻辑
// USER_ioctl: 处理GET_SECTOR_COUNT, GET_SECTOR_SIZE, CTRL_SYNC命令
```

### 2. 传感器数据队列结构

**当前问题**: 现有`SensorData_t`结构体包含`temp/humi/adc/tick`字段，不适配ADXL345+LDR需求。

**解决方案**: 定义新的传感器数据结构

```c
typedef struct {
    uint32_t timestamp;      // HAL_GetTick()时间戳
    float adxl_x;           // ADXL345 X轴 (g)
    float adxl_y;           // ADXL345 Y轴 (g)
    float adxl_z;           // ADXL345 Z轴 (g)
    uint8_t ldr_state;      // LDR状态 (0/1)
} SensorCSVData_t;
```

**队列配置**:

- 创建新队列`csvDataQueueHandle`，容量4条消息，消息大小`sizeof(SensorCSVData_t)`
- Task_ADXL和Task_ldr协作：每15秒组装一条完整数据并发送到队列

### 3. Task_Storage定时写入逻辑

**实现流程**:

1. **初始化阶段**:

- 挂载FatFs文件系统 `f_mount()`
- 检查CSV文件是否存在，不存在则创建并写入表头
- 若存在则以追加模式打开

2. **循环阶段**:

- 从`csvDataQueueHandle`队列接收数据（阻塞等待15秒）
- 获取互斥锁`myMutexW25Q128Handle`
- 打开CSV文件（追加模式）
- 使用`f_printf()`格式化写入一行数据
- 调用`f_sync()`确保数据写入Flash
- 关闭文件并释放互斥锁

3. **错误处理**:

- FatFs操作失败时通过串口输出错误信息
- 文件系统初始化失败时任务进入错误等待状态

### 4. 传感器任务修改

**Task_ADXL (StartTask04)**:

- 保持500ms读取周期（响应性）
- 每15秒触发一次数据发送：
- 读取ADXL345最新数据
- 读取LDR最新状态（从myQueue01）
- 组装`SensorCSVData_t`结构体
- 发送到`csvDataQueueHandle`

**Task_ldr (StartTask05)**:

- 保持1s读取周期，继续发送到`myQueue01`（供OLED任务和CSV任务共享）

## 实现细节

### 性能优化

- **避免频繁擦除**: 使用FatFs的簇大小配置（建议4KB对齐物理扇区）减少擦除次数
- **缓冲区管理**: user_diskio.c中静态分配4KB缓冲区用于读-改-写操作
- **互斥锁粒度**: 互斥锁仅保护Flash硬件访问，不锁住整个文件操作

### 日志记录

- 文件系统挂载/初始化结果输出到USART1
- 每次CSV写入成功后输出确认信息（可选）
- 错误状态包含FatFs返回码，便于调试

### 爆炸半径控制

- 所有修改集中在`user_diskio.c`、`freertos.c`的用户代码区
- 不修改W25Q128驱动代码（已验证可用）
- 不改动CubeMX生成的初始化代码
- 保留现有OLED、DHT、GPS任务的数据流（向后兼容）

## 目录结构

### 修改的文件

```
d:\desktop\CUBEMXBSHE1\
├── Src\
│   ├── user_diskio.c         # [MODIFY] 实现FatFs与W25Q128的底层驱动对接
│   │                          # 关键函数: USER_initialize (初始化Flash)
│   │                          #         USER_status (返回磁盘状态)
│   │                          #         USER_read (读取扇区，调用W25QXX_Read)
│   │                          #         USER_write (写入扇区，实现读-改-写逻辑)
│   │                          #         USER_ioctl (处理磁盘控制命令)
│   │                          # 需要: 静态4KB缓冲区用于扇区擦写，互斥锁保护
│   │
│   ├── freertos.c            # [MODIFY] 修改FreeRTOS任务实现
│   │                          # 1. 定义新结构体SensorCSVData_t (timestamp, adxl_x/y/z, ldr_state)
│   │                          # 2. 创建新队列csvDataQueueHandle (4条消息)
│   │                          # 3. 修改Task_ADXL: 每15秒读取传感器并发送到队列
│   │                          # 4. 修改Task_Storage: 实现CSV文件初始化、定时写入、错误处理
│   │                          # 关键逻辑: f_mount挂载, f_open打开/创建文件, f_printf写入, f_sync同步
│   │
│   └── fatfs.c               # [MODIFY] 实现get_fattime()函数
│                              # 返回当前时间戳，用于文件时间戳（可使用HAL_GetTick()简化实现）
│
└── Inc\
    └── (无需修改头文件)       # 所有新定义在freertos.c的USER CODE区域
```

## 关键代码结构

### user_diskio.c核心逻辑

```c
// 静态缓冲区，用于扇区读-改-写
static uint8_t sector_buffer[4096];

// 扇区映射: 8个FatFs逻辑扇区 = 1个W25Q128物理扇区
#define LOGICAL_SECTORS_PER_PHYSICAL 8
#define PHYSICAL_SECTOR_SIZE 4096
#define LOGICAL_SECTOR_SIZE 512

DSTATUS USER_initialize(BYTE pdrv) {
    W25QXX_Init();
    if (W25QXX_ReadID() == W25Q128) {
        Stat = 0; // 磁盘就绪
    } else {
        Stat = STA_NOINIT;
    }
    return Stat;
}

DRESULT USER_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count) {
    osMutexAcquire(myMutexW25Q128Handle, osWaitForever);
    uint32_t addr = sector * LOGICAL_SECTOR_SIZE;
    W25QXX_Read(buff, addr, count * LOGICAL_SECTOR_SIZE);
    osMutexRelease(myMutexW25Q128Handle);
    return RES_OK;
}

DRESULT USER_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count) {
    osMutexAcquire(myMutexW25Q128Handle, osWaitForever);
    
    for (UINT i = 0; i < count; i++) {
        DWORD current_sector = sector + i;
        uint32_t physical_sector = current_sector / LOGICAL_SECTORS_PER_PHYSICAL;
        uint32_t offset_in_physical = (current_sector % LOGICAL_SECTORS_PER_PHYSICAL) * LOGICAL_SECTOR_SIZE;
        
        // 读取整个物理扇区
        W25QXX_Read(sector_buffer, physical_sector * PHYSICAL_SECTOR_SIZE, PHYSICAL_SECTOR_SIZE);
        
        // 修改对应位置
        memcpy(sector_buffer + offset_in_physical, buff + i * LOGICAL_SECTOR_SIZE, LOGICAL_SECTOR_SIZE);
        
        // 擦除并写回
        W25QXX_Erase_Sector(physical_sector);
        W25QXX_Write(sector_buffer, physical_sector * PHYSICAL_SECTOR_SIZE, PHYSICAL_SECTOR_SIZE);
    }
    
    osMutexRelease(myMutexW25Q128Handle);
    return RES_OK;
}

DRESULT USER_ioctl(BYTE pdrv, BYTE cmd, void *buff) {
    switch (cmd) {
        case GET_SECTOR_COUNT:
            *(DWORD*)buff = 4096 * LOGICAL_SECTORS_PER_PHYSICAL; // 32768个逻辑扇区
            break;
        case GET_SECTOR_SIZE:
            *(WORD*)buff = LOGICAL_SECTOR_SIZE;
            break;
        case GET_BLOCK_SIZE:
            *(DWORD*)buff = LOGICAL_SECTORS_PER_PHYSICAL; // 擦除块大小
            break;
        case CTRL_SYNC:
            // Flash不需要额外同步操作
            break;
        default:
            return RES_PARERR;
    }
    return RES_OK;
}
```

### Task_Storage核心逻辑

```c
void StartTask06(void *argument) {
    FRESULT fres;
    FIL csv_file;
    SensorCSVData_t data;
    char line_buffer[100];
    
    osDelay(1000); // 等待系统稳定
    
    // 挂载文件系统
    fres = f_mount(&USERFatFS, USERPath, 1);
    if (fres != FR_OK) {
        // 尝试格式化
        BYTE work[512];
        f_mkfs(USERPath, FM_FAT, 0, work, sizeof(work));
        fres = f_mount(&USERFatFS, USERPath, 1);
    }
    
    // 初始化CSV文件
    fres = f_open(&csv_file, "0:/sensor.csv", FA_READ);
    if (fres == FR_NO_FILE) {
        // 文件不存在，创建并写入表头
        f_open(&csv_file, "0:/sensor.csv", FA_CREATE_ALWAYS | FA_WRITE);
        f_printf(&csv_file, "Timestamp,ADXL_X,ADXL_Y,ADXL_Z,LDR\n");
        f_close(&csv_file);
    } else {
        f_close(&csv_file);
    }
    
    // 主循环
    for (;;) {
        // 等待队列数据（15秒超时）
        if (osMessageQueueGet(csvDataQueueHandle, &data, NULL, 15000) == osOK) {
            // 打开文件（追加模式）
            fres = f_open(&csv_file, "0:/sensor.csv", FA_OPEN_APPEND | FA_WRITE);
            if (fres == FR_OK) {
                // 写入CSV行
                f_printf(&csv_file, "%lu,%.3f,%.3f,%.3f,%u\n",
                         data.timestamp, data.adxl_x, data.adxl_y, data.adxl_z, data.ldr_state);
                f_sync(&csv_file);
                f_close(&csv_file);
            }
        }
    }
}
```