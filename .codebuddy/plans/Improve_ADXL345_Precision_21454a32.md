---
name: Improve ADXL345 Precision
overview: 将ADXL345传感器精度配置到最高，并修改代码以浮点数形式显示g值，从而提升读数精度。
todos:
  - id: update-driver-config
    content: 修改 adxl345.c，将传感器初始化为最高精度的全分辨率模式
    status: completed
  - id: add-float-conversion
    content: 在 adxl345.h 和 adxl345.c 中添加浮点数据结构与转换逻辑
    status: completed
    dependencies:
      - update-driver-config
  - id: update-app-display
    content: 修改 freertos.c，调用新函数并以高精度浮点数格式打印加速度值
    status: completed
    dependencies:
      - add-float-conversion
---

## 产品概述

这是一个针对 STM32 微控制器的嵌入式项目，用于读取并处理 ADXL345 加速度计传感器的数据。

## 核心功能

用户要求提升 ADXL345 传感器的测量精度。当前实现使用了较低精度的量程配置，并且串口输出的是原始整数值。为了满足用户要求，需要进行以下优化：

- **提升硬件精度**: 将 ADXL345 的配置从低精度的 `±16g` 量程切换到最高精度的 **全分辨率模式 (Full-Resolution)**。
- **优化数据呈现**: 将串口输出的原始整数值转换为带小数的、物理意义明确的浮点数（单位为 `g`，重力加速度），并保留三位小数以显示更高精度。

## 技术选型

- **语言**: C
- **核心框架**: STM32 HAL (Hardware Abstraction Layer)
- **操作系统**: FreeRTOS

## 实现方案

为了实现高精度的数据采集和显示，我们将分三步对现有代码进行修改。

1.  **修改传感器初始化配置**:
在 `adxl345.c` 的 `ADXL345_Init` 函数中，将写入 `DATA_FORMAT_REG` 寄存器的值从当前的 `0x0B` (±16g 量程) 修改为 `0x08`。这个值会启用传感器的 **全分辨率模式**，在此模式下，传感器始终保持 `4 mg/LSB` 的最高固定灵敏度，从而在硬件层面获取最高精度的数据。

2.  **增加浮点转换逻辑**:
为了处理高精度数据并以 `g` 为单位显示，我们将：

    - 在 `adxl345.h` 中，定义一个新的浮点数据结构 `ADXL345_Data_Float_t`，并声明一个转换函数 `ADXL345_Convert_To_G`。
    - 在 `adxl345.c` 中，实现 `ADXL345_Convert_To_G` 函数。此函数会使用全分辨率模式下的官方比例因子 `0.004f` (4mg/LSB) 将传感器的原始 `int16_t` 读数转换为 `float` 类型的 `g` 值。

3.  **更新应用层代码**:
在 `freertos.c` 的 `StartTask04`（ADXL345 任务）中：

    - 在读取原始数据后，调用新增的 `ADXL345_Convert_To_G` 函数进行数据转换。
    - 修改 `sprintf` 函数，使用 `%f` 格式化占位符（具体为 `%.3f`）来打印浮点数结果，并添加单位 `g`，使串口输出更清晰、直观。

## 目录结构

```
project-root/
├── Inc/
│   └── adxl345.h         # [MODIFY] 添加浮点数据结构和转换函数声明
└── Src/
    ├── adxl345.c         # [MODIFY] 修改初始化配置，实现浮点转换函数
    └── freertos.c        # [MODIFY] 更新任务逻辑，调用转换函数并打印浮点数
```