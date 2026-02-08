---
name: use-do-ldr
overview: 将光敏模块改为读取DO数字量并在OLED与串口输出状态，替换当前ADC读取流程。
todos:
  - id: update-ldr-driver
    content: 修改 ldr.c/ldr.h，改为 GPIO 读取 DO 并返回 0/1
    status: completed
  - id: update-ldr-task
    content: 更新 freertos.c 中 Task_ldr/Task_DHT 的队列与串口输出为 DO 状态
    status: completed
    dependencies:
      - update-ldr-driver
  - id: update-oled-display
    content: 调整 freertos.c OLED 显示逻辑，将光敏显示改为 0/1
    status: completed
    dependencies:
      - update-ldr-task
---

## User Requirements

- 使用光敏模块的 DO 数字输出，不再使用 AO/ADC
- 将 DO 的原始电平（0/1）直接显示在 OLED 上，并通过串口打印
- 保持现有任务结构与队列通信逻辑

## Product Overview

- 设备定时读取光敏数字输出并在屏幕与串口同步展示当前状态
- 屏幕显示保持现有排版，仅将光敏显示改为 0/1 状态

## Core Features

- 周期读取 DO 电平并入队
- OLED 显示光敏 0/1 状态
- 串口输出光敏 0/1 状态与温湿度信息

## Tech Stack Selection

- 嵌入式平台：STM32 HAL + FreeRTOS
- 显示与通信：OLED 驱动、USART 串口打印

## Implementation Approach

- 将 LDR 读取逻辑从 ADC 采样改为 GPIO 读 DO 电平，并保持现有队列传递数据结构不变。
- OLED 与串口显示改为直接展示 0/1 状态，避免引入新字段，减少改动面。
- 性能与可靠性：GPIO 读取 O(1)，队列与显示刷新频率不变，避免多次读取造成抖动。

## Implementation Notes

- 复用 `SensorData_t.adc` 字段承载 DO 状态（0/1），减少结构变更与队列影响。
- `Task_ldr` 仅读取一次 GPIO 状态并发送，避免重复读取。
- OLED 字库不含大写字母，显示使用数字 “0/1”。
- 若 DO 为开集电极输出，GPIO 需启用上拉（由 CubeMX 配置）。

## Architecture Design

- `Task_ldr` 负责采集 DO 电平并写入 `myQueue01`
- `Task_DHT` 读取 DO 状态与温湿度，发送到 `sensorQueueHandle`
- `Task_OLED` 负责展示温湿度与 DO 状态

## Directory Structure Summary

本次修改集中在光敏模块读取与显示逻辑。

```
d:/desktop/CUBEMXBSHE1/
├── Src/
│   ├── ldr.c            # [MODIFY] 改为 GPIO 读取 DO 电平，返回 0/1 状态
│   ├── freertos.c       # [MODIFY] Task_ldr/Task_DHT 串口打印与队列数据改为 DO 状态；OLED 显示改为 0/1
│   └── oled_driver.c    # [MODIFY] OLED 显示光敏状态为数字 0/1（保持现有字体映射）
└── Inc/
    └── ldr.h            # [MODIFY] 更新 LDR 接口注释与返回含义为 DO 电平
```