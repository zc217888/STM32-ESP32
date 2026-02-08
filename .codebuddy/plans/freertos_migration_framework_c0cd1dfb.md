---
name: freertos_migration_framework
overview: 将现有裸机功能迁移到FreeRTOS三个任务框架中，搭建清晰可运行的RTOS结构并补充适当注释。
todos:
  - id: update-main-rtos-entry
    content: 调整 main.c 启动流程，移除裸机业务循环，仅保留初始化与回调
    status: completed
  - id: implement-freertos-tasks
    content: 在 freertos.c 实现三任务逻辑与职责划分，补充关键注释
    status: completed
    dependencies:
      - update-main-rtos-entry
  - id: add-task-sync-data
    content: 添加任务间通信与共享数据结构，定义刷新触发与采集周期
    status: completed
    dependencies:
      - implement-freertos-tasks
  - id: verify-driver-init-usage
    content: 调整 OLED/DHT11/GPS 初始化与调用位置，确保运行流畅
    status: completed
    dependencies:
      - implement-freertos-tasks
---

## User Requirements

- 将现有裸机业务逻辑迁移到 FreeRTOS 框架内，保持三个任务名不变（Task_OLED/Task_DHT/Task_GPS）
- 功能范围仅包含：串口命令控制 LED、按键计数、DHT11 读数与 OLED 显示、ADC 读取、GPS 解析与打印
- 系统运行流畅、结构清晰，代码有适当注释

## Product Overview

- 基于三任务结构的嵌入式系统框架，任务间协作完成传感器采集、定位解析、OLED 显示与交互控制

## Core Features

- 串口命令控制 LED、按键计数输出
- DHT11 温湿度与 ADC 采集并在 OLED 展示
- GPS 数据解析与周期性串口打印

## Tech Stack Selection

- 语言：C
- 平台：STM32 HAL + CMSIS-RTOS v2（FreeRTOS）
- 外设：USART、SPI、GPIO、ADC

## Implementation Approach

- 将 `main.c` 的裸机业务循环拆分并分配到三个任务；每个任务只负责其职责域，避免交叉逻辑。
- 采用 **消息队列/事件标志** 在任务间传递“最新传感器数据/刷新请求”，减少共享全局变量竞争，保持低耦合。
- GPS 解析继续使用现有环形缓冲 + `ATGM336H_Process`，在任务中周期性处理与打印。
- 性能：任务均以 `osDelay` 运行，DHT11 读取因微秒级忙等待需降低频率；OLED 刷新使用 DMA，避免过高刷新率造成 SPI 占用。

## Implementation Notes (Execution Details)

- 保留 `HAL_UART_RxCpltCallback` 在 `main.c`，仅负责 USART3 GPS 接收回调；USART6 逻辑暂不启用。
- OLED 初始化与首次显示移入 `Task_OLED`，避免启动前阻塞；显示刷新基于“传感器数据更新事件”触发。
- DHT11 读取及 ADC 采集放入 `Task_DHT`，读取成功后通过队列/事件通知 OLED 刷新。
- 串口命令与按键计数可在 `Task_OLED` 内轮询，避免新增任务数量。
- 避免在任务中使用 `HAL_Delay`，统一使用 `osDelay`。

## Architecture Design

- 三任务结构：
- **Task_OLED**：OLED 初始化与显示刷新；处理串口命令控制 LED；按键计数打印。
- **Task_DHT**：周期性读取 DHT11 + ADC，产出最新传感器数据并通知 OLED。
- **Task_GPS**：处理 GPS NMEA 数据、维护最新定位数据并周期性打印。
- 数据流：
- `Task_DHT` →（队列/事件）→ `Task_OLED`
- `USART3 ISR` → `ATGM336H_Process`（Task_GPS）

## Directory Structure

### Summary

本次变更仅涉及现有应用文件，完成 RTOS 任务化迁移与注释完善。

project-root/
├── Src/
│   ├── main.c            # [MODIFY] 精简裸机业务循环；保留外设初始化与 UART 回调；RTOS 启动前的必要初始化。
│   └── freertos.c        # [MODIFY] 实现 Task_OLED/Task_DHT/Task_GPS 任务逻辑、同步机制、数据结构与注释说明。