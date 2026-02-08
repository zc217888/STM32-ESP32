---
name: fix-file-locked-error
overview: 修复FR=16文件锁定错误,通过添加USB连接检测机制,确保STM32只在USB未连接时写入文件系统,避免与电脑的文件系统访问冲突
todos:
  - id: add-usb-detection
    content: 在Task_Storage任务中添加USB状态检测逻辑，根据USB连接状态动态控制文件系统挂载和卸载
    status: pending
  - id: update-write-logic
    content: 更新文件写入逻辑，仅在文件系统已挂载且USB未连接时执行写入操作
    status: pending
    dependencies:
      - add-usb-detection
  - id: add-debug-output
    content: 添加串口调试输出，显示USB状态变化和文件系统操作状态
    status: pending
    dependencies:
      - add-usb-detection
---

## 用户需求

用户系统出现文件系统锁定错误（FR=16），导致数据无法写入CSV文件。

## 核心问题

当STM32通过USB连接到电脑时，Windows会挂载W25Q128 Flash作为U盘。此时电脑和STM32不能同时访问同一文件系统，导致STM32写入文件时出现FR_LOCKED错误。

## 解决方案要求

需要实现USB连接状态检测机制：

- 当USB未连接电脑时：STM32正常写入数据到CSV文件
- 当USB连接到电脑时：STM32停止文件系统操作，避免冲突
- 断开USB后：STM32恢复文件系统写入

## 功能目标

1. 检测USB设备连接状态（枚举完成状态）
2. 根据USB状态动态控制文件系统访问
3. USB连接时暂停写入，断开后恢复写入
4. 通过串口输出状态信息便于调试

## 技术栈

- STM32 HAL库
- FreeRTOS实时操作系统
- USB Device Mass Storage Class (MSC)
- FatFs文件系统
- W25Q128 SPI Flash存储

## 实现方案

### 核心思路

利用USB Device库提供的设备状态API检测USB枚举状态。当USB枚举完成时，表示电脑已挂载设备，此时STM32必须停止访问文件系统。

### 关键技术点

1. **USB状态检测**

- 使用`USBD_GetDeviceState(&hUsbDeviceFS)`获取USB设备状态
- `USBD_STATE_CONFIGURED`表示USB已被电脑枚举并配置完成

2. **文件系统互斥访问**

- USB枚举完成前：STM32可以访问FatFs
- USB枚举完成后：STM32必须卸载文件系统（f_unmount）
- USB断开后：STM32重新挂载文件系统（f_mount）

3. **状态机设计**

```
USB_DISCONNECTED → 文件系统已挂载 → 正常写入
↓ USB连接
USB_CONFIGURING → 检测到配置完成 → 卸载文件系统
↓ USB断开
USB_DISCONNECTED → 重新挂载文件系统 → 恢复写入
```

### 实现细节

#### 1. USB状态检测逻辑

- 每次循环检测`USBD_GetDeviceState()`
- 维护本地状态变量`usb_was_configured`跟踪上一次状态
- 检测状态变化（连接→断开，断开→连接）

#### 2. 文件系统挂载/卸载时机

- **挂载时机**：
- 系统启动时（USB未连接）
- USB从配置状态变为非配置状态
- **卸载时机**：
- USB从非配置状态变为配置状态

#### 3. 数据队列管理

- USB连接期间，传感器数据仍在队列中累积
- 文件系统恢复后，批量写入累积的数据
- 队列满时丢弃最旧数据，确保最新数据不丢失

#### 4. 错误处理

- f_mount失败时尝试格式化（f_mkfs）
- f_open返回FR_LOCKED时记录错误并跳过本次写入
- 通过串口输出详细状态信息

### 性能考量

- USB状态检查频率：每个任务循环周期（约50ms）
- 文件系统操作开销：仅在状态变化时执行挂载/卸载
- 队列容量：64条记录，足够缓存约8分钟数据（每8秒4个传感器）

### 实现注意事项

1. **同步问题**：USB Device库可能在中断中更新状态，但USBD_GetDeviceState是线程安全的
2. **文件关闭**：卸载前确保所有文件已关闭
3. **延迟处理**：USB配置完成到实际卸载需要短暂延迟（约200ms），让Windows完成初始化
4. **调试输出**：通过串口实时显示USB状态变化和文件系统操作结果