# EEPROM 写入失败问题修复总结

## 问题分析

经过分析，发现了以下几个导致EEPROM数据不正确的问题：

1. **字节顺序不匹配**：AT24CXX_WriteLenByte和AT24CXX_ReadLenByte函数的字节顺序不一致，导致读取到错误的数据。
2. **初始化逻辑**：当EEPROM中的数据不正确时，需要触发重新初始化。
3. **Run Count更新**：每次复位时，Run Count应该加一，但之前的实现没有正确保存更新后的值。

## 修复方案

### 1. 修复字节顺序问题

修改了`AT24CXX_WriteLenByte`和`AT24CXX_ReadLenByte`函数，确保它们的字节顺序一致（高位在前，低位在后）：

```c
// 写入顺序：高位在前，低位在后
if(AT24CXX_WriteOneByte(WriteAddr+t,(DataToWrite>>((Len-t-1)*8))&0xff) != 0)
{
    result = 1;
}

// 读取顺序：高位在前，低位在后
temp<<=8;
temp+=AT24CXX_ReadOneByte(ReadAddr+t);
```

### 2. 触发重新初始化

修改了`EEPROM_MAGIC`的值，从0x5C改为0x5D，以触发重新初始化：

```c
#define EEPROM_MAGIC 0x5D
```

### 3. 修复Run Count更新

修改了`Config_LoadFromEEPROM`函数，在增加run_count后调用`Config_SaveToEEPROM`函数来保存更新后的值：

```c
g_config.run_count++;

// 保存更新后的run_count到EEPROM
Config_SaveToEEPROM();
```

## 测试步骤

1. **烧录固件**：将生成的`CUBEMXBSHE.hex`文件烧录到设备中。
2. **重启设备**：设备应该会检测到Magic值不正确，然后进入初始化流程。
3. **检查配置**：使用`cfg`命令检查EEPROM配置数据，应该看到以下结果：
   - Magic: 0x5D
   - Run Count: 1
   - Brightness: 255
   - Screen Off: 0 s
   - Temp Comp: 0.0 C
   - Humi Comp: 0.0 %
   - Last Time: 2026-01-01 00:00:00
   - Error Code: 0
   - Work State: 0
   - Sample Interval: 8 s
   - Version: 1
4. **测试Run Count更新**：多次复位设备，检查Run Count是否每次都加一。

## 预期结果

- EEPROM配置数据应该正确显示，不再出现4294967295等错误值。
- Run Count应该在每次复位时加一，并且保持更新。
- 所有配置参数应该正确保存和读取。