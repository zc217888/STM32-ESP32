#include "ldr.h"

// 初始化 DO 输入用于读取光敏模块（GPIO 初始化由 CubeMX 完成）
void LDR_Init(void)
{
    // 当前工程 GPIO 已由 CubeMX 配置，无需额外初始化
}

// 读取 DO 电平（返回 0/1）
uint16_t LDR_ReadRaw(void)
{
    GPIO_PinState state = HAL_GPIO_ReadPin(ldr_GPIO_Port, ldr_Pin);
    return (state == GPIO_PIN_SET) ? 1U : 0U;
}
