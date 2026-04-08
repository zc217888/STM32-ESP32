#include "ldr.h"

/**
 * @brief 初始化 DO 输入用于读取光敏模块（GPIO 初始化由 CubeMX 完成）
 * @note 光敏电阻模块工作状态：
 *       - 有人（光线被遮挡）：返回 1
 *       - 没人（光线正常）：返回 0
 * @note 最终显示效果：
 *       - OLED 屏幕显示 "ldr 1" 表示有人
 *       - OLED 屏幕显示 "ldr 0" 表示没人
 */
void LDR_Init(void)
{
    // 当前工程 GPIO 已由 CubeMX 配置，无需额外初始化
}

/**
 * @brief 读取 DO 电平
 * @return 1U 表示有人（光线被遮挡），0U 表示没人（光线正常）
 */
uint16_t LDR_ReadRaw(void)
{
    GPIO_PinState state = HAL_GPIO_ReadPin(ldr_GPIO_Port, ldr_Pin);
    return (state == GPIO_PIN_SET) ? 1U : 0U;
}
