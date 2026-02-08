#ifndef __OLED_DRIVER_H
#define __OLED_DRIVER_H

#include "main.h"

// --- OLED 屏幕参数 ---
#define OLED_W  128
#define OLED_H  64

// --- 硬件引脚映射 (基于你的原理图) ---
// CS (Pin 1) -> PA8
#define OLED_CS_Clr()   GPIOA->BSRR = (uint32_t)GPIO_PIN_8 << 16U
#define OLED_CS_Set()   GPIOA->BSRR = GPIO_PIN_8

// DC (Pin 2) -> PB14
#define OLED_DC_Clr()   GPIOB->BSRR = (uint32_t)GPIO_PIN_14 << 16U // 命令
#define OLED_DC_Set()   GPIOB->BSRR = GPIO_PIN_14                  // 数据

// RES (Pin 3) -> PB15
#define OLED_RES_Clr()  GPIOB->BSRR = (uint32_t)GPIO_PIN_15 << 16U
#define OLED_RES_Set()  GPIOB->BSRR = GPIO_PIN_15

// [注意] Pin 4 (MOSI) 接 PC3，Pin 5 (SCK) 接 PB13，由 SPI 硬件接管，无需在此定义

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Refresh(void);
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t);
void OLED_Write_Cmd(uint8_t Cmd);
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t ch);
void OLED_ShowString(uint8_t x, uint8_t y, char *str);
void OLED_SetBrightness(uint8_t brightness);
void OLED_DisplayOn(void);
void OLED_DisplayOff(void);
#endif

