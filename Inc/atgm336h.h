#ifndef __ATGM336H_H
#define __ATGM336H_H

#include "main.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

// 定义缓冲区大小 
// 裸机主循环可能跑得慢，建议缓冲区稍微大一点，512字节足够缓存几条指令
#define GPS_RX_BUFFER_SIZE 512
#define GPS_LINE_BUFFER_SIZE 128

typedef struct {
    double latitude;    // 纬度 (dd.dddd)
    double longitude;   // 经度 (ddd.dddd)
    float  speed;       // 速度 (km/h)
    float  course;      // 航向
    uint8_t isValid;    // 1=有效定位, 0=无效
    
    // 时间 (要做时区转换的话用这个)
    uint8_t hour;
    uint8_t min;
    uint8_t sec;
} GPS_Data_t;

extern GPS_Data_t g_gps_data;
extern char g_last_nmea_data[GPS_LINE_BUFFER_SIZE];
extern volatile uint32_t g_nmea_line_count;

// 初始化
void ATGM336H_Init(UART_HandleTypeDef *huart);
// 中断回调 (放入 stm32f4xx_it.c 或 main.c 的 HAL_UART_RxCpltCallback 中)
void ATGM336H_UART_RxCpltCallback(UART_HandleTypeDef *huart);
// 主循环处理 (放在 while(1) 里)
void ATGM336H_Process(void);

#endif

