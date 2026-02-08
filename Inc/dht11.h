#ifndef __DHT11_H
#define __DHT11_H
#include "main.h"

#define DHT11PORT	GPIOB
#define DHT11_IO	GPIO_PIN_1

// 添加微秒延时函数声明
typedef enum {
  DHT11_OK = 0,
  DHT11_ERROR_RESPONSE = 1,
  DHT11_ERROR_CHECKSUM = 2
} DHT11_Result_t;

void DHT11_Delay_US(uint32_t us);
void DHT11_IO_OUT(void);
void DHT11_IO_IN(void);
void DHT11_RST(void);
uint8_t DHT11_Check(void);
uint8_t DHT11_Read_Bit(void);
uint8_t DHT11_Read_Byte(void);
uint8_t DHT11_Init(void);
uint8_t DHT11_Read_Data(uint8_t *temp, uint8_t *humi);

#endif /* __DHT11_H */
