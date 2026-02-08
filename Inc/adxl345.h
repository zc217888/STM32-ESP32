#ifndef __ADXL345_H
#define __ADXL345_H

#include "i2c.h"

// ADXL345 I2C address
#define ADXL345_DEVICE_ADDR (0x53 << 1) // ALT ADDRESS pin is grounded

// ADXL345 Registers
#define ADXL345_DEVID          0x00
#define ADXL345_POWER_CTL      0x2D
#define ADXL345_DATA_FORMAT    0x31
#define ADXL345_DATAX0         0x32

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} ADXL345_Data_t;

// Float data structure for g-values
typedef struct {
    float x;
    float y;
    float z;
} ADXL345_Data_Float_t;

uint8_t ADXL345_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef ADXL345_Read_XYZ(I2C_HandleTypeDef *hi2c, ADXL345_Data_t *data);
void ADXL345_Convert_To_G(ADXL345_Data_t *raw_data, ADXL345_Data_Float_t *float_data);


#endif /* __ADXL345_H */
