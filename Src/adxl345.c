#include "adxl345.h"

// ADXL345 I2C address
#define ADXL345_I2C_ADDR (0x53 << 1) // Use 8-bit address

// ADXL345 Registers
#define DEVID_REG           0x00
#define THRESH_TAP_REG      0x1D
#define OFSX_REG            0x1E
#define OFSY_REG            0x1F
#define OFSZ_REG            0x20
#define DUR_REG             0x21
#define LATENT_REG          0x22
#define WINDOW_REG          0x23
#define THRESH_ACT_REG      0x24
#define THRESH_INACT_REG    0x25
#define TIME_INACT_REG      0x26
#define ACT_INACT_CTL_REG   0x27
#define THRESH_FF_REG       0x28
#define TIME_FF_REG         0x29
#define TAP_AXES_REG        0x2A
#define ACT_TAP_STATUS_REG  0x2B
#define BW_RATE_REG         0x2C
#define POWER_CTL_REG       0x2D
#define INT_ENABLE_REG      0x2E
#define INT_MAP_REG         0x2F
#define INT_SOURCE_REG      0x30
#define DATA_FORMAT_REG     0x31
#define DATAX0_REG          0x32
#define DATAX1_REG          0x33
#define DATAY0_REG          0x34
#define DATAY1_REG          0x35
#define DATAZ0_REG          0x36
#define DATAZ1_REG          0x37
#define FIFO_CTL            0x38
#define FIFO_STATUS         0x39

/**
 * @brief  Write a value to a register.
 * @param  hi2c: Pointer to a I2C_HandleTypeDef structure that contains the configuration information for the specified I2C.
 * @param  reg: Register to write to.
 * @param  value: Value to write.
 * @retval HAL status
 */
static HAL_StatusTypeDef ADXL345_Write_Reg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(hi2c, ADXL345_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
}

/**
 * @brief  Read a value from a register.
 * @param  hi2c: Pointer to a I2C_HandleTypeDef structure that contains the configuration information for the specified I2C.
 * @param  reg: Register to read from.
 * @param  p_value: Pointer to a variable to store the value.
 * @retval HAL status
 */
static HAL_StatusTypeDef ADXL345_Read_Reg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t *p_value)
{
    return HAL_I2C_Mem_Read(hi2c, ADXL345_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, p_value, 1, 100);
}

/**
 * @brief  Initialize ADXL345.
 * @param  hi2c: Pointer to a I2C_HandleTypeDef structure that contains the configuration information for the specified I2C.
 * @retval 0 if OK, 1 if error (device not found), 2 if error (measurement setup failed)
 */
uint8_t ADXL345_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t device_id = 0;

    // 1. Check device ID
    if (ADXL345_Read_Reg(hi2c, DEVID_REG, &device_id) != HAL_OK)
    {
        return 1; // I2C communication error
    }
    if (device_id != 0xE5)
    {
        return 1; // Device not found
    }

    // 2. Set Data Format: Full resolution mode, +/- 2g range (highest precision)
    // 0x08 = 0b00001000 -> Range[1:0]=00 (±2g), FULL_RES=1
    if (ADXL345_Write_Reg(hi2c, DATA_FORMAT_REG, 0x08) != HAL_OK)
    {
        return 2; // Setup error
    }

    // 3. Set Power-Saving Features to zero
    if (ADXL345_Write_Reg(hi2c, BW_RATE_REG, 0x0A) != HAL_OK) // 100Hz data rate
    {
        return 2;
    }

    // 4. Enable Measurement Mode
    if (ADXL345_Write_Reg(hi2c, POWER_CTL_REG, 0x08) != HAL_OK)
    {
        return 2;
    }

    return 0; // Init OK
}

/**
 * @brief  Read X, Y, Z acceleration data.
 * @param  hi2c: Pointer to a I2C_HandleTypeDef structure that contains the configuration information for the specified I2C.
 * @param  data: Pointer to a ADXL345_Data_t structure to store the data.
 * @retval HAL status
 */
HAL_StatusTypeDef ADXL345_Read_XYZ(I2C_HandleTypeDef *hi2c, ADXL345_Data_t *data)
{
    uint8_t buffer[6];
    HAL_StatusTypeDef status;

    status = HAL_I2C_Mem_Read(hi2c, ADXL345_I2C_ADDR, DATAX0_REG, I2C_MEMADD_SIZE_8BIT, buffer, 6, 100);

    if (status == HAL_OK)
    {
        data->x = (int16_t)((buffer[1] << 8) | buffer[0]);
        data->y = (int16_t)((buffer[3] << 8) | buffer[2]);
        data->z = (int16_t)((buffer[5] << 8) | buffer[4]);
    }

    return status;
}

/**
 * @brief  Convert raw data to g (gravity acceleration).
 * @param  raw_data: Pointer to raw data structure.
 * @param  float_data: Pointer to float data structure.
 * @retval None
 */
void ADXL345_Convert_To_G(ADXL345_Data_t *raw_data, ADXL345_Data_Float_t *float_data)
{
    // Full resolution mode: 4mg/LSB = 0.004g/LSB
    const float scale_factor = 0.004f;
    
    float_data->x = (float)raw_data->x * scale_factor;
    float_data->y = (float)raw_data->y * scale_factor;
    float_data->z = (float)raw_data->z * scale_factor;
}
