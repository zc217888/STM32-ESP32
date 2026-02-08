#include "dht11.h"
#include "stm32f4xx_hal.h"

// 微秒延时函数（不依赖SysTick，基于系统时钟）
void DHT11_Delay_US(uint32_t us)
{
    // 计算需要的循环次数
    // 假设每个循环需要3个时钟周期
    uint32_t ticks = (SystemCoreClock / 1000000) * us / 3;
    while (ticks--)
    {
        __NOP(); // 空操作，仅占用时钟周期
    }
}

// 设置为输出模式
void DHT11_IO_OUT(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	
	// 确保GPIOB时钟已开启
	__HAL_RCC_GPIOB_CLK_ENABLE();
	
	GPIO_InitStruct.Pin = DHT11_IO;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(DHT11PORT, &GPIO_InitStruct);
}

// 设置为输入模式
void DHT11_IO_IN(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	
	GPIO_InitStruct.Pin = DHT11_IO;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	HAL_GPIO_Init(DHT11PORT, &GPIO_InitStruct);
}

// 复位DHT11
void DHT11_RST(void)
{
	DHT11_IO_OUT();                                          // 设置为输出
	HAL_GPIO_WritePin(DHT11PORT, DHT11_IO, GPIO_PIN_RESET);   // 拉低引脚
	HAL_Delay(20);                                            // 延迟20ms
	HAL_GPIO_WritePin(DHT11PORT, DHT11_IO, GPIO_PIN_SET);     // 拉高引脚
	DHT11_Delay_US(30);                                       // 延迟30us
}

// 等待DHT11回应
uint8_t DHT11_Check(void)
{
	uint8_t retry = 0;
	DHT11_IO_IN();                                           // 设置为输入
	
	// 等待DHT11拉低，正常情况下应在20-40us内响应
	while (GPIO_PIN_SET == HAL_GPIO_ReadPin(DHT11PORT, DHT11_IO) && retry < 100)
	{
		retry++;
		DHT11_Delay_US(1);
	}
	
	if (retry >= 100)
		return 1; // 等待响应超时
	else
		retry = 0;
	
	// 等待DHT11拉高，响应信号持续80us
	while (GPIO_PIN_RESET == HAL_GPIO_ReadPin(DHT11PORT, DHT11_IO) && retry < 100)
	{
		retry++;
		DHT11_Delay_US(1);
	}
	
	if (retry >= 100)
		return 1; // 等待响应超时
	
	return 0; // 响应正常
}

// 从DHT11读取一个位
uint8_t DHT11_Read_Bit(void)
{
	uint8_t retry = 0;
	
	// 等待50us低电平开始
	while (GPIO_PIN_SET == HAL_GPIO_ReadPin(DHT11PORT, DHT11_IO) && retry < 100)
	{
		retry++;
		DHT11_Delay_US(1);
	}
	retry = 0;
	
	// 等待高电平开始
	while (GPIO_PIN_RESET == HAL_GPIO_ReadPin(DHT11PORT, DHT11_IO) && retry < 100)
	{
		retry++;
		DHT11_Delay_US(1);
	}
	
	// 延时40us，判断是0还是1的关键时刻
	DHT11_Delay_US(40);
	
	if (GPIO_PIN_SET == HAL_GPIO_ReadPin(DHT11PORT, DHT11_IO))
		return 1; // 如果仍为高，则为1
	else
		return 0; // 如果已为低，则为0
}

// 从DHT11读取一个字节
uint8_t DHT11_Read_Byte(void)
{
	uint8_t dat = 0;
	for (uint8_t i = 0; i < 8; i++) // 读取8个bit组成一个字节
	{
		dat <<= 1;                  // 左移一位
		dat |= DHT11_Read_Bit();     // 读取一个bit并加入dat
	}
	return dat;
}

// 初始化DHT11
uint8_t DHT11_Init(void)
{
	// 确保GPIOB时钟已开启
	__HAL_RCC_GPIOB_CLK_ENABLE();
	
	// 初始化为输出并保持高电平
	DHT11_IO_OUT();
	HAL_GPIO_WritePin(DHT11PORT, DHT11_IO, GPIO_PIN_SET);
	
	HAL_Delay(500); // 上电延时500ms（减少阻塞时间）
	DHT11_RST();     // 发送复位信号
	return DHT11_Check(); // 检查响应
}

// 从DHT11读取一次数据
uint8_t DHT11_Read_Data(uint8_t *temp, uint8_t *humi)
{
	uint8_t buf[5];
	
	DHT11_RST(); // 发送复位信号
	
	if (DHT11_Check() == 0) // 检查响应
	{
		for (uint8_t i = 0; i < 5; i++) // 读取5个字节数据
		{
			buf[i] = DHT11_Read_Byte();
		}
		
		// 校验和验证（前4字节之和应等于第5字节）
		if ((buf[0] + buf[1] + buf[2] + buf[3]) == buf[4])
		{
			*humi = buf[0]; // 湿度整数部分
			*temp = buf[2]; // 温度整数部分
			return 0;       // 成功
		}
		else
		{
			return 2; // 校验失败
		}
	}
	else
	{
		return 1; // 无响应
	}
}