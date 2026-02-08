#include "24cxx.h"
#include "delay.h"
#include "cmsis_os.h"
//////////////////////////////////////////////////////////////////////////////////	 
//WKS STM32F407VET6核心板
//24CXX 驱动代码	   
//版本：V1.0									  
////////////////////////////////////////////////////////////////////////////////// 	

static uint16_t AT24CXX_GetDevAddr(u16 mem_addr)
{
	if (EE_TYPE > AT24C16)
	{
		return (uint16_t)(AT24CXX_BASE_ADDR << 1);
	}
	return (uint16_t)((AT24CXX_BASE_ADDR | (mem_addr >> 8)) << 1);
}

static uint16_t AT24CXX_GetMemAddr(u16 mem_addr)
{
	if (EE_TYPE > AT24C16)
	{
		return mem_addr;
	}
	return (uint16_t)(mem_addr & 0xFF);
}

static uint16_t AT24CXX_GetMemAddrSize(void)
{
	return (EE_TYPE > AT24C16) ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
}

//初始化I2C接口
void AT24CXX_Init(void)
{
	(void)HAL_I2C_IsDeviceReady(AT24CXX_I2C, AT24CXX_GetDevAddr(0), 3, 100);
}
//在AT24CXX指定地址读出一个数据
//ReadAddr:开始读数的地址  
//返回值  :读到的数据
u8 AT24CXX_ReadOneByte(u16 ReadAddr)
{  				  
	u8 temp = 0xFF;
	uint16_t dev_addr = AT24CXX_GetDevAddr(ReadAddr);
	uint16_t mem_addr = AT24CXX_GetMemAddr(ReadAddr);
	uint16_t mem_addr_size = AT24CXX_GetMemAddrSize();

	(void)HAL_I2C_Mem_Read(AT24CXX_I2C, dev_addr, mem_addr, mem_addr_size, &temp, 1, 100);
	return temp;
}
//在AT24CXX指定地址写入一个数据
//WriteAddr  :写入数据的目的地址    
//DataToWrite:要写入的数据
u8 AT24CXX_WriteOneByte(u16 WriteAddr, u8 DataToWrite)
{
    uint16_t dev_addr = AT24CXX_GetDevAddr(WriteAddr);
    uint16_t mem_addr = AT24CXX_GetMemAddr(WriteAddr);
    uint16_t mem_addr_size = AT24CXX_GetMemAddrSize();

    // 1. 发送写入命令
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(AT24CXX_I2C, dev_addr, mem_addr, mem_addr_size, &DataToWrite, 1, 100);

    // 2. 使用固定延时，确保EEPROM有足够时间完成内部操作
    // AT24C02需要5-10ms的写入时间
    HAL_Delay(10);

    // 返回写入状态
    return (status == HAL_OK) ? 0 : 1;
}
//在AT24CXX里面的指定地址开始写入长度为Len的数据
//该函数用于写入16bit或者32bit的数据.
//WriteAddr  :开始写入的地址  
//DataToWrite:数据数组首地址
//Len        :要写入数据的长度2,4
u8 AT24CXX_WriteLenByte(u16 WriteAddr,u32 DataToWrite,u8 Len)
{
    u8 t, result = 0;
    for(t=0;t<Len;t++)
    {
        // 写入顺序：高位在前，低位在后
        // 与AT24CXX_ReadLenByte的读取顺序匹配
        if(AT24CXX_WriteOneByte(WriteAddr+t,(DataToWrite>>((Len-t-1)*8))&0xff) != 0)
        {
            result = 1;
        }
    }            
    return result;
}

//在AT24CXX里面的指定地址开始读出长度为Len的数据
//该函数用于读出16bit或者32bit的数据.
//ReadAddr   :开始读出的地址 
//返回值     :数据
//Len        :要读出数据的长度2,4
u32 AT24CXX_ReadLenByte(u16 ReadAddr,u8 Len)
{
    u8 t;
    u32 temp=0;
    for(t=0;t<Len;t++)
    {
        temp<<=8;
        temp+=AT24CXX_ReadOneByte(ReadAddr+t);
    }
    return temp;                         
}
//检查AT24CXX是否正常
//这里用了24XX的最后一个地址(255)来存储标志字.
//如果用其他24C系列,这个地址要修改
//返回1:检测失败
//返回0:检测成功
u8 AT24CXX_Check(void)
{
	u8 temp;
	temp=AT24CXX_ReadOneByte(255);       //避免每次开机都写AT24CXX			   
	if(temp==0X55)return 0;	   
	else                                 //排除第一次初始化的情况
	{
		AT24CXX_WriteOneByte(255,0X55);
	    temp=AT24CXX_ReadOneByte(255);	 //读取地址255处的数据  
		if(temp==0X55)return 0;
	}
	return 1;							  
}

//在AT24CXX里面的指定地址开始读出指定个数的数据
//ReadAddr :开始读出的地址 对24c02为0~255
//pBuffer  :数据数组首地址
//NumToRead:要读出数据的个数
void AT24CXX_Read(u16 ReadAddr,u8 *pBuffer,u16 NumToRead)
{
	uint16_t dev_addr = AT24CXX_GetDevAddr(ReadAddr);
	uint16_t mem_addr = AT24CXX_GetMemAddr(ReadAddr);
	uint16_t mem_addr_size = AT24CXX_GetMemAddrSize();

	if (NumToRead == 0) return;
	(void)HAL_I2C_Mem_Read(AT24CXX_I2C, dev_addr, mem_addr, mem_addr_size, pBuffer, NumToRead, 200);
}  
//在AT24CXX里面的指定地址开始写入指定个数的数据
//WriteAddr :开始写入的地址 对24c02为0~255
//pBuffer   :数据数组首地址
//NumToWrite:要写入数据的个数
void AT24CXX_Write(u16 WriteAddr,u8 *pBuffer,u16 NumToWrite)
{
	while(NumToWrite--)
	{
		AT24CXX_WriteOneByte(WriteAddr,*pBuffer);
		WriteAddr++;
		pBuffer++;
	}
}

