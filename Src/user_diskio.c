/* USER CODE BEGIN Header */
/**
 ******************************************************************************
  * @file    user_diskio.c
  * @brief   This file includes a diskio driver skeleton to be completed by the user.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
 /* USER CODE END Header */

#ifdef USE_OBSOLETE_USER_CODE_SECTION_0
/*
 * Warning: the user section 0 is no more in use (starting from CubeMx version 4.16.0)
 * To be suppressed in the future.
 * Kept to ensure backward compatibility with previous CubeMx versions when
 * migrating projects.
 * User code previously added there should be copied in the new user sections before
 * the section contents can be deleted.
 */
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */
#endif

/* USER CODE BEGIN DECL */

/* Includes ------------------------------------------------------------------*/
#include <string.h>
#include "ff_gen_drv.h"
#include "w25qxx.h"
#include "cmsis_os.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define LOGICAL_SECTOR_SIZE     512
#define PHYSICAL_SECTOR_SIZE    4096
#define LOGICAL_SECTORS_PER_PHYSICAL 8  // 4096/512 = 8
#define TOTAL_PHYSICAL_SECTORS  4096    // W25Q128: 16MB / 4KB
#define TOTAL_LOGICAL_SECTORS   (TOTAL_PHYSICAL_SECTORS * LOGICAL_SECTORS_PER_PHYSICAL) // 32768

/* Private variables ---------------------------------------------------------*/
/* Disk status */
static volatile DSTATUS Stat = STA_NOINIT;
static uint8_t sector_buffer[PHYSICAL_SECTOR_SIZE];  // 4KB缓冲区用于读-改-写
extern osMutexId_t myMutexW25Q128Handle;

/* USER CODE END DECL */

/* Private function prototypes -----------------------------------------------*/
DSTATUS USER_initialize (BYTE pdrv);
DSTATUS USER_status (BYTE pdrv);
DRESULT USER_read (BYTE pdrv, BYTE *buff, DWORD sector, UINT count);
#if _USE_WRITE == 1
  DRESULT USER_write (BYTE pdrv, const BYTE *buff, DWORD sector, UINT count);
#endif /* _USE_WRITE == 1 */
#if _USE_IOCTL == 1
  DRESULT USER_ioctl (BYTE pdrv, BYTE cmd, void *buff);
#endif /* _USE_IOCTL == 1 */

Diskio_drvTypeDef  USER_Driver =
{
  USER_initialize,
  USER_status,
  USER_read,
#if  _USE_WRITE
  USER_write,
#endif  /* _USE_WRITE == 1 */
#if  _USE_IOCTL == 1
  USER_ioctl,
#endif /* _USE_IOCTL == 1 */
};

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Initializes a Drive
  * @param  pdrv: Physical drive number (0..)
  * @retval DSTATUS: Operation status
  */
DSTATUS USER_initialize (
	BYTE pdrv           /* Physical drive nmuber to identify the drive */
)
{
  /* USER CODE BEGIN INIT */
    W25QXX_Init();
    
    // 验证Flash ID
    u16 flash_id = W25QXX_ReadID();
    if (flash_id == W25Q128 || flash_id == W25Q64 || flash_id == W25Q256) {
        Stat = 0;  // 磁盘就绪
    } else {
        Stat = STA_NOINIT;  // 初始化失败
    }
    
    return Stat;
  /* USER CODE END INIT */
}

/**
  * @brief  Gets Disk Status
  * @param  pdrv: Physical drive number (0..)
  * @retval DSTATUS: Operation status
  */
DSTATUS USER_status (
	BYTE pdrv       /* Physical drive number to identify the drive */
)
{
  /* USER CODE BEGIN STATUS */
    return Stat;  // 返回当前磁盘状态
  /* USER CODE END STATUS */
}

/**
  * @brief  Reads Sector(s)
  * @param  pdrv: Physical drive number (0..)
  * @param  *buff: Data buffer to store read data
  * @param  sector: Sector address (LBA)
  * @param  count: Number of sectors to read (1..128)
  * @retval DRESULT: Operation result
  */
DRESULT USER_read (
	BYTE pdrv,      /* Physical drive nmuber to identify the drive */
	BYTE *buff,     /* Data buffer to store read data */
	DWORD sector,   /* Sector address in LBA */
	UINT count      /* Number of sectors to read */
)
{
  /* USER CODE BEGIN READ */
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    
    osMutexAcquire(myMutexW25Q128Handle, osWaitForever);
    
    uint32_t read_addr = sector * LOGICAL_SECTOR_SIZE;
    uint32_t read_len = count * LOGICAL_SECTOR_SIZE;
    
    W25QXX_Read(buff, read_addr, read_len);
    
    osMutexRelease(myMutexW25Q128Handle);
    
    return RES_OK;
  /* USER CODE END READ */
}

/**
  * @brief  Writes Sector(s)
  * @param  pdrv: Physical drive number (0..)
  * @param  *buff: Data to be written
  * @param  sector: Sector address (LBA)
  * @param  count: Number of sectors to write (1..128)
  * @retval DRESULT: Operation result
  */
#if _USE_WRITE == 1
DRESULT USER_write (
	BYTE pdrv,          /* Physical drive nmuber to identify the drive */
	const BYTE *buff,   /* Data to be written */
	DWORD sector,       /* Sector address in LBA */
	UINT count          /* Number of sectors to write */
)
{
  /* USER CODE BEGIN WRITE */
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    
    osMutexAcquire(myMutexW25Q128Handle, osWaitForever);
    
    for (UINT i = 0; i < count; i++) {
        DWORD current_sector = sector + i;
        
        // 计算物理扇区号和偏移
        uint32_t physical_sector = current_sector / LOGICAL_SECTORS_PER_PHYSICAL;
        uint32_t offset_in_physical = (current_sector % LOGICAL_SECTORS_PER_PHYSICAL) * LOGICAL_SECTOR_SIZE;
        uint32_t physical_addr = physical_sector * PHYSICAL_SECTOR_SIZE;
        
        // 读取整个物理扇区到缓冲区
        W25QXX_Read(sector_buffer, physical_addr, PHYSICAL_SECTOR_SIZE);
        
        // 修改缓冲区中对应的512字节
        memcpy(sector_buffer + offset_in_physical, buff + i * LOGICAL_SECTOR_SIZE, LOGICAL_SECTOR_SIZE);
        
        // 擦除物理扇区
        W25QXX_Erase_Sector(physical_sector);
        
        // 写回整个物理扇区
        W25QXX_Write(sector_buffer, physical_addr, PHYSICAL_SECTOR_SIZE);
    }
    
    osMutexRelease(myMutexW25Q128Handle);
    
    return RES_OK;
  /* USER CODE END WRITE */
}
#endif /* _USE_WRITE == 1 */

/**
  * @brief  I/O control operation
  * @param  pdrv: Physical drive number (0..)
  * @param  cmd: Control code
  * @param  *buff: Buffer to send/receive control data
  * @retval DRESULT: Operation result
  */
#if _USE_IOCTL == 1
DRESULT USER_ioctl (
	BYTE pdrv,      /* Physical drive nmuber (0..) */
	BYTE cmd,       /* Control code */
	void *buff      /* Buffer to send/receive control data */
)
{
  /* USER CODE BEGIN IOCTL */
    DRESULT res = RES_ERROR;
    
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    
    switch (cmd) {
        case CTRL_SYNC:
            // Flash写入是同步的，无需额外操作
            res = RES_OK;
            break;
            
        case GET_SECTOR_COUNT:
            *(DWORD*)buff = TOTAL_LOGICAL_SECTORS;
            res = RES_OK;
            break;
            
        case GET_SECTOR_SIZE:
            *(WORD*)buff = LOGICAL_SECTOR_SIZE;
            res = RES_OK;
            break;
            
        case GET_BLOCK_SIZE:
            *(DWORD*)buff = LOGICAL_SECTORS_PER_PHYSICAL;  // 擦除块大小
            res = RES_OK;
            break;
            
        default:
            res = RES_PARERR;
            break;
    }
    
    return res;
  /* USER CODE END IOCTL */
}
#endif /* _USE_IOCTL == 1 */

