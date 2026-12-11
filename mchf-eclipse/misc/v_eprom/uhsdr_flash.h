/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*-  */
/**
  ******************************************************************************
  * @file    EEPROM_Emulation/inc/eeprom.h
  * @author  MCD Application Team
   * @version V1.0.0
  * @date    10-October-2011
  * @brief   This file contains all the functions prototypes for the EEPROM
  *          emulation firmware library.
  ******************************************************************************
  * @attention
  *
  * THE PRESENT FIRMWARE WHICH IS FOR GUIDANCE ONLY AIMS AT PROVIDING CUSTOMERS
  * WITH CODING INFORMATION REGARDING THEIR PRODUCTS IN ORDER FOR THEM TO SAVE
  * TIME. AS A RESULT, STMICROELECTRONICS SHALL NOT BE HELD LIABLE FOR ANY
  * DIRECT, INDIRECT OR CONSEQUENTIAL DAMAGES WITH RESPECT TO ANY CLAIMS ARISING
  * FROM THE CONTENT OF SUCH FIRMWARE AND/OR THE USE MADE BY CUSTOMERS OF THE
  * CODING INFORMATION CONTAINED HEREIN IN CONNECTION WITH THEIR PRODUCTS.
  *
  * <h2><center>&copy; COPYRIGHT 2011 STMicroelectronics</center></h2>
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __UHSDR_FLASH_H
#define __UHSDR_FLASH_H

/* Exported constants --------------------------------------------------------*/
#if defined(STM32F4) || defined(STM32F7)
    /* Define the size of the sectors to be used */
    #define PAGE_SIZE               ((uint32_t)0x4000)  /* Page size = 16KByte */


    /* EEPROM start address in Flash */
    #define EEPROM_START_ADDRESS  ((uint32_t)0x08008000) /* EEPROM emulation start address:
                                                            from sector2 : after 32KByte of used
                                                            Flash memory */
    #define PAGE0_ID               FLASH_SECTOR_2
    #define PAGE1_ID               FLASH_SECTOR_3
#elif defined(STM32H7) && defined(PMR171_BOARD)
    /* PMR-171: sector 0 is the stock bootloader, 1-9 this firmware, 10-13 free,
     * 14-15 the unit's own config and calibration. The store uses sectors 10 and 11
     * (12-13 stay spare). Sector ids here count across both banks (0-15);
     * Flash_Erase maps them to bank and sector. */
    #define PAGE_SIZE               ((uint32_t)0x20000)  /* Page size = 128KByte */
    #define EEPROM_START_ADDRESS    ((uint32_t)0x08140000) /* sector 10 = bank 2 sector 2 */
    #define PAGE0_ID                10
    #define PAGE1_ID                11
    /* the only flash the firmware may ever erase or program: sectors 10-13,
     * pmr171_flash_guard.h */
    /* the stock bootloader is sector 0 only */
    #define BOOTLOADER_SCAN_END     ((uint32_t)0x08020000)
#elif defined(STM32H7)
    /* Define the size of the sectors to be used */
    #define PAGE_SIZE               (uint32_t)0x20000  /* Page size = 128KByte */
    /* EEPROM start address in Flash */
    #define EEPROM_START_ADDRESS  ((uint32_t)0x08020000) /* EEPROM emulation start address:
                                                            from sector1 : after 128KByte of used
                                                            Flash memory */
    #define PAGE0_ID               FLASH_SECTOR_1
    #define PAGE1_ID               FLASH_SECTOR_2
#endif

#if defined(PMR171_BOARD) && !defined(STM32H7)
    #error "PMR171_BOARD needs an STM32H7 build"
#endif

/* bootloader version strings are searched for below this address */
#ifndef BOOTLOADER_SCAN_END
    #define BOOTLOADER_SCAN_END     EEPROM_START_ADDRESS
#endif


uint16_t Flash_Init();
uint16_t Flash_ReadVariable(uint16_t addr, uint16_t* value);
uint16_t Flash_WriteVariable(uint16_t addr, uint16_t value);
#ifdef PMR171_BOARD
/* store-v2-fix 5: a save's settings held from Begin and written at End, up to six a store word */
void Pmr171Flash_SaveBegin(void);
uint16_t Pmr171Flash_SaveEnd(void);
#endif
uint16_t Flash_UpdateVariable(uint16_t addr, uint16_t value);
#if defined(PMR171_BOARD)
/* the channel store's writers, sectors 12-13 only: 0 ok, -1 refused or failed */
int Pmr171Flash_ChanProgram(uint32_t addr, const uint32_t* words);   /* one 32-byte flash word */
int Pmr171Flash_ChanErase(uint32_t sector);
uint32_t Pmr171Flash_FreeSlots(void);   /* settings a save may write now: 0 no store or read only */
/* store-v2: the old settings page (sectors 10-11), read only, for the migration */
int Pmr171Flash_V1Setting(uint16_t id, uint16_t* value);   /* 1 found */
int Pmr171Flash_V1Key(uint8_t slot, uint8_t rec[48]);       /* 1 present, 0 empty, -1 none */
int Pmr171Flash_ChanReadable(uint32_t addr);   /* 1: the flash word reads without a bus fault or double ECC error */
int Pmr171Flash_Readable(uint32_t addr, uint32_t len);   /* 1: every flash word in sectors 10-14 reads; read only */
/* Key slots 0-3, a 48-byte record each (firmware/keyslot): Get 1 present, 0 empty,
 * -1 bad slot or no store; Put (rec NULL or rec[0] 0: clear) 0 or -1. */
int Pmr171Flash_KeyGet(uint8_t slot, uint8_t rec[48]);
int Pmr171Flash_KeyPut(uint8_t slot, const uint8_t rec[48]);
uint32_t Pmr171Flash_EccCount(void);           /* bank-2 ECC flags found and cleared */
#endif

#endif /* __UHSDR_FLASH_H */

/******************* (C) COPYRIGHT 2011 STMicroelectronics *****END OF FILE****/
