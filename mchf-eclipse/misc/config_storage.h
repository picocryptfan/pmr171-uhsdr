/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*-  */
/************************************************************************************
**                                                                                 **
**                               mcHF QRP Transceiver                              **
**                             K Atanassov - M0NKA 2014                            **
**                                                                                 **
**---------------------------------------------------------------------------------**
**                                                                                 **
**  File name:                                                                     **
**  Description:                                                                   **
**  Last Modified:                                                                 **
**  Licence:        GNU GPLv3                                                      **
************************************************************************************/
#ifndef __CONFIG_STORAGE_H
#define __CONFIG_STORAGE_H

/* Max variables number: ids 0 to NB_OF_VAR - 1 survive a page transfer */
#if defined(PMR171_BOARD)
// PMR-171: virtual addresses 0xAA01-0xADFF, at most 1023 records (plus 2 marks) of a page's 4096 slots
#define NB_OF_VAR               (0x3ff)
#else
#define NB_OF_VAR               (0x1ff)
#endif


void ConfigStorage_Init();

uint16_t ConfigStorage_ReadVariable(uint16_t addr, uint16_t *value);
uint16_t ConfigStorage_WriteVariable(uint16_t addr, uint16_t value);

#ifndef PMR171_BOARD // the serial EEPROM holds the stock's calibration: no writes on the PMR-171
void ConfigStorage_CopyFlash2Serial(void);
#endif // !PMR171_BOARD
void ConfigStorage_CopySerial2Flash(void);

void ConfigStorage_CopySerial2RAMCache();
#ifndef PMR171_BOARD // the serial EEPROM holds the stock's calibration: no writes on the PMR-171
uint16_t ConfigStorage_CopyRAMCache2Serial();
#endif // !PMR171_BOARD

#ifndef PMR171_BOARD // the serial EEPROM holds the stock's calibration: no writes on the PMR-171
uint16_t ConfigStorage_CopyArray2Serial(uint32_t Addr, const uint8_t *buffer, uint16_t length);
#endif // !PMR171_BOARD
void ConfigStorage_CopySerial2Array(uint32_t Addr, uint8_t *buffer, uint16_t length);

#endif
