/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*-  */
/**
  ******************************************************************************
  * @file    EEPROM_Emulation/src/eeprom.c
  * @author  MCD Application Team
  * @version V1.0.0
  * @date    10-October-2011
  * @brief   This file provides all the EEPROM emulation firmware functions.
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

/** @addtogroup EEPROM_Emulation
  * @{
  */

/* Includes ------------------------------------------------------------------*/
#include "uhsdr_mcu.h"
#include "config_storage.h"
/* Device voltage range supposed to be [2.7V to 3.6V], the operation will
       be done by word  */
#define VOLTAGE_RANGE           VOLTAGE_RANGE_3

/* Pages 0 and 1 base and end addresses */
#define PAGE0_BASE_ADDRESS    ((uint32_t)(EEPROM_START_ADDRESS + 0x0000))
#define PAGE0_END_ADDRESS     ((uint32_t)(EEPROM_START_ADDRESS + (PAGE_SIZE - 1)))

#define PAGE1_BASE_ADDRESS    ((uint32_t)(EEPROM_START_ADDRESS + PAGE_SIZE))
#define PAGE1_END_ADDRESS     ((uint32_t)(EEPROM_START_ADDRESS + (2 * PAGE_SIZE - 1)))

/* Used Flash pages for EEPROM emulation */
#define PAGE0                  ((uint16_t)0x0000)
#define PAGE1                 ((uint16_t)0x0001)

/* No valid page define */
#define NO_VALID_PAGE         ((uint16_t)0x00AB)

/* Page status definitions */
#define ERASED                ((uint16_t)0xFFFF)     /* Page is empty */
#define RECEIVE_DATA          ((uint16_t)0xEEEE)     /* Page is marked to receive data */
#define VALID_PAGE            ((uint16_t)0x0000)     /* Page containing valid data */

/* Valid pages in read and write defines */
#define READ_FROM_VALID_PAGE  ((uint8_t)0x00)
#define RECEIVE_WRITE_PAGE   ((uint8_t)0x01)
#define WRITE_TO_VALID_PAGE   ((uint8_t)0x02)


/* Page full define */
#define PAGE_FULL             ((uint8_t)0x80)


// Common
#ifndef USE_HAL_DRIVER
    #define USE_HAL_DRIVER
#endif
#include "uhsdr_board.h"
#ifdef STM32F7
#include "stm32f7xx_hal_flash_ex.h"
#elif defined(STM32H7)
#include "stm32h7xx_hal_flash_ex.h"
#elif defined(STM32F4)
#include "stm32f4xx_hal_flash_ex.h"
#endif
/* Includes ------------------------------------------------------------------*/
#include "uhsdr_flash.h"
#if defined(PMR171_BOARD)
#include "pmr171_flash_guard.h"
void Pmr171Fault_WdgKick(void);   /* pmr171_fault.c: the IWDG refresh, thread mode only */
#endif

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define VAR_ADDR_START  (0xAA01)
// this value is required to remain unchanged in order to not break existing mcHF flash configuration
// readings. It is otherwise just an arbitrary number.

/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/

#if !defined(PMR171_BOARD)
/* Global variable used to store variable value in read sequence */
static uint16_t DataVar = 0;

/* Virtual address defined by the user: 0xFFFF value is prohibited */

/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/
static HAL_StatusTypeDef Flash_Format();
static uint16_t Flash_FindPage(uint8_t Operation);
static uint16_t Flash_WriteVariableToPage(uint16_t VirtAddress, uint16_t Data, uint8_t pageType);
static uint16_t Flash_PageTransfer(uint16_t VirtAddress);
#endif


#if defined(PMR171_BOARD)
/* Flash_Erase and Flash_Program are this firmware's only flash writers; both go
 * through the guard in pmr171_flash_guard.h, which refuses anything outside
 * sectors 10-13: sector 0 (stock bootloader), 1-9 (this firmware) and 14-15
 * (the unit's calibration) can never be erased or written. */
#define PMR171_SECTORS_PER_BANK ((FLASH_BANK2_BASE - FLASH_BANK1_BASE) / FLASH_SECTOR_SIZE) /* 8 */

/* read by tools/check-pmr171-layout.sh: where the store and the guard's window are */
/* its own section, kept by linker/arm-gcc-link_h7_pmr171.ld through --gc-sections */
const uint32_t pmr171_flash_layout[4] __attribute__((used, section(".pmr171_layout"))) =
{
    PAGE0_BASE_ADDRESS, PAGE1_END_ADDRESS + 1,
    PMR171_FLASH_WRITABLE_START, PMR171_FLASH_WRITABLE_END
};
#endif

#if defined(PMR171_BOARD)
static volatile uint32_t pmr171_ecc_seen;
/* Bank 2's ECC flags, left by any read the ECC corrected or could not: the HAL's
 * wait counts them as errors, so each program, erase and probe clears them first. */
static void pmr171_ecc_clear(void)
{
    const uint32_t sr = FLASH->SR2 & (FLASH_SR_SNECCERR | FLASH_SR_DBECCERR);
    if (sr != 0)
    {
        pmr171_ecc_seen++;
        FLASH->CCR2 = ((sr & FLASH_SR_SNECCERR) ? FLASH_CCR_CLR_SNECCERR : 0)
                    | ((sr & FLASH_SR_DBECCERR) ? FLASH_CCR_CLR_DBECCERR : 0);
    }
}

/* HAL 1.2.0's HAL_FLASH_Unlock writes the keys only when both banks are locked: with one
 * left unlocked (by what ran before us: a guess) it unlocks neither, and every erase and
 * program of bank 2 fails, the config store's first (store 0x05). Bank 2 is unlocked on its
 * own here; HAL_FLASH_Lock still locks both. */
static uint32_t pmr171_unlock_seen;   /* bit 0 CR1, bit 1 CR2 locked before; bit 2 CR2 locked after */
static void pmr171_flash_unlock(void)
{
    const uint32_t before = ((FLASH->CR1 & FLASH_CR_LOCK) ? 1u : 0u) | ((FLASH->CR2 & FLASH_CR_LOCK) ? 2u : 0u);
    (void)HAL_FLASHEx_Unlock_Bank2();
    pmr171_unlock_seen = before | ((FLASH->CR2 & FLASH_CR_LOCK) ? 4u : 0u);
}
/* Read over SWD by the diag row: [0] Flash_Init's result (low 16, 0 ok) | the unlock bits
 * above << 16; [1] the last save's result (low 16, 0 ok) | saves since start << 16;
 * [2] the first failed flash step since start (PMR171_ST_*, 0 none) | where << 8 (the flash word's index
 * from sector 10 for a program, the sector for an erase); [3] bank 2's error bits then
 * (SR2's, at their own places) | the HAL's error code for bank 2 >> 12 (bits 0-8). */
volatile uint32_t pmr171_store_state[4] __attribute__((used)) = { 0xFFFFu, 0xFFFFu, 0u, 0u };

/* HAL 1.2.0's FLASH_WaitForLastOperation waited only while BSY, QW and WBNE were all set, which
 * they never are together: it returned with the operation still running and cleared PG under
 * it (the store's first boot on the radio, 1 Dec 2026, stopped after one flash word). The HAL
 * is fixed too; the store still waits for bank 2 itself, before and after each erase and
 * program, and keeps the step and error bits of the last failure. */
enum
{
    PMR171_ST_LOCKED = 1, PMR171_ST_GUARD, PMR171_ST_ERASE, PMR171_ST_ERASE_BUSY,
    PMR171_ST_NOT_BLANK, PMR171_ST_PROGRAM, PMR171_ST_PROGRAM_BUSY, PMR171_ST_READBACK,
    PMR171_ST_REISSUE,                        /* store-13: read back erased throughout, issued once more */
    PMR171_ST_STALE,                          /* store-14: read back erased throughout though the HAL saw EOP */
};
extern FLASH_ProcessTypeDef pFlash;            /* the HAL's: its last error code */
extern volatile uint32_t pmr171_hal_sr2;       /* the HAL's: SR2 as its bank 2 program wait ended (store-14) */
#ifndef PMR171_FLASH_SR2
#define PMR171_FLASH_SR2() (FLASH->SR2)
#endif
#define PMR171_SR_BUSY (FLASH_SR_BSY | FLASH_SR_WBNE | FLASH_SR_QW)
#define PMR171_SR_ERRS (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR | FLASH_SR_INCERR \
                        | FLASH_SR_OPERR | FLASH_SR_RDPERR | FLASH_SR_RDSERR | FLASH_SR_SNECCERR \
                        | FLASH_SR_DBECCERR)
#define PMR171_WAIT_MAX 0x10000000u            /* polls: seconds, past a sector erase's longest */

static bool pmr171_tab_stale = true;   /* pf2-fix: set by every program and erase, see pmr171_tab_get */
static uint8_t pmr171_tab_page = 0xFF;  /* the page the table holds; 0xFF none (pf2-fix-2: set so by every erase) */

static bool pmr171_flash_idle(void)
{
    for (uint32_t n = 0; n < PMR171_WAIT_MAX; n++)
    {
        if ((PMR171_FLASH_SR2() & PMR171_SR_BUSY) == 0)
        {
            return true;
        }
    }
    return false;
}

/* [2]-[3] keep the first failure since start: a later failure or a note never covers it
 * (store-12: the channel import's read-back failure hid Flash_Init's). A note (a read-back
 * passed on a later read, or with the program's end seen late) is kept over nothing, and only
 * a failure replaces it: a later note never does (store-review-3). */
#define PMR171_RB_PASSED   (1u << 30)
#define PMR171_RB_LATE     (1u << 31)
static void pmr171_keep(uint32_t f, uint32_t e)
{
    const uint32_t cur = pmr171_store_state[2];
    if ((cur & 0xFFu) == 0 || ((cur & PMR171_RB_PASSED) && !(f & PMR171_RB_PASSED)))
    {
        pmr171_store_state[2] = f;
        pmr171_store_state[3] = e;
    }
}

/* hal_err: the HAL's error code, read by Flash_Erase or Flash_Program (the only functions
 * the layout check lets touch pFlash), 0 when the HAL call returned OK */
static HAL_StatusTypeDef pmr171_flash_fail(uint32_t step, uint32_t where, uint32_t sr, uint32_t hal_err)
{
    pmr171_keep(step | (where & 0x3FFFu) << 8, (sr & PMR171_SR_ERRS) | ((hal_err >> 12) & 0x1FFu));
    return HAL_ERROR;
}

/* before an erase or program: bank 2 unlocked and idle, and no error bits left over */
static HAL_StatusTypeDef pmr171_flash_ready(uint32_t busy, uint32_t where)
{
    if (FLASH->CR2 & FLASH_CR_LOCK)
    {
        return pmr171_flash_fail(PMR171_ST_LOCKED, where, 0, 0u);
    }
    if (!pmr171_flash_idle())
    {
        return pmr171_flash_fail(busy, where, FLASH->SR2, 0u);
    }
    pmr171_ecc_clear();
    FLASH->CR2 &= ~(FLASH_CR_SER | FLASH_CR_SNB);   /* parity-fix-2: an erase's bits, if one ended without clearing them */
    const uint32_t sr = FLASH->SR2 & PMR171_SR_ERRS;
    if (sr != 0)
    {
        FLASH->CCR2 = sr;                      /* the clear bits sit where the flags do */
        __DSB();
    }
    return HAL_OK;
}

/* after one: waits for bank 2 to finish, then takes its error bits */
static HAL_StatusTypeDef pmr171_flash_done(HAL_StatusTypeDef hal, uint32_t hal_err, uint32_t step, uint32_t busy, uint32_t where)
{
    if (!pmr171_flash_idle())
    {
        return pmr171_flash_fail(busy, where, FLASH->SR2, 0u);
    }
    const uint32_t sr = FLASH->SR2 & PMR171_SR_ERRS;
    if (sr != 0)
    {
        FLASH->CCR2 = sr;
        __DSB();
    }
    return hal != HAL_OK || sr != 0 ? pmr171_flash_fail(step, where, sr, hal != HAL_OK ? hal_err : 0u) : HAL_OK;
}
uint32_t Pmr171Flash_EccCount(void)
{
    return pmr171_ecc_seen;
}
#endif

HAL_StatusTypeDef Flash_Erase(uint32_t sector)
{
#if defined(PMR171_BOARD)
// sector counts across both banks here (0-15, 128 KB each); with the banks
// swapped, bank 2's sectors would sit at bank 1's addresses, so refuse then too
if ((FLASH->OPTCR & FLASH_OPTCR_SWAP_BANK) != 0
    || !pmr171_flash_sector_writable(sector))
{
    return pmr171_flash_fail(PMR171_ST_GUARD, sector, 0, 0u);
}
if (pmr171_flash_ready(PMR171_ST_ERASE_BUSY, sector) != HAL_OK)
{
    return HAL_ERROR;
}
#endif
FLASH_EraseInitTypeDef flashEraseOp;
uint32_t sectorError = 0;

flashEraseOp.Sector = sector;
flashEraseOp.NbSectors = 1;
flashEraseOp.VoltageRange = VOLTAGE_RANGE;
flashEraseOp.TypeErase = FLASH_TYPEERASE_SECTORS;

#if defined(STM32H7) && defined(PMR171_BOARD)
flashEraseOp.Banks = sector < PMR171_SECTORS_PER_BANK ? FLASH_BANK_1 : FLASH_BANK_2;
flashEraseOp.Sector = sector % PMR171_SECTORS_PER_BANK;
#elif defined(STM32H7)
flashEraseOp.Banks = FLASH_BANK_1;
#endif

#if defined(PMR171_BOARD)
Pmr171Fault_WdgKick();            /* a sector erase takes seconds: a full time-out each side */
const HAL_StatusTypeDef hal = HAL_FLASHEx_Erase(&flashEraseOp, &sectorError);
Pmr171Fault_WdgKick();
return pmr171_flash_done(hal, hal != HAL_OK ? pFlash.ErrorCode : 0u, PMR171_ST_ERASE, PMR171_ST_ERASE_BUSY, sector);
#else
return HAL_FLASHEx_Erase(&flashEraseOp, &sectorError);
#endif

}
/**
 * This code encapsulates the former direct use of mapping table
 * Since we never used the mapping table except for mapping to an offset,
 * we now use code to convert the id (start from 0) to addresses  (starting from VAR_ADDR_START)
 * This allows full backward compatibility of stored settings.
 */
uint16_t Flash_GetVirtAddrForId(uint16_t id) {
    return VAR_ADDR_START + id;
}

#if defined(PMR171_BOARD)
/* The PMR-171 store (STM32H743). The H7 programs flash 32 bytes at a time (a
 * flash word, with its own ECC) and a flash word that is not erased can't be
 * programmed again, so here every flash word is programmed once between
 * erases, always whole and aligned. Each page (sector 10 or 11) holds:
 *   flash word 0     the receive mark, programmed when the page starts to fill
 *   flash word 1     the valid mark, programmed once the page holds the store
 *   flash word 2..   one variable each: word 0 = virtaddr << 16 | value,
 *                    word 1 = its complement, words 2-7 = 0
 * A page is receiving only if flash word 0 is exactly the receive mark and
 * flash word 1 is blank, and valid only if both marks are exact (a receive
 * mark with anything else in flash word 1 is a finished copy whose valid mark
 * was torn by a power loss, and is copied again); anything else
 * (stock code left by a stick install, a torn erase) is formatted. A transfer
 * fills the new page, erases the old one and only then marks the new one
 * valid, so a power loss at any step leaves one complete copy. */
#define PMR171_FW_BYTES     32u
#define PMR171_FW_WORDS     8u
#define PMR171_SLOT_FIRST   2u
#define PMR171_SLOTS        (PAGE_SIZE / PMR171_FW_BYTES)   /* 4096 a page, 4094 for variables */

static const uint32_t pmr171_mark_receive[PMR171_FW_WORDS] =
{
    0x31373150, 0x726F7473, 0x76636572, 0x00000001,     /* "P171" "stor" "recv", layout 1 */
    0xCEC8CEAF, 0x8D908B8C, 0x899C9A8D, 0xFFFFFFFE
};
static const uint32_t pmr171_mark_valid[PMR171_FW_WORDS] =
{
    0x31373150, 0x726F7473, 0x64696C61, 0x00000001,     /* "P171" "stor" "alid", layout 1 */
    0xCEC8CEAF, 0x8D908B8C, 0x9B96939E, 0xFFFFFFFE
};

/* in order of trust; DONE: copy complete, the valid mark torn by a power loss */
typedef enum { PMR171_PG_ERASED, PMR171_PG_OTHER, PMR171_PG_RECEIVE, PMR171_PG_DONE, PMR171_PG_VALID } pmr171_page_state_t;

static inline uint32_t pmr171_page_base(uint8_t page)
{
    return page == PAGE0 ? PAGE0_BASE_ADDRESS : PAGE1_BASE_ADDRESS;
}

static inline uint32_t pmr171_slot_addr(uint8_t page, uint32_t slot)
{
    return pmr171_page_base(page) + slot * PMR171_FW_BYTES;
}

static inline const volatile uint32_t* pmr171_flash_ptr(uint32_t addr)
{
    return (const volatile uint32_t*)(uintptr_t)addr;
}

/* The probe (chanstore-review finding 1, chanstore-reread findings 1 and 2): every
 * load of sectors 10-14 goes through it, so a word torn by a power cut (a double
 * ECC error) reads as unreadable instead of a bus fault at every boot. The flash
 * word is loaded with FAULTMASK and BFHFNMIGN set, so a bus fault on it is
 * ignored, then bank 2's double-error flag and the bus fault status say whether
 * it read. The loads can be cached (store-15): FAULTMASK raises the priority to -1, and
 * with MPU_CTRL.HFNMIENA 0 the MPU is off at that priority (ARMv7-M, MPU_CTRL), so the
 * default memory map applies, where 0x08000000 is normal, write-through cacheable memory.
 * A load then allocates its 32-byte line, and a later erase or program (MPU on, region 2
 * not cacheable) doesn't touch it: image Y's read-back read the erased line 0x40000 times.
 * So the lines the loads cover are invalidated right before them and again right after,
 * inside the guard: each load reaches the flash, and no line is left for a later load.
 * The lines are never dirty (write-through, and nothing writes bank 2 through the cache),
 * so an invalidate loses nothing. */
#define PMR171_PROBE_START ((uint32_t)0x08140000)   /* sector 10 */
#define PMR171_PROBE_END   ((uint32_t)0x081E0000)   /* exclusive: sector 14, read only, is the last */

/* why the last read was unreadable: SR2's ECC bits and the bus fault status (CFSR 8-15),
 * each at its own place; kept by the read-back as evidence (rx-readback) */
static uint32_t pmr171_read_why;

/* the host test's cache model sees which lines the guarded loads cover */
#ifndef PMR171_DCACHE_LOADS
#define PMR171_DCACHE_LOADS(addr, nfw) ((void)0)
#endif

/* drops the D-cache lines of nfw flash words from addr (a flash word is one 32-byte line) */
static inline void pmr171_dcache_drop(uint32_t addr, uint32_t nfw)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_InvalidateDCache_by_Addr((uint32_t*)(uintptr_t)addr, (int32_t)(nfw * PMR171_FW_BYTES));
#else
    (void)addr;
    (void)nfw;
#endif
}

/* loads the first per words of each of nfw flash words from addr (any load reads the
 * whole flash word and checks its ECC) under one guard; false: one is unreadable */
static bool pmr171_fw_read_n(uint32_t addr, uint32_t nfw, uint32_t* out, uint32_t per)
{
    if (nfw == 0 || per > PMR171_FW_WORDS || addr < PMR171_PROBE_START || addr >= PMR171_PROBE_END
        || (addr % PMR171_FW_BYTES) != 0 || nfw > (PMR171_PROBE_END - addr) / PMR171_FW_BYTES)
    {
        return false;
    }
    (void)pmr171_flash_idle();                 /* review-pf2: bank 2 idle first, with interrupts on: under FAULTMASK a bank 2
                                                  read would hold every interrupt till an op ends (pf2-fix: erases are inline
                                                  again, so none should be running here; one SR2 read) */
    __disable_fault_irq();
    pmr171_ecc_clear();
    SCB->CFSR = SCB->CFSR & SCB_CFSR_BUSFAULTSR_Msk;
    SCB->CCR |= SCB_CCR_BFHFNMIGN_Msk;
    __DSB();
    __ISB();
    pmr171_dcache_drop(addr, nfw);             /* a line left by an earlier load is stale */
    PMR171_DCACHE_LOADS(addr, nfw);
    const volatile uint32_t* p = pmr171_flash_ptr(addr);
    for (uint32_t f = 0; f < nfw; f++)
    {
        for (uint32_t i = 0; i < per; i++)
        {
            out[f * per + i] = p[f * PMR171_FW_WORDS + i];
        }
    }
    __DSB();
    pmr171_dcache_drop(addr, nfw);             /* leave no line for a later erase or program to outdate */
    SCB->CCR &= ~SCB_CCR_BFHFNMIGN_Msk;
    __DSB();
    __ISB();
    const uint32_t why = (FLASH->SR2 & (FLASH_SR_SNECCERR | FLASH_SR_DBECCERR))
                       | (SCB->CFSR & SCB_CFSR_BUSFAULTSR_Msk);
    const bool bad = (why & (FLASH_SR_DBECCERR | SCB_CFSR_BUSFAULTSR_Msk)) != 0;
    pmr171_read_why = why;
    pmr171_ecc_clear();
    SCB->CFSR = SCB->CFSR & SCB_CFSR_BUSFAULTSR_Msk;
    __enable_fault_irq();
    return !bad;
}

static bool pmr171_fw_read(uint32_t addr, uint32_t out[PMR171_FW_WORDS], uint32_t n)
{
    return pmr171_fw_read_n(addr, 1, out, n);
}

#define PMR171_SCAN_FW 16u   /* flash words per guard in a scan: FAULTMASK held for a few microseconds */

/* an unreadable word equals nothing and is not blank */
static bool pmr171_fw_equals(uint32_t addr, const uint32_t* words)
{
    uint32_t p[PMR171_FW_WORDS];
    if (!pmr171_fw_read(addr, p, PMR171_FW_WORDS))
    {
        return false;
    }
    for (uint32_t i = 0; i < PMR171_FW_WORDS; i++)
    {
        if (p[i] != words[i])
        {
            return false;
        }
    }
    return true;
}

static bool pmr171_fw_blank(uint32_t addr)
{
    uint32_t p[PMR171_FW_WORDS];
    if (!pmr171_fw_read(addr, p, PMR171_FW_WORDS))
    {
        return false;
    }
    for (uint32_t i = 0; i < PMR171_FW_WORDS; i++)
    {
        if (p[i] != 0xFFFFFFFF)
        {
            return false;
        }
    }
    return true;
}

/* The read-back (rx-readback, store-13). On image O's start (1 Dec 2026) the read-back read
 * sector 10's valid mark blank, 4 reads and a re-issue later, yet SWD read it programmed a
 * minute after, with EOP still set in SR2. The HAL clears EOP after its wait, so that program
 * ended after the HAL's wait and the store's had seen bank 2 idle. The guarded loads were
 * cacheable at FAULTMASK, though (store-15, see the probe above), which explains image Y's
 * blank reads; pmr171_fw_read_n now invalidates around them. The read-back still reads again, with bank 2's wait
 * before each read, until the word reads right, up to PMR171_READBACK_TRIES reads (far past a
 * flash word's program time); a word that never does fails and is never programmed again.
 * EOP seen set after the HAL returned is taken and kept: the program ended late. The first
 * bad read is kept in pmr171_store_state, on a failure and on a pass by a later read or with
 * EOP seen late: [2] step 8 | where << 8 | 1 << 22 if unreadable | the first word that
 * differs (0-7) << 23 | the reads made as their bit length (1: one read, n: 2^(n-1) to
 * 2^n - 1, 15: 16384 or more) << 26 | 1 << 30 passed | 1 << 31 EOP seen after the HAL
 * returned; [3] the value read at that word, or, unreadable, SR2's ECC bits and CFSR's bus
 * fault bits (8-15). The words go to *f and *e (0 for a pass on the first read with no late
 * EOP); the caller keeps them. */
#define PMR171_READBACK_TRIES 0x40000u
#define PMR171_RB_UNREADABLE  (1u << 22)
static uint32_t pmr171_rb_reads(uint32_t t)
{
    uint32_t n = 0;
    while (t != 0 && n < 15u)
    {
        n++;
        t >>= 1;
    }
    return n << 26;
}

/* true if bank 2's EOP is set, and clears it: an operation ended after the HAL last looked */
static bool pmr171_eop_take(void)
{
    if ((PMR171_FLASH_SR2() & FLASH_SR_EOP) == 0)
    {
        return false;
    }
    FLASH->CCR2 = FLASH_CCR_CLR_EOP;
    __DSB();
    return true;
}

static HAL_StatusTypeDef pmr171_readback(uint32_t addr, const uint32_t* words, uint32_t where,
                                         uint32_t* f, uint32_t* e)
{
    uint32_t p[PMR171_FW_WORDS];
    uint32_t note = 0, ev = 0, late = 0;
    *f = 0;
    *e = 0;
    for (uint32_t t = 1; t <= PMR171_READBACK_TRIES; t++)
    {
        uint32_t bad, val;
        (void)pmr171_flash_idle();
        late |= pmr171_eop_take() ? PMR171_RB_LATE : 0u;
        if (!pmr171_fw_read(addr, p, PMR171_FW_WORDS))
        {
            bad = PMR171_RB_UNREADABLE;
            val = pmr171_read_why;
        }
        else
        {
            uint32_t i = 0;
            while (i < PMR171_FW_WORDS && p[i] == words[i])
            {
                i++;
            }
            if (i == PMR171_FW_WORDS)
            {
                late |= pmr171_eop_take() ? PMR171_RB_LATE : 0u;
                if (t > 1 || late != 0)
                {
                    *f = PMR171_ST_READBACK | (where & 0x3FFFu) << 8 | note | pmr171_rb_reads(t)
                         | PMR171_RB_PASSED | late;
                    *e = ev;
                }
                return HAL_OK;
            }
            bad = i << 23;
            val = p[i];
        }
        if (t == 1)
        {
            note = bad;
            ev = val;
        }
    }
    late |= pmr171_eop_take() ? PMR171_RB_LATE : 0u;
    *f = PMR171_ST_READBACK | (where & 0x3FFFu) << 8 | note | pmr171_rb_reads(PMR171_READBACK_TRIES) | late;
    *e = ev;
    return HAL_ERROR;
}

/* programs one whole, aligned, still erased flash word, and reads it back */
static HAL_StatusTypeDef Flash_Program(uint32_t toAddress, const uint32_t* words)
{
    static uint32_t buf[PMR171_FW_WORDS] __attribute__((aligned(32)));
    HAL_StatusTypeDef retval = HAL_ERROR;
    const uint32_t where = (toAddress - (FLASH_BANK1_BASE + PAGE0_ID * FLASH_SECTOR_SIZE)) / PMR171_FW_BYTES;
    pmr171_tab_stale = true;   /* pf2-fix: the look-up table rescans what was added */

    // with the banks swapped the window would sit on bank 2's sectors: refuse, as Flash_Erase does
    if ((FLASH->OPTCR & FLASH_OPTCR_SWAP_BANK) != 0
        || (toAddress % PMR171_FW_BYTES) != 0
        || !pmr171_flash_writable(toAddress, PMR171_FW_BYTES))
    {
        return pmr171_flash_fail(PMR171_ST_GUARD, where, 0, 0u);
    }
    if (pmr171_flash_ready(PMR171_ST_PROGRAM_BUSY, where) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (!pmr171_fw_blank(toAddress))
    {
        return pmr171_flash_fail(PMR171_ST_NOT_BLANK, where, 0, 0u);
    }
    for (uint32_t i = 0; i < PMR171_FW_WORDS; i++)
    {
        buf[i] = words[i];
    }
    /* store-13: image O's re-issue went onto a word whose program had not yet ended (EOP left
     * set), so the read-back now waits for the word. A second issue stays for a program that
     * never ran (image N's word 1 read blank over SWD long after): only when the word read
     * erased at word 0 on every read-back read, no EOP came up since the HAL returned (no
     * program ended unseen), bank 2 is idle and the word still reads erased. Its first
     * evidence is kept as step 9 before it is issued, so a failure of the second issue can't
     * lose it; a pass turns that entry into a note. */
    pmr171_hal_sr2 = 0;
    Pmr171Fault_WdgKick();
    const HAL_StatusTypeDef hal = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, toAddress, (uintptr_t)buf);
    const bool hal_eop = (pmr171_hal_sr2 & FLASH_SR_EOP) != 0;
    retval = pmr171_flash_done(hal, hal != HAL_OK ? pFlash.ErrorCode : 0u,
                               PMR171_ST_PROGRAM, PMR171_ST_PROGRAM_BUSY, where);
    if (retval != HAL_OK)
    {
        return retval;
    }
    uint32_t f = 0, e = 0;
    retval = pmr171_readback(toAddress, words, where, &f, &e);
    /* store-14: images R2 and R3 read the word erased throughout and again after a second issue,
     * with no EOP after the HAL returned, and SWD read the mark later: the HAL's wait saw the
     * program end (EOP) and only the reads were wrong. A word whose program the HAL saw end is
     * never issued again (a flash word is programmed once per erase); its own step says so. */
    if (retval != HAL_OK && hal_eop && (f & (PMR171_RB_LATE | PMR171_RB_UNREADABLE | 7u << 23)) == 0
        && e == 0xFFFFFFFFu)
    {
        pmr171_keep((f & ~0xFFu) | PMR171_ST_STALE, e);
        return retval;
    }
    if (retval != HAL_OK && (f & (PMR171_RB_LATE | PMR171_RB_UNREADABLE | 7u << 23)) == 0
        && e == 0xFFFFFFFFu && !pmr171_eop_take() && pmr171_flash_idle() && pmr171_fw_blank(toAddress))
    {
        const uint32_t f2 = (f & ~0xFFu) | PMR171_ST_REISSUE, c2 = pmr171_store_state[2], c3 = pmr171_store_state[3];
        pmr171_keep(f2, e);
        if (pmr171_flash_ready(PMR171_ST_PROGRAM_BUSY, where) != HAL_OK)
        {
            return HAL_ERROR;
        }
        Pmr171Fault_WdgKick();
        const HAL_StatusTypeDef hal2 = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, toAddress, (uintptr_t)buf);
        retval = pmr171_flash_done(hal2, hal2 != HAL_OK ? pFlash.ErrorCode : 0u,
                                   PMR171_ST_PROGRAM, PMR171_ST_PROGRAM_BUSY, where);
        if (retval == HAL_OK)
        {
            uint32_t g = 0, h = 0;                 /* the second read-back's own words: f2 and e stay */
            retval = pmr171_readback(toAddress, words, where, &g, &h);
            if (retval == HAL_OK && pmr171_store_state[2] == f2)
            {
                const bool had_note = (c2 & 0xFFu) != 0 && (c2 & PMR171_RB_PASSED) != 0;
                pmr171_store_state[2] = had_note ? c2 : (f2 | PMR171_RB_PASSED);   /* the first note stays */
                pmr171_store_state[3] = had_note ? c3 : e;
            }
        }
        return retval;
    }
    if (f != 0)
    {
        pmr171_keep(f, e);
    }
    return retval;
}

/* The channel store (sectors 12-13, firmware/chanstore): through the same guard
 * and the same once-per-word rule; nothing of the config store is touched. */
#define PMR171_CHAN_START ((uint32_t)0x08180000)
#define PMR171_CHAN_END   ((uint32_t)0x081C0000)   /* exclusive */

int Pmr171Flash_ChanProgram(uint32_t addr, const uint32_t* words)
{
    if (addr < PMR171_CHAN_START || addr >= PMR171_CHAN_END
        || PMR171_CHAN_END - addr < PMR171_FW_BYTES)
    {
        return -1;
    }
    pmr171_flash_unlock();
    HAL_StatusTypeDef retval = Flash_Program(addr, words);
    HAL_FLASH_Lock();
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_InvalidateDCache_by_Addr((uint32_t*)(uintptr_t)addr, PMR171_FW_BYTES);
#endif
    return retval == HAL_OK ? 0 : -1;
}

/* The channel store's probe: sectors 12-13 only */
int Pmr171Flash_ChanReadable(uint32_t addr)
{
    uint32_t w[PMR171_FW_WORDS];
    if (addr < PMR171_CHAN_START || addr >= PMR171_CHAN_END)
    {
        return 0;
    }
    return pmr171_fw_read(addr, w, PMR171_FW_WORDS) ? 1 : 0;
}

/* 1: every flash word of [addr, addr + len) in sectors 10-14 reads (read only) */
int Pmr171Flash_Readable(uint32_t addr, uint32_t len)
{
    uint32_t w[PMR171_FW_WORDS];
    if (len == 0 || addr < PMR171_PROBE_START || addr >= PMR171_PROBE_END || len > PMR171_PROBE_END - addr
        || (addr % PMR171_FW_BYTES) != 0)
    {
        return 0;
    }
    for (uint32_t a = addr; a - addr < len; a += PMR171_FW_BYTES)
    {
        if (!pmr171_fw_read(a, w, PMR171_FW_WORDS))
        {
            return 0;
        }
    }
    return 1;
}

/* pf2-fix: inline, as before parity-fix-2 (the background erase gained little and was undone).
 * No code is linked in bank 2, but sectors 8-9 hold const tables (fonts, menus, ConfigEntryInfo,
 * the JS8 word list) that the main loop reads nearly every pass, and a bank 2 read waits for the
 * erase (RM0433), so the loop would wait for most of it anyway. Interrupts run on throughout. */
int Pmr171Flash_ChanErase(uint32_t sector)
{
    if (sector != 12 && sector != 13)
    {
        return -1;
    }
    pmr171_flash_unlock();
    HAL_StatusTypeDef retval = Flash_Erase(sector);
    HAL_FLASH_Lock();
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_InvalidateDCache_by_Addr((uint32_t*)(FLASH_BANK1_BASE + sector * FLASH_SECTOR_SIZE), FLASH_SECTOR_SIZE);
#endif
    return retval == HAL_OK ? 0 : -1;
}


static HAL_StatusTypeDef pmr171_erase_page(uint8_t page)
{
    pmr171_tab_stale = true;
    pmr171_tab_page = 0xFF;    /* pf2-fix-2: an erased page refilled past where the table stopped kept old values */
    HAL_StatusTypeDef retval = Flash_Erase(page == PAGE0 ? PAGE0_ID : PAGE1_ID);
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    /* the D-cache may still hold the page as it was before the erase */
    SCB_InvalidateDCache_by_Addr((uint32_t*)(uintptr_t)pmr171_page_base(page), PAGE_SIZE);
#endif
    return retval;
}

static bool Flash_PageIsErased(uint8_t page)
{
    uint32_t w[PMR171_SCAN_FW * PMR171_FW_WORDS];
    for (uint32_t off = 0; off < PAGE_SIZE; off += PMR171_SCAN_FW * PMR171_FW_BYTES)
    {
        if (!pmr171_fw_read_n(pmr171_page_base(page) + off, PMR171_SCAN_FW, w, PMR171_FW_WORDS))
        {
            return false;                       /* unreadable: not erased */
        }
        for (uint32_t i = 0; i < PMR171_SCAN_FW * PMR171_FW_WORDS; i++)
        {
            if (w[i] != 0xFFFFFFFF)
            {
                return false;
            }
        }
    }
    return true;
}

HAL_StatusTypeDef Flash_Check_And_EraseIfNeeded(uint8_t page)
{
    return Flash_PageIsErased(page) ? HAL_OK : pmr171_erase_page(page);
}

/* ERASED means only that both marks are blank: the page is erased before use */
static pmr171_page_state_t pmr171_page_state(uint8_t page)
{
    uint32_t base = pmr171_page_base(page);
    pmr171_page_state_t state = PMR171_PG_OTHER;

    if (pmr171_fw_blank(base) && pmr171_fw_blank(base + PMR171_FW_BYTES))
    {
        state = PMR171_PG_ERASED;
    }
    else if (pmr171_fw_equals(base, pmr171_mark_receive))
    {
        if (pmr171_fw_blank(base + PMR171_FW_BYTES))
        {
            state = PMR171_PG_RECEIVE;
        }
        else
        {
            state = pmr171_fw_equals(base + PMR171_FW_BYTES, pmr171_mark_valid) ? PMR171_PG_VALID : PMR171_PG_DONE;
        }
    }
    return state;
}

static uint16_t pmr171_valid_page(void)
{
    uint16_t retval = NO_VALID_PAGE;
    if (pmr171_page_state(PAGE0) == PMR171_PG_VALID)
    {
        retval = PAGE0;
    }
    else if (pmr171_page_state(PAGE1) == PMR171_PG_VALID)
    {
        retval = PAGE1;
    }
    return retval;
}

/* slots fill in order, so the blank ones are the tail of the page */
static uint32_t pmr171_next_free_slot(uint8_t page)
{
    uint32_t lo = PMR171_SLOT_FIRST, hi = PMR171_SLOTS;
    while (lo < hi)
    {
        uint32_t mid = lo + (hi - lo) / 2;
        if (pmr171_fw_blank(pmr171_slot_addr(page, mid)))
        {
            hi = mid;
        }
        else
        {
            lo = mid + 1;
        }
    }
    return lo;
}

/* the last good copy of a variable in a page; a torn slot never matches */
static bool pmr171_find(uint8_t page, uint16_t virtAddress, uint16_t* value)
{
    uint32_t w[PMR171_SCAN_FW * 2];
    uint32_t slot = pmr171_next_free_slot(page);
    while (slot > PMR171_SLOT_FIRST)
    {
        const uint32_t n = slot - PMR171_SLOT_FIRST < PMR171_SCAN_FW ? slot - PMR171_SLOT_FIRST : PMR171_SCAN_FW;
        const uint32_t first = slot - n;
        const bool ok = pmr171_fw_read_n(pmr171_slot_addr(page, first), n, w, 2);
        for (uint32_t i = n; i > 0; i--)
        {
            uint32_t* p = &w[(i - 1) * 2];
            if (!ok && !pmr171_fw_read(pmr171_slot_addr(page, first + i - 1), p, 2))
            {
                continue;                       /* unreadable: skipped, as a torn slot */
            }
            if ((p[0] >> 16) == virtAddress && p[1] == ~p[0])
            {
                *value = (uint16_t)p[0];
                return true;
            }
        }
        slot = first;
    }
    return false;
}

/* pf2-fix: one pass a save, not one scan a look-up. The latest good value of each virtual
 * address in the valid page, in RAM, built by one forward scan (the last good copy wins, a torn
 * or unreadable slot is skipped: what pmr171_find gives). A program or erase marks it stale;
 * the next look-up then finds the next free slot (a binary search) and scans only the slots
 * added since, or the whole page if it changed or shrank. Reads only; nothing is written. */
#define PMR171_TAB_N (NB_OF_VAR + 1u)
static uint16_t pmr171_tab_val[PMR171_TAB_N];
static uint8_t  pmr171_tab_has[(PMR171_TAB_N + 7u) / 8u];
static uint32_t pmr171_tab_next;
volatile uint32_t pmr171_tab_reads __attribute__((used));   /* slots read into the table since boot (SWD, host test) */

static void pmr171_tab_scan(uint8_t page, uint32_t from, uint32_t to)
{
    uint32_t w[PMR171_SCAN_FW * 2];
    for (uint32_t slot = from; slot < to; )
    {
        const uint32_t n = to - slot < PMR171_SCAN_FW ? to - slot : PMR171_SCAN_FW;
        const bool ok = pmr171_fw_read_n(pmr171_slot_addr(page, slot), n, w, 2);
        for (uint32_t i = 0; i < n; i++)
        {
            uint32_t* q = &w[i * 2];
            if (!ok && !pmr171_fw_read(pmr171_slot_addr(page, slot + i), q, 2))
            {
                continue;
            }
            const uint32_t id = (q[0] >> 16) - VAR_ADDR_START;
            if (q[1] == ~q[0] && (q[0] >> 16) >= VAR_ADDR_START && id < PMR171_TAB_N)
            {
                pmr171_tab_val[id] = (uint16_t)q[0];
                pmr171_tab_has[id / 8u] |= (uint8_t)(1u << (id % 8u));
            }
        }
        pmr171_tab_reads += n;
        slot += n;
    }
}

static bool pmr171_tab_get(uint8_t page, uint16_t virtAddress, uint16_t* value)
{
    const uint32_t id = (uint32_t)virtAddress - VAR_ADDR_START;
    if (virtAddress < VAR_ADDR_START || id >= PMR171_TAB_N)
    {
        return pmr171_find(page, virtAddress, value);
    }
    if (pmr171_tab_stale || page != pmr171_tab_page)
    {
        const uint32_t next = pmr171_next_free_slot(page);
        if (page != pmr171_tab_page || next < pmr171_tab_next)
        {
            memset(pmr171_tab_has, 0, sizeof pmr171_tab_has);
            pmr171_tab_page = page;
            pmr171_tab_next = PMR171_SLOT_FIRST;
        }
        pmr171_tab_scan(page, pmr171_tab_next, next);
        pmr171_tab_next = next;
        pmr171_tab_stale = false;
    }
    if ((pmr171_tab_has[id / 8u] & (1u << (id % 8u))) == 0)
    {
        return false;
    }
    *value = pmr171_tab_val[id];
    return true;
}

uint32_t Pmr171Flash_FreeSlots(void)
{
    const uint16_t page = pmr171_valid_page();
    return page == NO_VALID_PAGE ? 0u : PMR171_SLOTS - pmr171_next_free_slot((uint8_t)page);
}

static uint16_t pmr171_write_to_page(uint8_t page, uint16_t virtAddress, uint16_t value)
{
    uint32_t slot = pmr171_next_free_slot(page);
    uint16_t retval = PAGE_FULL;
    if (slot < PMR171_SLOTS)
    {
        uint32_t words[PMR171_FW_WORDS] = { 0 };
        words[0] = ((uint32_t)virtAddress << 16) | value;
        words[1] = ~words[0];
        retval = Flash_Program(pmr171_slot_addr(page, slot), words);
    }
    return retval;
}

/* Key slots (docs/hop-crypt-design.md §2). A slot's record is 48 bytes in
 * two adjacent flash words: word 0 = PMR171_KEY_TAG | slot << 8 | part,
 * word 1 = a check over words 0 and 2-7, words 2-7 = 24 bytes of the record.
 * A clear is part 0 alone with byte 0 (present) zero. Variables' virtual
 * addresses start at 0xAA01, so the tag's high half 0x4B59 is never one and
 * pmr171_find, old firmware's included, skips these words. The newest whole
 * record of a slot wins; a torn part fails its check. The master is held
 * here and in the caller only; nothing here sends it anywhere. */
#define PMR171_KEY_TAG   0x4B590000u   /* "KY" */
#define PMR171_KEY_SLOTS 4u
#define PMR171_KEY_REC   48u

static void pmr171_wipe(void* p, uint32_t n)
{
    volatile uint8_t* v = (volatile uint8_t*)p;
    while (n--) { *v++ = 0; }
}

static uint32_t pmr171_key_check(const uint32_t* w)
{
    uint32_t h = 0x811C9DC5u;          /* FNV-1a over words 0 and 2-7 */
    for (uint32_t i = 0; i < PMR171_FW_WORDS; i++)
    {
        if (i == 1) { continue; }
        for (uint32_t b = 0; b < 32; b += 8) { h ^= (w[i] >> b) & 0xFFu; h *= 0x01000193u; }
    }
    return h;
}

static bool pmr171_key_word(const uint32_t* w, uint8_t slot, uint8_t part)
{
    return w[0] == (PMR171_KEY_TAG | ((uint32_t)slot << 8) | part) && w[1] == pmr171_key_check(w);
}

/* the newest whole record of a slot in a page: 1 present (rec filled), 0 cleared, -1 none */
static int pmr171_key_find(uint8_t page, uint8_t slot, uint8_t rec[PMR171_KEY_REC])
{
    uint32_t w[PMR171_FW_WORDS], w1[PMR171_FW_WORDS];
    int found = -1;
    memset(rec, 0, PMR171_KEY_REC);
    for (uint32_t s = pmr171_next_free_slot(page); found < 0 && s > PMR171_SLOT_FIRST; s--)
    {
        if (!pmr171_fw_read(pmr171_slot_addr(page, s - 1), w, PMR171_FW_WORDS) || !pmr171_key_word(w, slot, 0))
        {
            continue;
        }
        if (((const uint8_t*)&w[2])[0] == 0)
        {
            found = 0;
        }
        else if (s < PMR171_SLOTS && pmr171_fw_read(pmr171_slot_addr(page, s), w1, PMR171_FW_WORDS)
                 && pmr171_key_word(w1, slot, 1))
        {
            memcpy(rec, &w[2], 24);
            memcpy(rec + 24, &w1[2], 24);
            found = 1;
        }
    }
    pmr171_wipe(w, sizeof w);
    pmr171_wipe(w1, sizeof w1);
    return found;
}

static uint16_t pmr171_key_to_page(uint8_t page, uint8_t slot, const uint8_t* rec)
{
    const uint32_t parts = rec[0] != 0 ? 2u : 1u;
    const uint32_t s = pmr171_next_free_slot(page);
    uint16_t retval = PAGE_FULL;
    if (s + parts <= PMR171_SLOTS)
    {
        uint32_t w[PMR171_FW_WORDS];
        retval = HAL_OK;
        for (uint8_t part = 0; retval == HAL_OK && part < parts; part++)
        {
            w[0] = PMR171_KEY_TAG | ((uint32_t)slot << 8) | part;
            memcpy(&w[2], rec + part * 24u, 24);
            w[1] = pmr171_key_check(w);
            retval = Flash_Program(pmr171_slot_addr(page, s + part), w);
        }
        pmr171_wipe(w, sizeof w);
    }
    return retval;
}

/* Blob records (firmware/dmrboot: the DMR module's boot block, one 2048-byte record per
 * id). A record is PMR171_BLOB_PARTS adjacent flash words, each as a key part: word 0 =
 * PMR171_BLOB_TAG | id << 8 | part, word 1 the same check, words 2-7 24 bytes (the last
 * part's tail 0). The tag's high half 0x424C is never a variable's address, so pmr171_find
 * and the key scan skip these words. The newest whole record of an id wins; a torn one
 * fails a part's check and an older whole one, if any, is read. */
#define PMR171_BLOB_TAG   0x424C0000u   /* "BL" */
#define PMR171_BLOB_IDS   4u
#define PMR171_BLOB_LEN   2048u
#define PMR171_BLOB_PARTS ((PMR171_BLOB_LEN + 23u) / 24u)   /* 86 */

static bool pmr171_blob_word(const uint32_t* w, uint8_t id, uint32_t part)
{
    return w[0] == (PMR171_BLOB_TAG | ((uint32_t)id << 8) | part) && w[1] == pmr171_key_check(w);
}

/* the first slot of the newest whole record of id in a page; 0 none (slots start at 2) */
static uint32_t pmr171_blob_find(uint8_t page, uint8_t id)
{
    uint32_t w[PMR171_FW_WORDS];
    for (uint32_t s = pmr171_next_free_slot(page); s > PMR171_SLOT_FIRST; s--)
    {
        const uint32_t first = s - 1;
        if (first + PMR171_BLOB_PARTS > PMR171_SLOTS || !pmr171_fw_read(pmr171_slot_addr(page, first), w, PMR171_FW_WORDS)
            || !pmr171_blob_word(w, id, 0))
        {
            continue;
        }
        bool whole = true;
        for (uint32_t part = 1; whole && part < PMR171_BLOB_PARTS; part++)
        {
            whole = pmr171_fw_read(pmr171_slot_addr(page, first + part), w, PMR171_FW_WORDS) && pmr171_blob_word(w, id, part);
        }
        if (whole)
        {
            return first;
        }
    }
    return 0;
}

/* writes a record at the page's next free slots; PAGE_FULL when they don't fit. src: the
 * bytes (from == 0), or the first slot of the same id's record in page from_page (a copy) */
static uint16_t pmr171_blob_to_page(uint8_t page, uint8_t id, const uint8_t* src, uint8_t from_page, uint32_t from)
{
    const uint32_t s = pmr171_next_free_slot(page);
    uint32_t w[PMR171_FW_WORDS];
    uint16_t retval = s + PMR171_BLOB_PARTS <= PMR171_SLOTS ? HAL_OK : PAGE_FULL;
    for (uint32_t part = 0; retval == HAL_OK && part < PMR171_BLOB_PARTS; part++)
    {
        if (from != 0)
        {
            if (!pmr171_fw_read(pmr171_slot_addr(from_page, from + part), w, PMR171_FW_WORDS) || !pmr171_blob_word(w, id, part))
            {
                retval = HAL_ERROR;
                break;
            }
        }
        else
        {
            const uint32_t at = part * 24u, n = PMR171_BLOB_LEN - at < 24u ? PMR171_BLOB_LEN - at : 24u;
            memset(&w[2], 0, 24);
            memcpy(&w[2], src + at, n);
            w[0] = PMR171_BLOB_TAG | ((uint32_t)id << 8) | part;
            w[1] = pmr171_key_check(w);
        }
        retval = Flash_Program(pmr171_slot_addr(page, s + part), w);
    }
    return retval;
}

/* copies each variable the new page lacks, erases the old page, marks the new one valid */
static uint16_t pmr171_finish_transfer(uint8_t fromPage, uint8_t toPage)
{
    uint16_t retval = HAL_OK;
    for (uint16_t id = 0; retval == HAL_OK && id < NB_OF_VAR; id++)
    {
        uint16_t virtAddress = Flash_GetVirtAddrForId(id);
        uint16_t value;
        if (!pmr171_find(toPage, virtAddress, &value) && pmr171_find(fromPage, virtAddress, &value))
        {
            retval = pmr171_write_to_page(toPage, virtAddress, value);
        }
    }
    for (uint8_t k = 0; retval == HAL_OK && k < PMR171_KEY_SLOTS; k++)
    {
        uint8_t rec[PMR171_KEY_REC];   /* a key the new page lacks; a cleared one stays out */
        if (pmr171_key_find(toPage, k, rec) < 0 && pmr171_key_find(fromPage, k, rec) == 1)
        {
            retval = pmr171_key_to_page(toPage, k, rec);
        }
        pmr171_wipe(rec, sizeof rec);
    }
    for (uint8_t id = 0; retval == HAL_OK && id < PMR171_BLOB_IDS; id++)
    {
        const uint32_t from = pmr171_blob_find(fromPage, id);   /* a record the new page lacks, word for word */
        if (from != 0 && pmr171_blob_find(toPage, id) == 0)
        {
            retval = pmr171_blob_to_page(toPage, id, NULL, fromPage, from);
        }
    }
    if (retval == HAL_OK)
    {
        retval = pmr171_erase_page(fromPage);
    }
    if (retval == HAL_OK)
    {
        retval = Flash_Program(pmr171_page_base(toPage) + PMR171_FW_BYTES, pmr171_mark_valid);
    }
    return retval;
}

/* dmr-bootblock-fix: a move that fails at run time (a flash error, not a power cut) is undone,
 * so later writes in the old page can't lose to the new page's older copies at the next start.
 * Set when the undo's erase failed too: the next write erases that page first, or is refused. */
static bool pmr171_other_dirty;

/* before a write in the valid page: a failed move's page still there is erased first */
static uint16_t pmr171_other_clean(uint8_t page)
{
    uint16_t retval = HAL_OK;
    if (pmr171_other_dirty)
    {
        retval = Flash_Check_And_EraseIfNeeded(page == PAGE0 ? PAGE1 : PAGE0);
        pmr171_other_dirty = retval != HAL_OK;
    }
    return retval;
}

/* a move's start: the other page erased and marked receiving */
static uint16_t pmr171_move_start(uint8_t other)
{
    uint16_t retval = Flash_Check_And_EraseIfNeeded(other);
    if (retval == HAL_OK)
    {
        retval = Flash_Program(pmr171_page_base(other), pmr171_mark_receive);
    }
    return retval;
}

/* a move's end: the rest copied (retval HAL_OK so far), or undone. The undo erases the new page
 * while the old one still reads valid; once the old page's erase has gone through, the new page
 * holds everything and Flash_InitA marks it valid at the next start (no valid page till then). */
static uint16_t pmr171_move_end(uint8_t page, uint8_t other, uint16_t retval)
{
    if (retval == HAL_OK)
    {
        retval = pmr171_finish_transfer(page, other);
    }
    if (retval != HAL_OK && pmr171_page_state(page) == PMR171_PG_VALID)
    {
        pmr171_other_dirty = Flash_Check_And_EraseIfNeeded(other) != HAL_OK;
    }
    return retval;
}

/* makes the page an empty valid one (the other page is left for the caller) */
static uint16_t pmr171_mark_page_valid(uint8_t page)
{
    uint16_t retval = Flash_Program(pmr171_page_base(page), pmr171_mark_receive);
    if (retval == HAL_OK)
    {
        retval = Flash_Program(pmr171_page_base(page) + PMR171_FW_BYTES, pmr171_mark_valid);
    }
    return retval;
}

static HAL_StatusTypeDef Flash_Format(void)
{
    pmr171_tab_page = 0xFF;   /* pf2-fix: the table is rebuilt from the formatted page */
    HAL_StatusTypeDef retval = Flash_Check_And_EraseIfNeeded(PAGE0);
    if (retval == HAL_OK)
    {
        retval = Flash_Check_And_EraseIfNeeded(PAGE1);
    }
    if (retval == HAL_OK)
    {
        retval = pmr171_mark_page_valid(PAGE0);
    }
    return retval;
}

uint16_t Flash_InitA(void)
{
    pmr171_tab_page = 0xFF;   /* pf2-fix: rebuilt at the first look-up */
    pmr171_other_dirty = false;   /* the start settles both pages itself */
    pmr171_page_state_t s0 = pmr171_page_state(PAGE0);
    pmr171_page_state_t s1 = pmr171_page_state(PAGE1);
    uint8_t best = s0 >= s1 ? PAGE0 : PAGE1;
    uint8_t other = best == PAGE0 ? PAGE1 : PAGE0;
    pmr171_page_state_t sb = best == PAGE0 ? s0 : s1;
    pmr171_page_state_t so = best == PAGE0 ? s1 : s0;
    uint16_t retval;

    if (sb < PMR171_PG_RECEIVE || sb == so)
    {
        retval = Flash_Format();        /* blank, stock leftovers, or a pair this store never leaves */
    }
    else if (sb == PMR171_PG_VALID)
    {
        retval = so == PMR171_PG_RECEIVE
            ? pmr171_finish_transfer(best, other)       /* power lost while copying */
            : Flash_Check_And_EraseIfNeeded(other);
    }
    else if (sb == PMR171_PG_DONE)
    {
        /* power lost while marking the copy valid: copy it again to the other page */
        retval = HAL_OK;
        if (so != PMR171_PG_RECEIVE)
        {
            retval = Flash_Check_And_EraseIfNeeded(other);
            if (retval == HAL_OK)
            {
                retval = Flash_Program(pmr171_page_base(other), pmr171_mark_receive);
            }
        }
        if (retval == HAL_OK)
        {
            retval = pmr171_finish_transfer(best, other);
        }
    }
    else
    {
        /* receiving, the other page erased or torn: power lost after the copy,
         * in or after the old page's erase */
        retval = Flash_Check_And_EraseIfNeeded(other);
        if (retval == HAL_OK)
        {
            retval = Flash_Program(pmr171_page_base(best) + PMR171_FW_BYTES, pmr171_mark_valid);
        }
    }
    return retval;
}

uint16_t Flash_Init(void)
{
    uint16_t res;
    pmr171_flash_unlock();
    /* bank 2 still locked: no erase or program is tried (store-review 5) */
    res = (FLASH->CR2 & FLASH_CR_LOCK) ? pmr171_flash_fail(PMR171_ST_LOCKED, 0, 0, 0u) : Flash_InitA();
    HAL_FLASH_Lock();
    pmr171_store_state[0] = res | pmr171_unlock_seen << 16;
    return res;
}

uint16_t Flash_ReadVariable(uint16_t addr, uint16_t* value)
{
    uint16_t page = pmr171_valid_page();
    uint16_t retval = NO_VALID_PAGE;
    if (page != NO_VALID_PAGE)
    {
        retval = pmr171_tab_get((uint8_t)page, Flash_GetVirtAddrForId(addr), value) ? 0 : 1;   /* pf2-fix: was pmr171_find */
    }
    return retval;
}

uint16_t Flash_UpdateVariable(uint16_t addr, uint16_t value)
{
    uint16_t DataRead = 0;
    uint16_t Status = Flash_ReadVariable(addr, &DataRead);
    if (Status == 0 && DataRead == value)
    {
        Status = HAL_OK;
    }
    else
    {
        Status = Flash_WriteVariable(addr, value);
    }
    return Status;
}

uint16_t Flash_WriteVariable(uint16_t addr, uint16_t value)
{
    uint16_t virtAddress = Flash_GetVirtAddrForId(addr);
    uint16_t page = pmr171_valid_page();
    uint16_t retval = NO_VALID_PAGE;

    pmr171_flash_unlock();
    if (page != NO_VALID_PAGE)
    {
        retval = pmr171_other_clean((uint8_t)page);
        if (retval == HAL_OK)
        {
            retval = pmr171_write_to_page(page, virtAddress, value);
        }
        if (retval == PAGE_FULL)
        {
            /* the new value goes first into the new page, then the rest follows */
            uint8_t other = page == PAGE0 ? PAGE1 : PAGE0;
            retval = pmr171_move_start(other);
            if (retval == HAL_OK)
            {
                retval = pmr171_write_to_page(other, virtAddress, value);
            }
            retval = pmr171_move_end((uint8_t)page, other, retval);
        }
    }
    pmr171_store_state[1] = ((pmr171_store_state[1] & 0xFFFF0000u) + 0x10000u) | retval;
    HAL_FLASH_Lock();
    return retval;
}

int Pmr171Flash_KeyGet(uint8_t slot, uint8_t rec[48])
{
    const uint16_t page = pmr171_valid_page();
    memset(rec, 0, PMR171_KEY_REC);
    if (slot >= PMR171_KEY_SLOTS || page == NO_VALID_PAGE)
    {
        return -1;
    }
    return pmr171_key_find((uint8_t)page, slot, rec) == 1 ? 1 : 0;
}

int Pmr171Flash_KeyPut(uint8_t slot, const uint8_t rec[48])
{
    static const uint8_t cleared[PMR171_KEY_REC];
    const uint16_t page = pmr171_valid_page();
    uint16_t retval = NO_VALID_PAGE;
    if (slot >= PMR171_KEY_SLOTS)
    {
        return -1;
    }
    if (rec == NULL || rec[0] == 0)
    {
        rec = cleared;
    }
    pmr171_flash_unlock();
    if (page != NO_VALID_PAGE)
    {
        retval = pmr171_other_clean((uint8_t)page);
        if (retval == HAL_OK)
        {
            retval = pmr171_key_to_page((uint8_t)page, slot, rec);
        }
        if (retval == PAGE_FULL)
        {
            /* as Flash_WriteVariable: the record first into the new page, then the rest */
            uint8_t other = page == PAGE0 ? PAGE1 : PAGE0;
            retval = pmr171_move_start(other);
            if (retval == HAL_OK)
            {
                retval = pmr171_key_to_page(other, slot, rec);
            }
            retval = pmr171_move_end((uint8_t)page, other, retval);
        }
    }
    HAL_FLASH_Lock();
    return retval == HAL_OK ? 0 : -1;
}

int Pmr171Flash_BlobGet(uint8_t id, uint8_t rec[2048])
{
    const uint16_t page = pmr171_valid_page();
    uint32_t w[PMR171_FW_WORDS];
    memset(rec, 0, PMR171_BLOB_LEN);
    if (id >= PMR171_BLOB_IDS || page == NO_VALID_PAGE)
    {
        return -1;
    }
    const uint32_t first = pmr171_blob_find((uint8_t)page, id);
    if (first == 0)
    {
        return 0;
    }
    for (uint32_t part = 0; part < PMR171_BLOB_PARTS; part++)
    {
        const uint32_t at = part * 24u, n = PMR171_BLOB_LEN - at < 24u ? PMR171_BLOB_LEN - at : 24u;
        if (!pmr171_fw_read(pmr171_slot_addr((uint8_t)page, first + part), w, PMR171_FW_WORDS) || !pmr171_blob_word(w, id, part))
        {
            memset(rec, 0, PMR171_BLOB_LEN);
            return 0;
        }
        memcpy(rec + at, &w[2], n);
    }
    return 1;
}

int Pmr171Flash_BlobPut(uint8_t id, const uint8_t rec[2048])
{
    const uint16_t page = pmr171_valid_page();
    uint16_t retval = NO_VALID_PAGE;
    if (id >= PMR171_BLOB_IDS || rec == NULL)
    {
        return -1;
    }
    pmr171_flash_unlock();
    if (page != NO_VALID_PAGE)
    {
        retval = pmr171_other_clean((uint8_t)page);
        if (retval == HAL_OK)
        {
            retval = pmr171_blob_to_page((uint8_t)page, id, rec, 0, 0);
        }
        if (retval == PAGE_FULL)
        {
            /* as Pmr171Flash_KeyPut: the record first into the new page, then the rest */
            uint8_t other = page == PAGE0 ? PAGE1 : PAGE0;
            retval = pmr171_move_start(other);
            if (retval == HAL_OK)
            {
                retval = pmr171_blob_to_page(other, id, rec, 0, 0);
            }
            retval = pmr171_move_end((uint8_t)page, other, retval);
        }
    }
    HAL_FLASH_Lock();
    return retval == HAL_OK ? 0 : -1;
}

#else /* upstream: every board but the PMR-171 */

static HAL_StatusTypeDef Flash_Program(uint32_t toAddress,uint16_t value, uint16_t virtaddr)
{
	HAL_StatusTypeDef retval = HAL_ERROR;
	uint32_t word = (((uint32_t)virtaddr) << 16)| value;
#if defined(PMR171_BOARD)
	// the whole 32-byte flash word that gets written must lie in sectors 10-13
	if (!pmr171_flash_writable(toAddress & ~(uint32_t)0x1F, 32))
	{
		return HAL_ERROR;
	}
#endif
	// combine both parameters into a single 32bit word
#if defined(STM32F4) || defined(STM32F7)
    retval = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,toAddress, word);
#elif defined(STM32H7)
    // this code is used to simulate 32bit wide writing on a 256bit flash word
    // this adds 8 times the amount of writing to a 256 bit location but what can we
    // do, either this or we waste up to 78.5% of the config flash
    uint32_t data[8];
    uint32_t* startaddr = (uint32_t*)(toAddress & ~0xFFFFFFE0);
    // mask out the lower 5 bits, we have to read 8x4 = 32 bytes aligned to a 32byte address;
    uint32_t wordidx = (toAddress % 32) / 4; // now figure out where our data goes
    for (int idx = 0; idx < 8; idx++)
    {
        if (idx != wordidx)
        {
            data[idx] = startaddr[idx];
        }
        else
        {
            data[idx] = word;
        }

    }
    retval = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,toAddress, (uint32_t)&data[0]);
#else
    #error "No support for unknown processor implemented"
#endif

	return retval;
}

static bool Flash_PageIsErased(uint8_t page)
{
    bool retval = true;
    uint32_t* pagePtr = (uint32_t*)(page==PAGE0?PAGE0_BASE_ADDRESS:PAGE1_BASE_ADDRESS);
    for (uint16_t idx = 0; idx < PAGE_SIZE/sizeof(uint32_t);idx++)
    {
        if (pagePtr[idx] != 0xFFFFFFFF)
        {
            retval =false;
            break;
        }
    }
    return retval;
}
HAL_StatusTypeDef Flash_Check_And_EraseIfNeeded(uint8_t page)
{
    HAL_StatusTypeDef retval = HAL_OK;
    if (Flash_PageIsErased(page) == false)
    {
        retval =Flash_Erase(page == PAGE0? PAGE0_ID : PAGE1_ID);
    }
    return retval;
}


static uint16_t Flash_TransferFullPage(uint8_t fromPage, uint8_t toPage, bool skip, uint16_t skipAddress)
{
    uint32_t toPageBaseAddress = toPage==PAGE0?PAGE0_BASE_ADDRESS:PAGE1_BASE_ADDRESS;
    // uint32_t fromPageBaseAddress = fromPage==PAGE0?PAGE0_BASE_ADDRESS:PAGE1_BASE_ADDRESS;

    uint16_t retval = HAL_OK;

    /* Transfer data from Page0 to Page1 */
    for (uint16_t VarIdx = 0; retval == HAL_OK && VarIdx < NB_OF_VAR; VarIdx++)
    {
        uint16_t virtAddress = Flash_GetVirtAddrForId(VarIdx);

        if ((*(__IO uint16_t*)(toPageBaseAddress + 6)) != virtAddress && (!skip || virtAddress != skipAddress))
        {
            /* Read the last variables' updates */
            uint16_t ReadStatus = Flash_ReadVariable(virtAddress, &DataVar);
            /* In case variable corresponding to the virtual address was found */
            if (ReadStatus != 0x1)
            {
                /* Transfer the variable to the Page1 */
                retval = Flash_WriteVariableToPage(virtAddress, DataVar, RECEIVE_WRITE_PAGE);
                /* If program operation was failed, a Flash error code is returned */
                if (retval != HAL_OK)
                {
                    break;
                }
            }
        }
    }
    /* Mark toPage as valid */
    retval = Flash_Program(toPageBaseAddress, VALID_PAGE, 0xFFFF);
    /* If program operation was failed, a Flash error code is returned */
    if (retval == HAL_OK)
    {
        /* Erase Page0 */
        retval = Flash_Erase(fromPage);
        /* If erase operation was failed, a Flash error code is returned */
    }
    return retval;
}


/**
  * @brief  Restore the pages to a known good state in case of page's status
  *   corruption after a power loss.
  * @param  None.
  * @retval - Flash error code: on write Flash error
  *         - HAL_OK: on success
  */
uint16_t Flash_InitA(void)
{

    /*   1
     *     0: V  E  R  ?
     *   V    EB C0 T0 E0
     *   E    C1 V0 E0 E0
     *   R    T1 EB EB EB
     *   ?    E1 E1 EB EB
     *
     *  Cx: Check Erase x
     *  Ex: Erase x 0,1,Both
     *  Tx: Transfer to x
     *  V0: Make Page 0 valid page
     */
    uint16_t PageStatus0, PageStatus1;
    uint16_t retval = 0x80;


    // FIXME: F7PORT: How to get rid of this? After change, boards needs reflash
    // if the process can do dual bank mode,
    // switch this ON, otherwise we have already the correct
    // sector layout
    #if defined (FLASH_OPTCR_nDBANK)
        HAL_FLASH_OB_Unlock();
        FLASH->OPTCR &= ~FLASH_OPTCR_nDBANK;
        HAL_FLASH_OB_Launch();
        HAL_FLASH_OB_Lock();
    #endif


    /* Get Page0 status */
    PageStatus0 = (*(__IO uint16_t*)PAGE0_BASE_ADDRESS);
    /* Get Page1 status */
    PageStatus1 = (*(__IO uint16_t*)PAGE1_BASE_ADDRESS);

    /* Check for invalid header states and repair if necessary */
    switch (PageStatus0)
    {
    case ERASED:
        if (PageStatus1 == VALID_PAGE) /* Page0 erased, Page1 valid */
        {
            /* Erase Page0 */
            retval = Flash_Check_And_EraseIfNeeded(PAGE0);
        }
        else if (PageStatus1 == RECEIVE_DATA) /* Page0 erased, Page1 receive */
        {
            /* Erase Page0 */
            retval = Flash_Check_And_EraseIfNeeded(PAGE0);
            /* If erase operation was failed, a Flash error code is returned */
            if (retval == HAL_OK)
            {
                /* Mark Page1 as valid */
                retval = Flash_Program(PAGE1_BASE_ADDRESS, VALID_PAGE, 0xFFFF);
                /* If program operation was failed, a Flash error code is returned */
            }
        }
        break;

    case RECEIVE_DATA:
        if (PageStatus1 == VALID_PAGE) /* Page0 receive, Page1 valid */
        {
            retval = Flash_TransferFullPage(PAGE1_ID, PAGE0_ID, false, 0);
            /* Transfer data from Page1 to Page0 */
        }
        else if (PageStatus1 == ERASED) /* Page0 receive, Page1 erased */
        {
            /* Erase Page1 */
            retval = Flash_Check_And_EraseIfNeeded(PAGE0);
            /* If erase operation was failed, a Flash error code is returned */
            if (retval == HAL_OK)
            {
                /* Mark Page0 as valid */
                retval = Flash_Program(PAGE0_BASE_ADDRESS, VALID_PAGE, 0xFFFF);
            }
            /* If program operation was failed, a Flash error code is returned */
        }
        break;

    case VALID_PAGE:
        if (PageStatus1 == VALID_PAGE) /* Invalid state -> format eeprom */
        {
            /* Erase both Page0 and Page1 and set Page0 as valid page */
            retval = Flash_Format();
        }
        else if (PageStatus1 == ERASED) /* Page0 valid, Page1 erased */
        {
            /* Erase Page1 */
            retval = Flash_Check_And_EraseIfNeeded(PAGE1);
            /* If erase operation was failed, a Flash error code is returned */
        }
        else if (PageStatus1 == RECEIVE_DATA)/* Page0 valid, Page1 receive */
        {
            retval = Flash_TransferFullPage(PAGE0_ID, PAGE1_ID, false, 0);
        }
        else
        {
            /* Invalid state on page1 -> format eeprom page 1 */
            retval = Flash_Check_And_EraseIfNeeded(PAGE1);
        }
        break;

    default:
        if (PageStatus1 == VALID_PAGE) /* Invalid state on page0 -> format eeprom page 0 */
        {
            /* Erase Page0 */
            retval = Flash_Check_And_EraseIfNeeded(PAGE0);
        }
    }

    if (retval == 0x80)
    {
        /* In case of real trouble we try to recover by erasing the whole flash memory */
        retval = Flash_Format();
    }
    return retval;
}

// Proxy
uint16_t Flash_Init(void)
{
    uint16_t res;


    HAL_FLASH_Unlock();
    res = Flash_InitA();
    HAL_FLASH_Lock();

    return res;
}

/**
  * @brief  Returns the last stored variable data, if found, which correspond to
  *   the passed virtual address
  * @param  VirtAddress: Variable virtual address
  * @param  Data: Global variable contains the read variable value
  * @retval Success or error status:
  *           - 0: if variable was found
  *           - 1: if the variable was not found
  *           - NO_VALID_PAGE: if no valid page was found.
  */
uint16_t Flash_ReadVariable(uint16_t addr, uint16_t* value)
{
    uint16_t VirtAddress = Flash_GetVirtAddrForId(addr);
    uint16_t ValidPage;
    uint16_t AddressValue = 0x5555, ReadStatus = 1;
    uint32_t Address = EEPROM_START_ADDRESS, PageStartAddress = EEPROM_START_ADDRESS;

    /* Get active Page for read operation */
    ValidPage = Flash_FindPage(READ_FROM_VALID_PAGE);

    /* Check if there is no valid page */
    if (ValidPage == NO_VALID_PAGE)
    {
        return  NO_VALID_PAGE;
    }

    /* Get the valid Page start Address */
    PageStartAddress = (uint32_t)(EEPROM_START_ADDRESS + (uint32_t)(ValidPage * PAGE_SIZE));

    /* Get the valid Page end Address */
    Address = (uint32_t)((EEPROM_START_ADDRESS - 2) + (uint32_t)((1 + ValidPage) * PAGE_SIZE));

    /* Check each active page address starting from end */
    while (Address > (PageStartAddress + 2))
    {
        /* Get the current location content to be compared with virtual address */
        AddressValue = (*(__IO uint16_t*)Address);

        /* Compare the read address with the virtual address */
        if (AddressValue == VirtAddress)
        {
            /* Get content of Address-2 which is variable value */
            *value = (*(__IO uint16_t*)(Address - 2));

            /* In case variable value is read, reset ReadStatus flag */
            ReadStatus = 0;

            break;
        }
        else
        {
            /* Next address location */
            Address = Address - 4;
        }
    }

    /* Return ReadStatus value: (0: variable exist, 1: variable doesn't exist) */
    return ReadStatus;
}

/**
  * @brief  Writes/updates variable data in EEPROM if necessary.
  * @param  VirtAddress: Variable virtual address
  * @param  Data: 16 bit data to be written
  * @retval Success or error status:
  *           - HAL_OK: on success
  *           - PAGE_FULL: if valid page is full
  *           - NO_VALID_PAGE: if no valid page was found
  *           - Flash error code: on write Flash error
  */
uint16_t Flash_UpdateVariable(uint16_t addr, uint16_t value)
{
    uint16_t DataRead = 0;
    uint16_t Status = 0;
    Status = Flash_ReadVariable(addr,&DataRead);
    // the variable was found and the data content is  equal to the new value
    // -> no need to write it again
    if (Status == 0 && DataRead == value)
    {
        Status = HAL_OK;
    }
    else
    {
        Status = Flash_WriteVariable(addr, value);
    }
    return Status;
}

/**
  * @brief  Writes/updates variable data in EEPROM.
  * @param  VirtAddress: Variable virtual address
  * @param  Data: 16 bit data to be written
  * @retval Success or error status:
  *           - HAL_OK: on success
  *           - PAGE_FULL: if valid page is full
  *           - NO_VALID_PAGE: if no valid page was found
  *           - Flash error code: on write Flash error
  */
uint16_t Flash_WriteVariable(uint16_t addr, uint16_t value)
{
    uint16_t retval = 0;
    uint16_t VirtAddress = Flash_GetVirtAddrForId(addr);

    HAL_FLASH_Unlock();

    /* Write the variable virtual address and value in the EEPROM */
    retval = Flash_WriteVariableToPage(VirtAddress, value,WRITE_TO_VALID_PAGE);

    /* In case the EEPROM active page is full */
    if (retval == PAGE_FULL)
    {
        /* Perform Page transfer and retry write*/
        retval = Flash_PageTransfer(VirtAddress);
        if (retval == HAL_OK)
        {
            retval = Flash_WriteVariableToPage(VirtAddress, value,WRITE_TO_VALID_PAGE);
        }
    }

    HAL_FLASH_Lock();

    /* Return last operation status */
    return retval;
}

/**
  * @brief  Erases PAGE and PAGE1 and writes VALID_PAGE header to PAGE
  * @param  None
  * @retval Status of the last operation (Flash write or erase) done during
  *         EEPROM formating
  */
static HAL_StatusTypeDef Flash_Format(void)
{
    HAL_StatusTypeDef FlashStatus;

    /* Erase Page0 */
    FlashStatus = Flash_Erase(PAGE0_ID);

    /* If erase operation was failed, a Flash error code is returned */
    if (FlashStatus != HAL_OK)
    {
        return FlashStatus;
    }

    /* Set Page0 as valid page: Write VALID_PAGE at Page0 base address */
    FlashStatus = Flash_Program(PAGE0_BASE_ADDRESS, VALID_PAGE, 0xFFFF);

    /* If program operation was failed, a Flash error code is returned */
    if (FlashStatus != HAL_OK)
    {
        return FlashStatus;
    }

    /* Erase Page1 */
    FlashStatus = Flash_Erase(PAGE1_ID);

    /* Return Page1 erase operation status */
    return FlashStatus;
}

/**
  * @brief  Find valid Page for write or read operation
  * @param  Operation: operation to achieve on the valid page.
  *   This parameter can be one of the following values:
  *     @arg READ_FROM_VALID_PAGE: read operation from valid page
  *     @arg WRITE_IN_VALID_PAGE: write operation from valid page
  * @retval Valid page number (PAGE or PAGE1) or NO_VALID_PAGE in case
  *   of no valid page was found
  */
static uint16_t Flash_FindPage(uint8_t Operation)
{
    uint16_t PageStatus0, PageStatus1;

    /* Get Page0 actual status */
    PageStatus0 = (*(__IO uint16_t*)PAGE0_BASE_ADDRESS);

    /* Get Page1 actual status */
    PageStatus1 = (*(__IO uint16_t*)PAGE1_BASE_ADDRESS);

    uint16_t retval = NO_VALID_PAGE;

    /* Write or read operation */
    switch (Operation)
    {
    case RECEIVE_WRITE_PAGE:   /* ---- Write operation ---- */
        if (PageStatus1 == VALID_PAGE)
        {
            /* Page0 receiving data */
            if (PageStatus0 == RECEIVE_DATA)
            {
                retval = PAGE0;         /* Page0 valid */
            }
        }
        else if (PageStatus0 == VALID_PAGE)
        {
            /* Page1 receiving data */
            if (PageStatus1 == RECEIVE_DATA)
            {
                retval = PAGE1;         /* Page1 valid */
            }
        }
        break;

    case READ_FROM_VALID_PAGE:  /* ---- Read operation ---- */
        if (PageStatus0 == VALID_PAGE)
        {
            retval = PAGE0;           /* Page0 valid */
        }
        else if (PageStatus1 == VALID_PAGE)
        {
            retval = PAGE1;           /* Page1 valid */
        }
        break;
    case WRITE_TO_VALID_PAGE:  /* ---- Read operation ---- */
        if (PageStatus0 == VALID_PAGE)
        {
            retval = PAGE0;           /* Page0 valid */
        }
        else if (PageStatus1 == VALID_PAGE)
        {
            retval = PAGE1;           /* Page1 valid */
        }
    }

    return retval;
}

/**
  * @brief  Verify if active page is full and Writes variable in EEPROM.
  * @param  VirtAddress: 16 bit virtual address of the variable
  * @param  Data: 16 bit data to be written as variable value
  * @retval Success or error status:
  *           - HAL_OK: on success
  *           - PAGE_FULL: if valid page is full
  *           - NO_VALID_PAGE: if no valid page was found
  *           - Flash error code: on write Flash error
  */
static uint16_t Flash_WriteVariableToPage(uint16_t VirtAddress, uint16_t Data, uint8_t pageType)
{
    uint16_t retval = PAGE_FULL;

    uint16_t ReceivePage;
    uint32_t Address = EEPROM_START_ADDRESS, PageEndAddress = EEPROM_START_ADDRESS+PAGE_SIZE;

    /* Get valid Page for write operation */
    ReceivePage = Flash_FindPage(pageType);

    /* Check if there is no valid page */
    if (ReceivePage == NO_VALID_PAGE)
    {
        retval = NO_VALID_PAGE;
    }
    else
    {
        /* Get the valid Page start Address */
        Address = (uint32_t)(EEPROM_START_ADDRESS + (uint32_t)(ReceivePage * PAGE_SIZE));

        /* Get the valid Page end Address */
        PageEndAddress = (uint32_t)((EEPROM_START_ADDRESS - 2) + (uint32_t)((1 + ReceivePage) * PAGE_SIZE));

        /* Check each active page address starting from begining */
        for (;Address < PageEndAddress;Address += 4)
        {
            /* Verify if Address and Address+2 contents are 0xFFFFFFFF */
            if ((*(__IO uint32_t*)Address) == 0xFFFFFFFF)
            {
                /* Set variable data */
                retval = Flash_Program(Address, Data, VirtAddress);
                break;
            }
        }
    }

    return retval;
}

/**
  * @brief  Transfers last updated variables data from the full Page to
  *   an empty one.
  * @param  VirtAddress: 16 bit virtual address of the variable
  * @param  Data: 16 bit data to be written as variable value
  * @retval Success or error status:
  *           - HAL_OK: on success
  *           - PAGE_FULL: if valid page is full
  *           - NO_VALID_PAGE: if no valid page was found
  *           - Flash error code: on write Flash error
  */
static uint16_t Flash_PageTransfer(uint16_t VirtAddress)
{
    uint32_t NewPageAddress;
    uint16_t ValidPage;
    uint16_t NewPage;
    uint16_t retval = HAL_OK;

    /* Get active Page for read operation */
    ValidPage = Flash_FindPage(READ_FROM_VALID_PAGE);

    if (ValidPage == PAGE1)       /* Page1 valid */
    {
        /* New page address where variable will be moved to */
        NewPageAddress = PAGE0_BASE_ADDRESS;
        NewPage = PAGE0;
    }
    else if (ValidPage == PAGE0)  /* Page0 valid */
    {
        /* New page address  where variable will be moved to */
        NewPageAddress = PAGE1_BASE_ADDRESS;
        NewPage = PAGE1;
    }
    else
    {
        retval = NO_VALID_PAGE;       /* No valid Page */
    }

    if (retval == HAL_OK )
    {
        /* Set the new Page status to RECEIVE_DATA status */
        retval = Flash_Program(NewPageAddress, RECEIVE_DATA, 0xFFFF);
        /* If program operation was failed, a Flash error code is returned */
        if (retval == HAL_OK)
        {
            retval = Flash_TransferFullPage(ValidPage,NewPage,true,VirtAddress);
        }
    }
    /* Return last operation flash status */
    return retval;
}

#endif /* PMR171_BOARD */

/**
  * @}
  */

/******************* (C) COPYRIGHT 2011 STMicroelectronics *****END OF FILE****/
