/* PMR-171 flash guard: the only flash this firmware may ever erase or program.
 *
 * STM32H743, 2 MB in 16 sectors of 128 KB (bank 1: 0-7, bank 2: 8-15):
 *   sector 0       0x08000000  stock bootloader
 *   sectors 1-9    0x08020000  this firmware
 *   sectors 10-11  0x08140000  the old settings page: read once by the migration, never written
 *   sectors 12-13  0x08180000  the combined store (firmware/chanstore/chs2.h)
 *   sectors 14-15  0x081C0000  the unit's own config and calibration
 * Everything outside sectors 12-13 is refused. Plain C, no HAL and no bool
 * (uhsdr_types.h has its own), so the host
 * test (pmr171_flash_guard_test.c, run by tools/build-uhsdr.sh) can check it. */
#ifndef PMR171_FLASH_GUARD_H
#define PMR171_FLASH_GUARD_H

#include <stdint.h>

#define PMR171_FLASH_BASE           ((uint32_t)0x08000000)
#define PMR171_FLASH_SECTOR_SIZE    ((uint32_t)0x20000)
#define PMR171_FLASH_SECTORS        16
#define PMR171_FLASH_WRITABLE_START ((uint32_t)0x08180000)
#define PMR171_FLASH_WRITABLE_END   ((uint32_t)0x081C0000) /* exclusive */

/* nonzero only if [addr, addr + len) lies wholly in sectors 12-13 */
static inline int pmr171_flash_writable(uint32_t addr, uint32_t len)
{
    return len != 0 && addr >= PMR171_FLASH_WRITABLE_START
        && addr < PMR171_FLASH_WRITABLE_END
        && len <= PMR171_FLASH_WRITABLE_END - addr;
}

/* sector counts across both banks (0-15) */
static inline int pmr171_flash_sector_writable(uint32_t sector)
{
    return sector < PMR171_FLASH_SECTORS
        && pmr171_flash_writable(PMR171_FLASH_BASE + sector * PMR171_FLASH_SECTOR_SIZE,
                                 PMR171_FLASH_SECTOR_SIZE);
}

#endif
