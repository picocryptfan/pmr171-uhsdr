/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The serial update's handoff (docs/serial-update.md §1): the app's update glue calls
   Pmr171Update_Handoff() after the confirm; it stops the app and starts the writer
   (drivers/pmr171/fwprog), carried in sectors 8-9 as pmr171_fwprog_blob. Nothing returns. */
#include "uhsdr_board.h"
#include "usbd_def.h"
#include "fw_handoff.h"
#include <stddef.h>
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;
extern const uint8_t pmr171_fwprog_blob[], pmr171_fwprog_blob_end[];

static fw_handoff_t blk;

static uint32_t crc32(const void *p, size_t n)   /* IEEE, as fw_crc32(0, ...) */
{
    const uint8_t *b = p;
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *b++;
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

static void add(uint8_t type, uint8_t index, const uint8_t *p, uint16_t len)
{
    if (!p || !len || blk.n_desc >= FW_HANDOFF_DESC_MAX || blk.desc_used + len > FW_HANDOFF_DESC_BYTES) return;
    blk.desc[blk.n_desc] = (fw_handoff_desc_t){ type, index, blk.desc_used, len };
    memcpy(blk.desc_bytes + blk.desc_used, p, len);
    blk.desc_used += len;
    blk.n_desc++;
}

void Pmr171Update_Handoff(const fw_handoff_t *h)
{
    USBD_HandleTypeDef *u = &hUsbDeviceFS;
    uint16_t len = 0;
    uint32_t n = (uint32_t)(pmr171_fwprog_blob_end - pmr171_fwprog_blob), sp, pc;
    volatile uint32_t *itcm = (volatile uint32_t *)0x00000000u;

    /* the block, with the app's USB descriptors as the app answers them, while USB still runs */
    memset(&blk, 0, sizeof blk);
    memcpy(&blk, h, offsetof(fw_handoff_t, n_desc));
    blk.magic = FW_HANDOFF_MAGIC;
    blk.version = FW_HANDOFF_VERSION;
    blk.size = sizeof blk;
    blk.core_hz = SystemCoreClock;
    if (u->pDesc) {
        add(1, 0, u->pDesc->GetDeviceDescriptor(USBD_SPEED_FULL, &len), len);
        add(3, USBD_IDX_LANGID_STR, u->pDesc->GetLangIDStrDescriptor(USBD_SPEED_FULL, &len), len);
        add(3, USBD_IDX_MFC_STR, u->pDesc->GetManufacturerStrDescriptor(USBD_SPEED_FULL, &len), len);
        add(3, USBD_IDX_PRODUCT_STR, u->pDesc->GetProductStrDescriptor(USBD_SPEED_FULL, &len), len);
        add(3, USBD_IDX_SERIAL_STR, u->pDesc->GetSerialStrDescriptor(USBD_SPEED_FULL, &len), len);
        add(3, USBD_IDX_CONFIG_STR, u->pDesc->GetConfigurationStrDescriptor(USBD_SPEED_FULL, &len), len);
        add(3, USBD_IDX_INTERFACE_STR, u->pDesc->GetInterfaceStrDescriptor(USBD_SPEED_FULL, &len), len);
    }
    if (u->pClass && u->pClass->GetFSConfigDescriptor)
        add(2, 0, u->pClass->GetFSConfigDescriptor(&len), len);
    blk.crc = crc32(&blk, offsetof(fw_handoff_t, crc));
    if (n == 0 || n > 0x10000u) return;            /* no writer in this image */

    /* interrupts off, every line disabled and its pending bit cleared, SysTick off */
    __disable_irq();
    for (unsigned i = 0; i < 8; i++) { NVIC->ICER[i] = 0xFFFFFFFFu; NVIC->ICPR[i] = 0xFFFFFFFFu; }
    SysTick->CTRL = 0;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    /* DMA stopped: audio, display, ADC */
    for (unsigned i = 0; i < 8; i++) {
        ((DMA_Stream_TypeDef *)((uint32_t)DMA1_Stream0 + 0x18u * i))->CR &= ~DMA_SxCR_EN;
        ((DMA_Stream_TypeDef *)((uint32_t)DMA2_Stream0 + 0x18u * i))->CR &= ~DMA_SxCR_EN;
        ((BDMA_Channel_TypeDef *)((uint32_t)BDMA_Channel0 + 0x14u * i))->CCR &= ~BDMA_CCR_EN;
    }
    for (unsigned i = 0; i < 16; i++) ((MDMA_Channel_TypeDef *)((uint32_t)MDMA_Channel0 + 0x40u * i))->CCR &= ~MDMA_CCR_EN;
    /* the app's USB device stopped and the pull-up dropped (registers only: HAL_Delay needs SysTick) */
    USB_OTG_FS->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
    ((USB_OTG_DeviceTypeDef *)(USB2_OTG_FS_PERIPH_BASE + USB_OTG_DEVICE_BASE))->DCTL |= USB_OTG_DCTL_SDIS;
    /* D-cache cleaned and off (the I-cache too: the writer runs from ITCM) */
    SCB_CleanDCache();
    SCB_DisableDCache();
    SCB_DisableICache();
    /* the copy (ITCM's 0 hidden from the compiler's null checks), the block, the jump */
    __asm__ volatile ("" : "+r"(itcm));
    for (uint32_t i = 0; i < (n + 3u) / 4u; i++) itcm[i] = ((const uint32_t *)pmr171_fwprog_blob)[i];
    memcpy((void *)FW_HANDOFF_ADDR, &blk, sizeof blk);
    __DSB();
    __ISB();
    SCB->VTOR = 0;
    __DSB();
    sp = itcm[0];
    pc = itcm[1];
    __asm__ volatile ("msr msp, %0\n\tbx %1" : : "r"(sp), "r"(pc) : "memory");
    for (;;) {}
}
