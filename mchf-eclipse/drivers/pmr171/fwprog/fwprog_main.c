/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The writer program: start-up, the flash driver (fw_flash_hw_*), the module's UART, the IWDG,
   the screen's lines and the poll loop (docs/serial-update.md §1, §2). Nothing here calls flash. */
#include <string.h>
#include "fwprog_hw.h"
#include "fwprog.h"

/* ---- libc pieces the portable code needs (no newlib in the blob) ---- */
void *memcpy(void *d, const void *s, size_t n) { uint8_t *a = d; const uint8_t *b = s; while (n--) *a++ = *b++; return d; }
void *memmove(void *d, const void *s, size_t n)
{
    uint8_t *a = d; const uint8_t *b = s;
    if (a < b) while (n--) *a++ = *b++;
    else { a += n; b += n; while (n--) *--a = *--b; }
    return d;
}
void *memset(void *d, int c, size_t n) { uint8_t *a = d; while (n--) *a++ = (uint8_t)c; return d; }
int memcmp(const void *x, const void *y, size_t n)
{
    const uint8_t *a = x, *b = y;
    for (; n; n--, a++, b++) if (*a != *b) return *a - *b;
    return 0;
}
size_t strlen(const char *s) { size_t n = 0; while (s[n]) n++; return n; }

/* ---- time and the watchdog ---- */
static uint32_t ms_acc, cyc_last, cyc_ms = 400000u;
uint32_t fp_now_ms(void)
{
    uint32_t d = DWT->CYCCNT - cyc_last, k = d / cyc_ms;
    ms_acc += k;
    cyc_last += k * cyc_ms;
    return ms_acc;
}
void fp_kick(void) { IWDG1->KR = 0xAAAAu; }

/* ---- the Bluetooth module's UART (USART1, 115200, as the app left it), polled into a ring ---- */
#define BT USART1
#define BT_RING 2048u
static uint8_t bt_ring[BT_RING];
static uint16_t bt_w, bt_r;
static void bt_drain(void)
{
    while (BT->ISR & USART_ISR_RXNE) {
        uint8_t b = (uint8_t)BT->RDR;
        uint16_t n = (uint16_t)((bt_w + 1u) % BT_RING);
        if (n != bt_r) { bt_ring[bt_w] = b; bt_w = n; }
    }
    if (BT->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE))
        BT->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF;
}
static void bt_init(void)
{
    BT->CR1 &= ~(USART_CR1_RXNEIE | USART_CR1_TXEIE | USART_CR1_TCIE | USART_CR1_IDLEIE | USART_CR1_PEIE);
    BT->CR3 &= ~(USART_CR3_DMAR | USART_CR3_DMAT | USART_CR3_EIE);
    BT->ICR = 0xFFFFFFFFu;
}
static void bt_send(const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        uint32_t t = fp_now_ms();
        while (!(BT->ISR & USART_ISR_TXE)) {
            fp_service();
            if (fp_now_ms() - t > 20u) return;      /* the module stopped taking bytes: drop the frame */
        }
        BT->TDR = p[i];
    }
}

void fp_service(void) { fp_kick(); bt_drain(); fpu_poll(); }
void fp_delay_ms(uint32_t ms) { uint32_t t = fp_now_ms(); while (fp_now_ms() - t < ms) fp_service(); }

/* ---- the flash driver: the only code that touches the flash registers. One sector at a time,
   SER and SNB cleared after each; KEYR1 and KEYR2 only, never OPTKEYR. ---- */
#define FL_BASE   0x52002000u
#define FL_KEYR(b) (*(volatile uint32_t *)(FL_BASE + 0x004u + (b) * 0x100u))
#define FL_CR(b)   (*(volatile uint32_t *)(FL_BASE + 0x00Cu + (b) * 0x100u))
#define FL_SR(b)   (*(volatile uint32_t *)(FL_BASE + 0x010u + (b) * 0x100u))
#define FL_CCR(b)  (*(volatile uint32_t *)(FL_BASE + 0x014u + (b) * 0x100u))
#define CR_LOCK 0x1u
#define CR_PG 0x2u
#define CR_SER 0x4u
#define CR_PSIZE32 0x20u
#define CR_PSIZE 0x30u
#define CR_START 0x80u
#define CR_SNB 0x700u
#define SR_BUSY 0x7u                 /* BSY, WBNE, QW */
#define SR_ERR 0x006E0000u           /* WRPERR, PGSERR, STRBERR, INCERR, OPERR */
#define SR_DBECC 0x04000000u
#define CCR_ALL 0x0FEF0000u

int fw_flash_hw_wait(uint32_t bank, uint32_t limit_ms)
{
    uint32_t t = fp_now_ms(), e;
    while (FL_SR(bank) & SR_BUSY) {
        fp_service();                /* the erase runs on: the watchdog, the UART and USB's control go on */
        if (fp_now_ms() - t > limit_ms) return -1;
    }
    e = FL_SR(bank) & SR_ERR;
    FL_CCR(bank) = CCR_ALL;
    return e ? -1 : 0;
}

static int fw_flash_hw_unlock(uint32_t bank)
{
    if (FL_CR(bank) & CR_LOCK) { FL_KEYR(bank) = 0x45670123u; FL_KEYR(bank) = 0xCDEF89ABu; }
    return (FL_CR(bank) & CR_LOCK) ? -1 : 0;
}

static int fw_flash_hw_erase(void *ctx, uint32_t sector)
{
    uint32_t bank = sector >= 8u, r;
    (void)ctx;
    if (!fw_guard_sector(sector)) return -1;
    if (fw_flash_hw_wait(bank, 100u) || fw_flash_hw_unlock(bank)) return -1;
    FL_CCR(bank) = CCR_ALL;
    FL_CR(bank) = (FL_CR(bank) & ~(CR_SNB | CR_PSIZE | CR_PG)) | CR_PSIZE32 | CR_SER | ((sector & 7u) << 8);
    FL_CR(bank) |= CR_START;
    __DSB();
    r = (uint32_t)fw_flash_hw_wait(bank, 10000u);
    FL_CR(bank) &= ~(CR_SER | CR_SNB);
    FL_CR(bank) |= CR_LOCK;
    return r ? -1 : 0;
}

static int fw_flash_hw_program(void *ctx, uint32_t addr, const uint8_t *word)
{
    uint32_t bank = addr >= 0x08100000u, w[8], r;
    volatile uint32_t *dst = (volatile uint32_t *)addr;
    (void)ctx;
    if (!fw_guard_range(addr, FW_WORD) || (addr & 31u)) return -1;
    memcpy(w, word, sizeof w);
    if (fw_flash_hw_wait(bank, 100u) || fw_flash_hw_unlock(bank)) return -1;
    FL_CCR(bank) = CCR_ALL;
    FL_CR(bank) = (FL_CR(bank) & ~(CR_SNB | CR_PSIZE | CR_SER)) | CR_PSIZE32 | CR_PG;
    for (int i = 0; i < 8; i++) dst[i] = w[i];
    __ISB();
    __DSB();
    r = (uint32_t)fw_flash_hw_wait(bank, 100u);
    FL_CR(bank) &= ~CR_PG;
    FL_CR(bank) |= CR_LOCK;
    return r ? -1 : 0;
}

static int fw_flash_hw_read(void *ctx, uint32_t addr, uint8_t *dst, uint32_t len)
{
    uint32_t bank = addr >= 0x08100000u, bad;
    (void)ctx;
    FL_CCR(bank) = SR_DBECC;
    memcpy(dst, (const void *)addr, len);
    __DSB();
    bad = FL_SR(bank) & SR_DBECC;
    FL_CCR(bank) = SR_DBECC;
    return bad ? 1 : 0;
}

/* ---- the dispatch, the screen, the end ---- */
static fwp_t P;
static uint8_t shown_state = 0xFF;
static uint32_t shown_next = 0xFFFFFFFFu, shown_ms;

static uint32_t op_now(void *ctx) { (void)ctx; return fp_now_ms(); }
static void op_kick(void *ctx) { (void)ctx; fp_kick(); }
static void op_changed(void *ctx) { (void)ctx; fwp_push_state(&P); }
static void send_cb(void *ctx, uint8_t link, const uint8_t *p, size_t n)
{
    (void)ctx;
    if (link == FW_LINK_USB) (void)fpu_send(p, n);
    else bt_send(p, n);
}

static char *put_u(char *o, uint32_t v)
{
    char t[10]; int n = 0;
    do { t[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) *o++ = t[--n];
    *o = 0;
    return o;
}
static char *put_s(char *o, const char *s) { while (*s) *o++ = *s++; *o = 0; return o; }

static void show(void)
{
    fw_status_t st;
    char line[32], *o = line;
    uint32_t now = fp_now_ms();
    fw_status(&P.fw, &st);
    if (st.state == shown_state && (st.next == shown_next || now - shown_ms < 250u)) return;
    shown_ms = now;
    shown_next = st.next;
    switch (st.state) {
    case FW_S_ERASING: o = put_s(o, "ERASING "); o = put_u(o, st.erased); o = put_s(o, "/"); put_u(o, st.to_erase); break;
    case FW_S_RECEIVING: o = put_s(o, "WRITING "); o = put_u(o, st.size ? (uint32_t)((uint64_t)st.next * 100u / st.size) : 0); put_s(o, "%"); break;
    case FW_S_CHECKING: put_s(o, "CHECKING"); break;
    case FW_S_VECTORS: put_s(o, "FINISHING"); break;
    case FW_S_DONE: put_s(o, "DONE. RESTARTING"); break;
    case FW_S_FAILED:
        o = put_s(o, "FAILED: ");
        if (st.reason == FW_R_FLASH) { o = put_s(o, "FLASH SECTOR "); put_u(o, st.flash_sector); }
        else if (st.reason == FW_R_SHA) put_s(o, "IMAGE CHECK");
        else put_u(o, st.reason);
        break;
    case FW_S_WAITING: put_s(o, "WAITING FOR THE APP"); break;
    case FW_S_REFUSED: o = put_s(o, "REFUSED: "); put_u(o, st.reason); break;
    default: put_s(o, "READY"); break;
    }
    fpl_line(3, line, st.state == FW_S_FAILED ? 0xF800u : 0xFFFFu);
    if (st.state != shown_state && st.state == FW_S_ERASING) fpl_bar(st.erased, st.to_erase ? st.to_erase : 1u);
    else if (st.state == FW_S_ERASING) fpl_bar(st.erased, st.to_erase ? st.to_erase : 1u);
    else if (st.state == FW_S_RECEIVING) fpl_bar(st.next, st.size ? st.size : 1u);
    else if (st.state >= FW_S_CHECKING && st.state <= FW_S_DONE) fpl_bar(1, 1);
    shown_state = st.state;
}

static void finish(void)
{
    uint32_t t = fp_now_ms();
    show();
    while (fp_now_ms() - t < 1000u && !(fpu_idle() && (BT->ISR & USART_ISR_TC))) fp_service();
    *(volatile uint32_t *)0x38000000u = 0x55u;   /* the stock bootloader's "rebooted" mark: its own check runs */
    __DSB();
    NVIC_SystemReset();
}

static void stop(const char *why)
{
    fpl_line(3, why, 0xF800u);
    fpl_line(5, "DO NOT REMOVE THE BATTERY", 0xFFE0u);
    for (;;) fp_kick();
}

void fp_fault(void)
{
    char line[32], *o = put_s(line, "WRITER FAULT ");
    put_u(o, SCB->CFSR);
    stop(line);
}

static uint8_t buf[256];

int main(void)
{
    const fw_handoff_t *h = (const fw_handoff_t *)FW_HANDOFF_ADDR;
    fw_ops_t ops = { 0 };
    fw_config_t cfg;
    fw_begin_t b;
    uint32_t resets;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    fpl_init();
    fpl_line(0, "OPENPMR UPDATE", 0x07FFu);
    fpl_line(5, "DO NOT REMOVE THE BATTERY", 0xFFE0u);
    if (h->magic != FW_HANDOFF_MAGIC || h->version != FW_HANDOFF_VERSION || h->size != sizeof *h ||
        h->crc != fw_crc32(0, h, offsetof(fw_handoff_t, crc)))
        stop("HANDOFF BAD: RESTART");
    if (h->core_hz >= 1000000u) cyc_ms = h->core_hz / 1000u;
    bt_init();
    fpu_init(h);
    resets = fpu_resets();

    ops.erase = fw_flash_hw_erase;
    ops.program = fw_flash_hw_program;
    ops.read = fw_flash_hw_read;
    ops.now_ms = op_now;
    ops.kick = op_kick;
    ops.changed = op_changed;
    fw_config_default(&cfg, h->model, h->variant);
    cfg.floor_mv = h->floor_mv;
    cfg.takeover_links = h->takeover_links;
    fwp_init(&P, &ops, &cfg, h->battery_mv, send_cb, NULL);
    b.size = h->image_size;
    memcpy(b.sha256, h->sha256, 32);
    b.model = h->image_model;
    b.variant = h->image_variant;
    b.chunk = h->chunk;
    memcpy(b.first, h->first, 32);
    (void)fwp_start(&P, h->link, &b);

    for (;;) {
        size_t n;
        fp_service();
        if (fpu_resets() != resets) { resets = fpu_resets(); fwp_link_lost(&P, FW_LINK_USB); }
        while ((n = fpu_read(buf, sizeof buf)) > 0) fwp_rx(&P, FW_LINK_USB, buf, n, fp_now_ms());
        for (n = 0; bt_r != bt_w && n < sizeof buf; n++) { buf[n] = bt_ring[bt_r]; bt_r = (uint16_t)((bt_r + 1u) % BT_RING); }
        if (n) fwp_rx(&P, FW_LINK_BT, buf, n, fp_now_ms());
        fw_poll(&P.fw);
        show();
        if (fwp_done(&P)) finish();
    }
}

/* ---- start-up: the vectors in ITCM at 0, .data from ITCM to DTCM ---- */
extern uint32_t _sidata[], _sdata[], _edata[], _sbss[], _ebss[], _estack[];
void fp_reset(void)
{
    uint32_t *s = _sidata, *d = _sdata;
    while (d < _edata) *d++ = *s++;
    for (d = _sbss; d < _ebss;) *d++ = 0;
    main();
    for (;;) fp_kick();
}
__attribute__((section(".isr_vector"), used))
void (*const fp_vectors[16])(void) = {
    (void (*)(void))_estack, fp_reset, fp_fault, fp_fault, fp_fault, fp_fault, fp_fault, 0, 0, 0, 0,
    fp_fault, fp_fault, 0, fp_fault, fp_fault,
};
