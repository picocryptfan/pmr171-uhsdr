/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The writer's USB device: its own small stack on the core the app's CDC uses (OTG_FS), polled,
   answering with the app's descriptors byte for byte (handed over in fw_handoff_t), so the host
   sees the same device come back. The CDC data endpoints carry the frames; the other interfaces'
   alternate settings are accepted and their endpoints stay off (docs/serial-update.md §1). */
#include <string.h>
#include "fwprog_hw.h"

#define UB   USB2_OTG_FS_PERIPH_BASE
#define G    ((USB_OTG_GlobalTypeDef *)UB)
#define DV   ((USB_OTG_DeviceTypeDef *)(UB + USB_OTG_DEVICE_BASE))
#define IEP(i) ((USB_OTG_INEndpointTypeDef *)(UB + USB_OTG_IN_ENDPOINT_BASE + (i) * USB_OTG_EP_REG_SIZE))
#define OEP(i) ((USB_OTG_OUTEndpointTypeDef *)(UB + USB_OTG_OUT_ENDPOINT_BASE + (i) * USB_OTG_EP_REG_SIZE))
#define FIFO(i) (*(volatile uint32_t *)(UB + USB_OTG_FIFO_BASE + (i) * USB_OTG_FIFO_SIZE))
#define NEP 9u
#define RING 2048u

static const fw_handoff_t *H;
static uint8_t setup[8], configured, cdc_in, cdc_out, cdc_mps = 64, alt[16], busy_in, in_poll, rearm_out;
static uint8_t out_req;
static uint16_t out_want;
static uint8_t line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };   /* 115200 8N1 until the host sets it */
static uint8_t ring[RING];
static uint16_t ring_w, ring_r;
static uint32_t resets;

uint32_t fpu_resets(void) { return resets; }
static uint16_t ring_room(void) { return (uint16_t)((ring_r + RING - ring_w - 1u) % RING); }

static const uint8_t *find_desc(uint8_t type, uint8_t index, uint16_t *len)
{
    for (unsigned i = 0; i < H->n_desc && i < FW_HANDOFF_DESC_MAX; i++)
        if (H->desc[i].type == type && (type != 3 || H->desc[i].index == index)) {
            *len = H->desc[i].len;
            return H->desc_bytes + H->desc[i].off;
        }
    return NULL;
}

static void read_fifo(uint8_t *dst, uint16_t n, uint16_t cap)
{
    for (uint16_t i = 0; i < n; i += 4) {
        uint32_t w = FIFO(0);
        for (uint16_t k = 0; k < 4 && i + k < n; k++)
            if (dst && i + k < cap) dst[i + k] = (uint8_t)(w >> (8 * k));
    }
}

static void write_fifo(uint8_t ep, const uint8_t *p, uint16_t n)
{
    for (uint16_t i = 0; i < n; i += 4) {
        uint32_t w = 0;
        for (uint16_t k = 0; k < 4 && i + k < n; k++) w |= (uint32_t)p[i + k] << (8 * k);
        FIFO(ep) = w;
    }
}

static void flush_tx(uint8_t num)   /* num 0x10: every TX FIFO */
{
    uint32_t n = 0;
    G->GRSTCTL = USB_OTG_GRSTCTL_TXFFLSH | ((uint32_t)num << USB_OTG_GRSTCTL_TXFNUM_Pos);
    while ((G->GRSTCTL & USB_OTG_GRSTCTL_TXFFLSH) && ++n < 200000u) {}
}

static void ep0_out_arm(void)
{
    OEP(0)->DOEPTSIZ = (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) | (1u << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | 64u;
    OEP(0)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
}

static int wait_in(uint8_t ep, uint32_t limit_ms)
{
    uint32_t t = fp_now_ms();
    while (!(IEP(ep)->DIEPINT & USB_OTG_DIEPINT_XFRC)) {
        fp_kick();
        if ((G->GINTSTS & USB_OTG_GINTSTS_USBRST) || fp_now_ms() - t > limit_ms) return -1;
    }
    IEP(ep)->DIEPINT = USB_OTG_DIEPINT_XFRC;
    return 0;
}

static void abort_in(uint8_t ep)
{
    uint32_t t = fp_now_ms();
    if (IEP(ep)->DIEPCTL & USB_OTG_DIEPCTL_EPENA) {
        IEP(ep)->DIEPCTL |= USB_OTG_DIEPCTL_SNAK | USB_OTG_DIEPCTL_EPDIS;
        while ((IEP(ep)->DIEPCTL & USB_OTG_DIEPCTL_EPENA) && fp_now_ms() - t < 5u) fp_kick();
    }
    flush_tx(ep);
    IEP(ep)->DIEPINT = 0xFFFFu;
}

/* a control IN data stage (or a zero-length status): short packets end it */
static void ep0_in(const uint8_t *p, uint16_t n, uint16_t want)
{
    uint16_t total;
    if (n > want) n = want;
    total = n;
    for (;;) {
        uint16_t k = n > 64u ? 64u : n;
        IEP(0)->DIEPINT = USB_OTG_DIEPINT_XFRC;
        IEP(0)->DIEPTSIZ = (1u << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | k;
        IEP(0)->DIEPCTL |= USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK;
        if (k) write_fifo(0, p, k);
        if (wait_in(0, 200u)) { abort_in(0); return; }
        p += k;
        n = (uint16_t)(n - k);
        if (k < 64u || (n == 0 && total >= want)) break;
    }
}

static void ep0_stall(void)
{
    IEP(0)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
    OEP(0)->DOEPCTL |= USB_OTG_DOEPCTL_STALL;
}

/* walk the configuration descriptor: open alternate setting 0's bulk and interrupt endpoints,
   find the CDC data interface's (class 0x0A) bulk pair. Isochronous ones stay off. */
static void walk(int open)
{
    uint16_t len, i = 0;
    const uint8_t *c = find_desc(2, 0, &len);
    uint8_t cls = 0, alt0 = 0;
    if (!c) return;
    while (i + 2u <= len && c[i] >= 2u) {
        const uint8_t *d = c + i;
        if (d[1] == 4 && d[0] >= 9) { alt0 = d[3] == 0; cls = d[5]; }
        if (d[1] == 5 && d[0] >= 7 && alt0) {
            uint8_t ep = d[2] & 0x0Fu, type = d[3] & 3u;
            uint16_t mps = (uint16_t)((d[4] | (d[5] << 8)) & 0x7FFu);
            if (ep && ep < NEP && (type == 2u || type == 3u)) {
                if (cls == 0x0A && type == 2u) { if (d[2] & 0x80u) cdc_in = ep; else { cdc_out = ep; cdc_mps = (uint8_t)mps; } }
                if (open && (d[2] & 0x80u)) {
                    IEP(ep)->DIEPCTL = mps | ((uint32_t)type << USB_OTG_DIEPCTL_EPTYP_Pos) | ((uint32_t)ep << USB_OTG_DIEPCTL_TXFNUM_Pos) |
                                       USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_SD0PID_SEVNFRM | USB_OTG_DIEPCTL_SNAK;
                } else if (open) {
                    OEP(ep)->DOEPCTL = mps | ((uint32_t)type << USB_OTG_DOEPCTL_EPTYP_Pos) | USB_OTG_DOEPCTL_USBAEP | USB_OTG_DOEPCTL_SD0PID_SEVNFRM;
                    OEP(ep)->DOEPTSIZ = (1u << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | mps;
                    OEP(ep)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
                }
            }
        }
        i = (uint16_t)(i + d[0]);
    }
}

static void on_setup(void)
{
    uint8_t rt = setup[0], rq = setup[1], b[2] = { 0, 0 };
    uint16_t wv = (uint16_t)(setup[2] | setup[3] << 8), wi = (uint16_t)(setup[4] | setup[5] << 8);
    uint16_t wl = (uint16_t)(setup[6] | setup[7] << 8), n;
    const uint8_t *d;
    static const uint8_t zero[64];

    ep0_out_arm();
    if ((rt & 0x60u) == 0) {                       /* standard */
        switch (rq) {
        case 6:                                    /* GET_DESCRIPTOR: the app's, byte for byte */
            if ((d = find_desc((uint8_t)(wv >> 8), (uint8_t)wv, &n)) != NULL) { ep0_in(d, n, wl); return; }
            break;
        case 5:                                    /* SET_ADDRESS: set before the status stage */
            DV->DCFG = (DV->DCFG & ~USB_OTG_DCFG_DAD) | ((uint32_t)(wv & 0x7Fu) << USB_OTG_DCFG_DAD_Pos);
            ep0_in(NULL, 0, 0);
            return;
        case 9:                                    /* SET_CONFIGURATION */
            configured = (uint8_t)wv;
            if (configured) walk(1);
            ep0_in(NULL, 0, 0);
            return;
        case 8: b[0] = configured; ep0_in(b, 1, wl); return;
        case 0: ep0_in(b, 2, wl); return;          /* GET_STATUS */
        case 11: if (wi < 16u) alt[wi] = (uint8_t)wv; ep0_in(NULL, 0, 0); return;   /* SET_INTERFACE: accepted */
        case 10: b[0] = wi < 16u ? alt[wi] : 0; ep0_in(b, 1, wl); return;
        case 1: case 3: ep0_in(NULL, 0, 0); return;   /* CLEAR_FEATURE, SET_FEATURE */
        default: break;
        }
        ep0_stall();
        return;
    }
    if ((rt & 0x60u) == 0x20u) {                   /* class: CDC's line coding, audio's controls */
        if (rt & 0x80u) {
            if (rq == 0x21u) ep0_in(line_coding, 7, wl);
            else ep0_in(zero, wl > 64u ? 64u : wl, wl);
            return;
        }
        if (wl == 0) { ep0_in(NULL, 0, 0); return; }
        out_req = rq;
        out_want = wl;                             /* the data stage comes as OUT packets */
        return;
    }
    ep0_stall();
}

static void on_reset(void)
{
    resets++;
    configured = 0;
    busy_in = 0;
    rearm_out = 0;
    out_want = 0;
    memset(alt, 0, sizeof alt);
    DV->DCFG &= ~USB_OTG_DCFG_DAD;
    for (uint8_t i = 1; i < NEP; i++) {
        if (IEP(i)->DIEPCTL & USB_OTG_DIEPCTL_EPENA) IEP(i)->DIEPCTL |= USB_OTG_DIEPCTL_SNAK | USB_OTG_DIEPCTL_EPDIS;
        IEP(i)->DIEPCTL &= ~USB_OTG_DIEPCTL_USBAEP;
        if (OEP(i)->DOEPCTL & USB_OTG_DOEPCTL_EPENA) OEP(i)->DOEPCTL |= USB_OTG_DOEPCTL_SNAK | USB_OTG_DOEPCTL_EPDIS;
        OEP(i)->DOEPCTL &= ~USB_OTG_DOEPCTL_USBAEP;
        IEP(i)->DIEPINT = 0xFFFFu;
        OEP(i)->DOEPINT = 0xFFFFu;
    }
    flush_tx(0x10);
    DV->DIEPMSK = USB_OTG_DIEPMSK_XFRCM;
    DV->DOEPMSK = USB_OTG_DOEPMSK_STUPM | USB_OTG_DOEPMSK_XFRCM;
    DV->DAINTMSK = 0xFFFFFFFFu;
    ep0_out_arm();
}

void fpu_poll(void)
{
    uint32_t gs;
    if (in_poll || !H) return;
    in_poll = 1;
    gs = G->GINTSTS;
    if (gs & USB_OTG_GINTSTS_USBRST) { G->GINTSTS = USB_OTG_GINTSTS_USBRST; on_reset(); }
    if (gs & USB_OTG_GINTSTS_ENUMDNE) {
        G->GINTSTS = USB_OTG_GINTSTS_ENUMDNE;
        IEP(0)->DIEPCTL &= ~USB_OTG_DIEPCTL_MPSIZ;   /* 64 bytes */
        DV->DCTL |= USB_OTG_DCTL_CGINAK;
    }
    if (gs & USB_OTG_GINTSTS_USBSUSP) G->GINTSTS = USB_OTG_GINTSTS_USBSUSP;
    while (G->GINTSTS & USB_OTG_GINTSTS_RXFLVL) {
        uint32_t st = G->GRXSTSP;
        uint8_t ep = (uint8_t)(st & USB_OTG_GRXSTSP_EPNUM), ps = (uint8_t)((st & USB_OTG_GRXSTSP_PKTSTS) >> USB_OTG_GRXSTSP_PKTSTS_Pos);
        uint16_t n = (uint16_t)((st & USB_OTG_GRXSTSP_BCNT) >> USB_OTG_GRXSTSP_BCNT_Pos);
        if (ps == 6u) read_fifo(setup, n, sizeof setup);             /* SETUP data */
        else if (ps == 2u && n) {                                    /* OUT data */
            uint8_t tmp[64];
            read_fifo(tmp, n, sizeof tmp);
            if (ep == 0 && out_want) {
                if (out_req == 0x20u && n >= 7u) memcpy(line_coding, tmp, 7);
                out_want = n >= out_want ? 0 : (uint16_t)(out_want - n);
                if (!out_want) ep0_in(NULL, 0, 0); else ep0_out_arm();
            } else if (ep && ep == cdc_out) {
                for (uint16_t k = 0; k < n && k < sizeof tmp; k++) { ring[ring_w] = tmp[k]; ring_w = (uint16_t)((ring_w + 1u) % RING); }
            }
        } else if (ps == 3u && ep && ep == cdc_out) rearm_out = 1;   /* OUT transfer complete */
    }
    if (OEP(0)->DOEPINT & USB_OTG_DOEPINT_STUP) { OEP(0)->DOEPINT = USB_OTG_DOEPINT_STUP; on_setup(); }
    if (OEP(0)->DOEPINT & USB_OTG_DOEPINT_XFRC) { OEP(0)->DOEPINT = USB_OTG_DOEPINT_XFRC; ep0_out_arm(); }
    if (rearm_out && configured && ring_room() >= cdc_mps) {      /* NAK the host while the ring is full */
        rearm_out = 0;
        OEP(cdc_out)->DOEPINT = 0xFFFFu;
        OEP(cdc_out)->DOEPTSIZ = (1u << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | cdc_mps;
        OEP(cdc_out)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
    }
    in_poll = 0;
}

size_t fpu_read(uint8_t *dst, size_t cap)
{
    size_t n = 0;
    while (n < cap && ring_r != ring_w) { dst[n++] = ring[ring_r]; ring_r = (uint16_t)((ring_r + 1u) % RING); }
    return n;
}

int fpu_idle(void) { return !busy_in || (IEP(cdc_in)->DIEPINT & USB_OTG_DIEPINT_XFRC); }

int fpu_send(const uint8_t *p, size_t n)
{
    uint8_t ep = cdc_in;
    uint32_t pk;
    if (!configured || !ep || !n) return -1;
    if (busy_in && wait_in(ep, 100u)) { abort_in(ep); busy_in = 0; return -1; }
    busy_in = 0;
    pk = (uint32_t)((n + 63u) / 64u);
    IEP(ep)->DIEPINT = USB_OTG_DIEPINT_XFRC;
    IEP(ep)->DIEPTSIZ = (pk << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | (uint32_t)n;
    IEP(ep)->DIEPCTL |= USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK;
    while (n) {
        uint16_t k = n > 64u ? 64u : (uint16_t)n;
        uint32_t t = fp_now_ms();
        while ((IEP(ep)->DTXFSTS & USB_OTG_DTXFSTS_INEPTFSAV) < (uint32_t)((k + 3u) / 4u)) {
            fp_service();
            if (fp_now_ms() - t > 100u || !configured) { abort_in(ep); return -1; }   /* the host isn't reading */
        }
        write_fifo(ep, p, k);
        p += k;
        n -= k;
    }
    busy_in = 1;
    return 0;
}

void fpu_init(const fw_handoff_t *h)
{
    uint32_t a;
    H = NULL;                                       /* no polling until the core is set up */
    G->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
    DV->DCTL |= USB_OTG_DCTL_SDIS;                  /* the pull-up stays dropped for 200 ms */
    G->GINTMSK = 0;
    for (uint8_t i = 0; i < NEP; i++) {
        if (IEP(i)->DIEPCTL & USB_OTG_DIEPCTL_EPENA) IEP(i)->DIEPCTL |= USB_OTG_DIEPCTL_SNAK | USB_OTG_DIEPCTL_EPDIS;
        if (OEP(i)->DOEPCTL & USB_OTG_DOEPCTL_EPENA) OEP(i)->DOEPCTL |= USB_OTG_DOEPCTL_SNAK | USB_OTG_DOEPCTL_EPDIS;
    }
    fp_delay_ms(2);
    for (uint8_t i = 0; i < NEP; i++) { IEP(i)->DIEPINT = 0xFFFFu; OEP(i)->DOEPINT = 0xFFFFu; }
    H = h;
    walk(0);                                        /* which IN endpoint carries the frames */
    G->GRXFSIZ = 128u;                              /* words: 128 RX, 32 for EP0, 64 the CDC IN, 8 each other */
    G->DIEPTXF0_HNPTXFSIZ = (32u << 16) | 128u;
    a = 160u;
    for (uint8_t i = 1; i < NEP; i++) {
        uint32_t sz = i == cdc_in ? 64u : 8u;
        G->DIEPTXF[i - 1u] = (sz << 16) | a;
        a += sz;
    }
    flush_tx(0x10);
    G->GRSTCTL = USB_OTG_GRSTCTL_RXFFLSH;
    for (a = 0; (G->GRSTCTL & USB_OTG_GRSTCTL_RXFFLSH) && a < 200000u; a++) {}
    G->GINTSTS = 0xFFFFFFFFu;
    in_poll = 1;                                    /* the 200 ms with nothing to answer */
    fp_delay_ms(200);
    in_poll = 0;
    DV->DCTL &= ~USB_OTG_DCTL_SDIS;
}
