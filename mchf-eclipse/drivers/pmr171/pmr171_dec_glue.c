/*
 * PMR-171: NavTex, DSC (MF/HF on USB audio, channel 70 on FM audio), Feld Hell and
 * APRS (AFSK 1200 on FM audio; each frame a PACKET and a screen line) receive, receive only. The audio interrupt copies each block into a ring; each
 * main-loop pass drains a bounded slice into the decoder (firmware/decrx brings it
 * to the decoder's rate), sends one DECODE record to the links and puts the text on
 * UHSDR's decoder text box. TX on or a key-up on its way: nothing copied, the ring
 * drained and dropped, nothing fed. Runs beside FT8: each decoder is a few per cent
 * of the CPU at most, and FT8's decode slices are bounded on their own.
 */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "cat_driver.h"
#include "ui_driver.h"
#include "ui_lcd_hy28.h"
#include "ui_spectrum.h"
#include "decrx.h"
#include "oproto.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_dec_glue.h"
#include "pmr171_crypt_glue.h"
#include "pmr171_hop_glue.h"
#include "pmr171_ft8_glue.h"
#include "arena.h"
#include "sstv.h"
#include "wefax.h"
#include "pmr171_aprs_glue.h"   /* the APRS app: frames heard */
#ifndef PMR171_RX_ONLY
#include "audio_driver.h"
#include "pmr171_crypt_clear.h"
#define SSTV_RING_FENCE() __DSB()
#include "sstv_ring.h"
#include "sstv_send.h"
#endif
#include <stdio.h>
#include <string.h>

#define DEC_DRAIN    1024u      /* samples a pass at most: 21 ms of FM audio, 85 ms at 12 kHz */
#define DEC_FLUSH_MS 500u       /* a part-filled text or Hell record goes out after this */

uint8_t pmr171_decoder = DECODER_DEFAULT;

static struct decrx_ring R;
static struct decrx D;
static volatile bool tap_on, tap_fm;
static volatile uint32_t tap_rate, seen_ssb, seen_fm;
static uint8_t open_mode, fail_mode;
static uint32_t open_rate, fail_rate, flush_at;

void Pmr171Dec_AudioTap(const float *x, uint16_t n, uint32_t rate, uint8_t fm)
{
    if (fm) seen_fm = rate; else seen_ssb = rate;
    if (!tap_on || (fm != 0u) != tap_fm || rate != tap_rate) return;
    decrx_ring_push(&R, x, n);
}

static void screen(void *user, char c)
{
    (void)user;
    UiDriver_TextMsgPutChar(c);
}

/* SSTV (6): its receive and a ring of rows for the links, in the mode arena (pmr171_ft8_glue.c) while it's on */
#define SSTV_LINK_ROWS 4u
struct sstv_ram {
    struct sstv_rx rx;
    uint16_t px[SSTV_LINK_ROWS][SSTV_MAXW];
    uint16_t row[SSTV_LINK_ROWS], w[SSTV_LINK_ROWS];
    uint8_t mode[SSTV_LINK_ROWS], pic[SSTV_LINK_ROWS];
};
static struct sstv_ram *S;
static struct arena *SA;
static uint8_t s_pic, s_rh, s_rt;           /* pictures begun; ring rows put and taken */
static uint16_t s_x0, s_last = 0xFFFFu;     /* the oldest row's next part; the last row in */
static uint32_t s_lost;                     /* rows a link missed: the ring was full */

uint8_t Pmr171Dec_Covers(void) { return open_mode == DECRX_SSTV || open_mode == DECRX_WEFAX; }

/* WeFax (7): its receive in the mode arena while it's on, as SSTV's; the lines a minute and IOC from the menu */
uint8_t pmr171_wefax_lpm = PMR171_WEFAX_LPM_DEFAULT, pmr171_wefax_ioc = 0u;
/* and a ring of 4 lines for the links, 4 bits a pixel (3.6 KB): WEFAX_LINE parts, one a main-loop pass */
#define WF_LINK_LINES 4u
#define WF_PACKED     ((WEFAX_MAXW + 1u) / 2u)
struct wefax_ram {
    struct wefax_rx rx;
    uint8_t px[WF_LINK_LINES][WF_PACKED];
    uint16_t line[WF_LINK_LINES], w[WF_LINK_LINES];
    uint8_t pic[WF_LINK_LINES];
};
static uint8_t w_pic, w_rh, w_rt;           /* pictures begun; ring lines put and taken */
static uint16_t w_x0;                       /* the oldest line's next part */
static uint32_t w_lost;                     /* lines a link missed: the ring was full */
static struct { uint8_t state; uint16_t lines; } w_pushed = { 0xFFu, 0 };
static uint8_t w_links;                     /* the ports with a session (LinkState bit 0), last pass */
static bool w_hello;                        /* a session began: WEFAX_STATE to every session, kept while one has no room */
static struct wefax_ram *W;
static uint8_t w_cfg, fail_cfg, w_shown = 0xFFu;    /* the lpm and IOC opened with; the failed open's; the state on the text line */
static volatile uint8_t w_count;                    /* the line count changed: the text line again */
static uint16_t w_lines;                            /* lines of this picture in */

uint16_t Pmr171Wefax_Lpm(void)
{
    static const uint16_t v[PMR171_WEFAX_LPM_MAX + 1u] = { 60u, 90u, 120u, 240u };
    return v[pmr171_wefax_lpm <= PMR171_WEFAX_LPM_MAX ? pmr171_wefax_lpm : PMR171_WEFAX_LPM_DEFAULT];
}
uint16_t Pmr171Wefax_Ioc(void) { return pmr171_wefax_ioc ? 288u : 576u; }
static uint16_t wefax_width(void) { return pmr171_wefax_ioc ? 905u : (uint16_t)WEFAX_MAXW; }   /* pi x IOC */
static uint8_t wefax_cfg(void) { return (uint8_t)(pmr171_wefax_lpm | (pmr171_wefax_ioc << 4)); }

static uint8_t wefax_state(void)
{
    if (!W) return OPROTO_WEFAX_WAITING;
    const struct wefax_rx *r = &W->rx;
    if (r->state == WEFAX_PICTURE) return OPROTO_WEFAX_RECEIVING;
    if (r->state == WEFAX_PHASING) return OPROTO_WEFAX_PHASING;
    return r->stops || r->pictures ? OPROTO_WEFAX_STOPPED : OPROTO_WEFAX_WAITING;
}

/* a line to the spectrum window, box-averaged to its width (320 at most); one line kept in w/dw, so the chart
 * keeps its shape (1 in 5.65 at IOC 576), drawn from the top and over the oldest when the window is full */
static void wefax_draw(uint16_t row, const uint8_t *g, uint16_t w)
{
    static uint16_t line[320];
    const UiArea_t *a = &ts.Layout->SpectrumWindow;
    if (!a->w || !a->h || !w || ts.menu_mode) return;
    const uint32_t dw = a->w > 320u ? 320u : a->w;
    if (row == 0u) UiLcdHy28_DrawFullRect(a->x, a->y, a->h, a->w, Black);
    const uint32_t y = (uint32_t)row * dw / w;
    if (row && (uint32_t)(row - 1u) * dw / w == y) return;   /* that screen line already drawn: this one dropped */
    for (uint32_t x = 0; x < dw; x++) {
        const uint32_t b = x * w / dw, e = (x + 1u) * w / dw;
        uint32_t s = 0, v;
        for (uint32_t i = b; i < e; i++) s += g[i];
        v = e > b ? s / (e - b) : g[b];
        line[x] = (uint16_t)(((v >> 3) << 11) | ((v >> 2) << 5) | (v >> 3));   /* grey as RGB565 */
    }
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)(a->x + (a->w - dw) / 2u), (uint16_t)dw, (uint16_t)(a->y + y % a->h), 1);
    UiLcdHy28_BulkPixel_PutBuffer(line, dw);
    UiLcdHy28_BulkPixel_CloseWrite();
}

/* each line as it completes (decrx_feed, the main loop): the screen, the count on the text line */
static void wefax_row(void *user, uint16_t row, const uint8_t *grey, uint16_t w)
{
    (void)user;
    if (!W) return;
    wefax_draw(row, grey, w);
    w_lines = (uint16_t)(row + 1u);
    if (row % 16u == 0u) w_count = 1u;
    if (row == 0u) w_pic++;
    if ((uint8_t)(w_rh - w_rt) >= WF_LINK_LINES) { w_rt++; w_x0 = 0; w_lost++; }   /* full: the oldest goes, the app sees a gap */
    const uint8_t i = w_rh % WF_LINK_LINES;
    for (uint16_t x = 0; x < w; x += 2u)    /* two pixels a byte, the first high */
        W->px[i][x / 2u] = (uint8_t)((grey[x] & 0xF0u) | (x + 1u < w ? grey[x + 1u] >> 4 : 0u));
    W->line[i] = row; W->w[i] = w; W->pic[i] = w_pic;
    w_rh++;
}

/* one part of the oldest line a pass (WEFAX_LINE, 640 pixels at most): kept while the links have no room,
 * the whole line dropped when no session wants it */
static void wefax_push(void)
{
    if (!W || w_rh == w_rt) return;
    const uint8_t i = w_rt % WF_LINK_LINES;
    const uint16_t left = (uint16_t)(W->w[i] - w_x0);
    const uint16_t n = left < OPROTO_WEFAX_PART ? left : (uint16_t)OPROTO_WEFAX_PART;
    struct oproto_msg m = { .type = OP_WEFAX_LINE };
    m.u.wefax_line.pic = W->pic[i]; m.u.wefax_line.line = W->line[i]; m.u.wefax_line.width = W->w[i];
    m.u.wefax_line.x0 = w_x0; m.u.wefax_line.n = n; m.u.wefax_line.px = &W->px[i][w_x0 / 2u];
    const int r = Pmr171Oproto_PushDecode(&m);
    if (r == 0) return;
    w_x0 = (uint16_t)(w_x0 + n);
    if (r < 0 || w_x0 >= W->w[i]) { w_rt++; w_x0 = 0; }
}

/* WEFAX_STATE on a change of state and each 16 lines, and to every session after a HELLO (as CRYPT_STATE),
 * kept while the links have no room */
static void wefax_state_push(void)
{
    uint8_t l = 0;
    for (int p = 0; p < 2; p++) l |= (uint8_t)((Pmr171Oproto_LinkState(p, NULL) & 1) << p);
    if (l & (uint8_t)~w_links) w_hello = true;
    w_links = l;
    const uint8_t s = wefax_state();
    if (!w_hello && s == w_pushed.state && (uint16_t)(w_lines - w_pushed.lines) < 16u) return;
    struct oproto_msg m = { .type = OP_WEFAX_STATE };
    float off = W ? W->rx.offset_hz * 10.0f : 0.0f;
    if (off > 32767.0f) off = 32767.0f;
    if (off < -32767.0f) off = -32767.0f;
    m.u.wefax_state.state = s; m.u.wefax_state.lpm = Pmr171Wefax_Lpm(); m.u.wefax_state.ioc = Pmr171Wefax_Ioc();
    m.u.wefax_state.offset_dhz = (int16_t)off; m.u.wefax_state.lines = w_lines;
    if (w_hello) {                          /* every session, the decoder's ones too */
        if (Pmr171Oproto_PushAll(&m) == 0) return;
        w_hello = false;
    } else if (Pmr171Oproto_PushDecode(&m) == 0) return;
    w_pushed.state = s; w_pushed.lines = w_lines;
}

static bool wefax_open(uint32_t rate)
{
    SA = Pmr171Ft8_Arena();
    if (!SA || arena_claim(SA, ARENA_WEFAX) != ARENA_OK) return false;
    W = arena_take(SA, ARENA_WEFAX, sizeof *W, 8u);
    w_cfg = wefax_cfg();
    if (W && decrx_open_wefax(&D, rate, &W->rx, Pmr171Wefax_Lpm(), wefax_width(), wefax_row, NULL)) {
        w_lines = 0; w_shown = 0xFFu; w_count = 0; w_rh = w_rt = 0; w_x0 = 0; w_pushed.state = 0xFFu;
        return true;
    }
    (void)arena_release(SA, ARENA_WEFAX);
    W = NULL;
    return false;
}

/* the state, lines a minute, IOC and lines in on the decoders' text line, on a change and each 16 lines */
static void wefax_tick(void)
{
    static const char *const name[] = { "WAITING", "PHASING", "RECEIVING", "STOPPED" };
    const uint8_t s = wefax_state();
    if (s == w_shown && !w_count) return;
    w_shown = s; w_count = 0;
    char t[48];
    if (s == OPROTO_WEFAX_RECEIVING || s == OPROTO_WEFAX_STOPPED)
        snprintf(t, sizeof t, "WEFAX %u IOC%u %s %u", (unsigned)Pmr171Wefax_Lpm(), (unsigned)Pmr171Wefax_Ioc(), name[s], (unsigned)w_lines);
    else
        snprintf(t, sizeof t, "WEFAX %u IOC%u %s", (unsigned)Pmr171Wefax_Lpm(), (unsigned)Pmr171Wefax_Ioc(), name[s]);
    UiDriver_TextMsgClear();
    for (const char *p = t; *p; p++) UiDriver_TextMsgPutChar(*p);
}

/* a row to the spectrum window: the largest size with the picture's shape, the nearest
 * line and column kept and the others dropped (no blending), not while a menu is up */
static void sstv_draw(const struct sstv_mode *m, uint16_t row, const uint16_t *px, uint16_t w)
{
    static uint16_t line[320];
    const UiArea_t *a = &ts.Layout->SpectrumWindow;
    if (!a->w || !a->h || ts.menu_mode) return;
    uint32_t dw = a->w, dh = (uint32_t)a->w * m->rows / m->width;
    if (dh > a->h) { dh = a->h; dw = (uint32_t)a->h * m->width / m->rows; }
    if (dw > 320u) dw = 320u;
    if (row == 0u) UiLcdHy28_DrawFullRect(a->x, a->y, a->h, a->w, Black);
    const uint32_t y = (uint32_t)row * dh / m->rows;
    if (row && (uint32_t)(row - 1u) * dh / m->rows == y) return;   /* a line already there: this one dropped */
    for (uint32_t x = 0; x < dw; x++) line[x] = px[x * w / dw];
    UiLcdHy28_BulkPixel_OpenWrite((uint16_t)(a->x + (a->w - dw) / 2u), (uint16_t)dw, (uint16_t)(a->y + y), 1);
    UiLcdHy28_BulkPixel_PutBuffer(line, dw);
    UiLcdHy28_BulkPixel_CloseWrite();
}

/* each row as it completes (decrx_feed, the main loop): the screen, the progress line, the links' ring */
static void sstv_row(void *user, uint8_t mode, uint16_t row, const uint16_t *px, uint16_t w)
{
    (void)user;
    const struct sstv_mode *m = sstv_mode_get(mode);
    if (!m || !S || w > SSTV_MAXW) return;
    if (row == 0u || s_last == 0xFFFFu || row <= s_last) s_pic++;
    s_last = row;
    sstv_draw(m, row, px, w);
    if (row % 8u == 0u || row + 1u >= m->rows) {   /* the mode's name and the rows in, on the decoders' text line */
        char t[40];
        snprintf(t, sizeof t, "SSTV %s %u/%u", m->name, (unsigned)row + 1u, (unsigned)m->rows);
        UiDriver_TextMsgClear();
        for (const char *p = t; *p; p++) UiDriver_TextMsgPutChar(*p);
    }
    if ((uint8_t)(s_rh - s_rt) >= SSTV_LINK_ROWS) { s_rt++; s_x0 = 0; s_lost++; }   /* full: the oldest goes, the app sees a gap */
    const uint8_t i = s_rh % SSTV_LINK_ROWS;
    memcpy(S->px[i], px, (size_t)w * 2u);
    S->row[i] = row; S->w[i] = w; S->mode[i] = mode; S->pic[i] = s_pic;
    s_rh++;
}

/* the mode arena: refused while FT8, FT4, JS8 or WSPR holds it (and they while SSTV does) */
static bool sstv_open(uint32_t rate)
{
    SA = Pmr171Ft8_Arena();
    if (!SA || arena_claim(SA, ARENA_SSTV) != ARENA_OK) return false;
    S = arena_take(SA, ARENA_SSTV, sizeof *S, 8u);
    if (S && decrx_open_sstv(&D, rate, &S->rx, sstv_row, NULL)) { s_rh = s_rt = 0; s_x0 = 0; s_last = 0xFFFFu; return true; }
    (void)arena_release(SA, ARENA_SSTV);
    S = NULL;
    return false;
}

static void sstv_send_close(void);

static void dec_close(void)
{
    tap_on = false;
    if (open_mode == DECRX_SSTV) {          /* the arena back, the spectrum redrawn */
        sstv_send_close();
        (void)arena_release(SA, ARENA_SSTV);
        S = NULL;
        UiSpectrum_Init();
    }
    if (open_mode == DECRX_WEFAX) {
        (void)arena_release(SA, ARENA_WEFAX);
        W = NULL;
        UiSpectrum_Init();
    }
    open_mode = 0;
}

static void dec_open(uint8_t mode, uint32_t rate)
{
    const bool ok = mode == DECRX_SSTV ? sstv_open(rate) : mode == DECRX_WEFAX ? wefax_open(rate) : decrx_open(&D, mode, rate, screen, NULL);
    if (!ok) { fail_mode = mode; fail_rate = rate; fail_cfg = wefax_cfg(); return; }   /* not tried again until either changes */
    fail_mode = 0;
    decrx_ring_init(&R);
    open_mode = mode;
    open_rate = rate;
    tap_fm = mode == DECRX_DSC_VHF || mode == DECRX_APRS;
    tap_rate = rate;
    UiDriver_TextMsgClear();
}

/* the packet record already sent as KISS: once, however long the links wait */
static const struct decrx_rec *kissed;
/* the packet record opened (Crypt receive, the Target ID filter): once, so a wait isn't a replay */
static const struct decrx_rec *opened;
static uint8_t ob[328];                     /* OPROTO_PACKET_MAX */
static uint16_t obn;
static int opass;

/* one record a pass: sent, or dropped when no session wants it; kept when the link has no room */
static void push_rec(void)
{
    const struct decrx_rec *r = decrx_peek(&D);
    if (!r) return;
    struct oproto_msg m = { .type = OP_DECODE };
    if (r->decoder == DECRX_DEC_PACKET) {   /* an AX.25 frame: PACKET (0x98), port, flags, the frame */
        m.type = OP_PACKET;
        m.u.packet.port = r->b[0];
        m.u.packet.flags = r->b[1];
        if (opened != r) {
            Pmr171Hop_FrameRx(r->b + 2, (uint16_t)(r->len - 2u));   /* a sync burst on the rendezvous channel (receive only) */
            opass = Pmr171Crypt_Open(r->b + 2, (uint16_t)(r->len - 2u), ob, sizeof ob, &obn);
            opened = r;
            if (opass) Pmr171Aprs_FrameRx(ob, obn);   /* the APRS app's lists, once a frame */
        }
        if (!opass) {                       /* dropped: sealed only, not for us, a bad tag, a replay */
            decrx_pop(&D);
            opened = kissed = NULL;
            return;
        }
        m.u.packet.len = obn;
        m.u.packet.frame = ob;
        if (kissed != r) {
            Pmr171Oproto_KissOut(m.u.packet.frame, m.u.packet.len);
            kissed = r;
        }
        if (Pmr171Oproto_PushDecode(&m) != 0) {
            decrx_pop(&D);
            kissed = opened = NULL;
        }
        return;
    }
    m.u.decode.decoder = r->decoder;
    m.u.decode.kind = r->kind;
    m.u.decode.len = r->len;
    m.u.decode.rest = r->b;
    if (Pmr171Oproto_PushDecode(&m) != 0) decrx_pop(&D);
}

/* one part of the oldest row a pass (SSTV_ROW, 160 pixels at most): kept while the links have no room,
 * the whole row dropped when no session wants it */
static void sstv_push(void)
{
    if (!S || s_rh == s_rt) return;
    const uint8_t i = s_rt % SSTV_LINK_ROWS;
    const uint16_t left = (uint16_t)(S->w[i] - s_x0);
    const uint16_t n = left < OPROTO_SSTV_PART ? left : (uint16_t)OPROTO_SSTV_PART;
    struct oproto_msg m = { .type = OP_SSTV_ROW };
    m.u.sstv_row.pic = S->pic[i]; m.u.sstv_row.mode = S->mode[i]; m.u.sstv_row.row = S->row[i];
    m.u.sstv_row.x0 = s_x0; m.u.sstv_row.n = n;
    m.u.sstv_row.px = (const uint8_t *)&S->px[i][s_x0];   /* RGB565 little-endian, as the M7 keeps it */
    const int r = Pmr171Oproto_PushDecode(&m);
    if (r == 0) return;
    s_x0 = (uint16_t)(s_x0 + n);
    if (r < 0 || s_x0 >= S->w[i]) { s_rt++; s_x0 = 0; }
}

#ifndef PMR171_RX_ONLY
/* SSTV send: the encoder and an 8-row ring (firmware/sstv/sstv_ring.h) in the mode arena, taken at the first arm
 * while SSTV holds it. Armed by SSTV_SEND, rows by SSTV_PUT; the picture goes out only while the operator holds TX
 * (their PTT, through every TX check and protection), ends in silence at its last row, never keys or unkeys. */
struct sstv_send { struct sstv_tx tx; struct sstv_ring g; };
static struct sstv_send *volatile T;
static volatile uint8_t t_state, t_keyed, t_done;  /* OPROTO_SSTV_*; samples sent this key-up; the picture's end */
static uint8_t t_mode;
static int t_port = -1;                    /* the link port that armed it */
static volatile uint8_t t_gone;            /* its session ended (the oproto glue) */
static uint32_t t_arm_ms;                  /* HAL_GetTick at the arm */
static struct { uint8_t state; uint16_t want, row, late; } t_pushed = { 0xFFu, 0, 0, 0 };

static bool usb_dig(void) { return ts.dmod_mode == DEMOD_USB && ts.tx_audio_source == TX_AUDIO_DIG; }
static bool t_live(uint8_t s) { return s == OPROTO_SSTV_ARMED || s == OPROTO_SSTV_SENDING; }

static void sstv_send_close(void)
{
    if (t_live(t_state)) t_state = OPROTO_SSTV_STOPPED;
    T = NULL;                               /* the interrupt sends silence from here; the arena goes after */
    __DSB();
}

int Pmr171Sstv_Send(int port, uint8_t action, uint8_t mode)
{
    if (!action) { if (t_live(t_state)) t_state = OPROTO_SSTV_STOPPED; return 0; }
    if (Pmr171Crypt_ClearRefuse(PMR171_CRYPT_NO_SSTV)) return OPE_TX_REFUSED;   /* Crypt on: SSTV isn't sealed */
    if (open_mode != DECRX_SSTV || !S || !usb_dig() || RadioManagement_IsTxDisabled()) return OPE_TX_REFUSED;
    if (t_state == OPROTO_SSTV_SENDING) return OPE_BUSY;
    const struct sstv_mode *md = sstv_mode_get(mode);
    if (!md) return OPE_BAD_VALUE;
    if (!T) T = arena_take(SA, ARENA_SSTV, sizeof *T, 8u);
    if (!T) return OPE_BUSY;
    t_state = OPROTO_SSTV_IDLE;             /* the interrupt leaves it while it is set up */
    __DSB();
    sstv_ring_reset(&T->g, md->width, md->rows);
    if (!sstv_tx_init(&T->tx, mode, (float)AUDIO_SAMPLE_RATE, 1.0f, 1.0, sstv_ring_src, &T->g)) return OPE_BAD_VALUE;
    t_mode = mode;
    t_done = 0;
    t_port = port;
    t_gone = 0;
    t_arm_ms = HAL_GetTick();
    __DSB();
    t_state = OPROTO_SSTV_ARMED;
    return 0;
}

int Pmr171Sstv_Put(uint8_t mode, uint16_t row, uint16_t x0, const uint8_t *px, uint16_t n)
{
    struct sstv_send *const t = T;
    if (!t || !t_live(t_state)) return OPE_TX_REFUSED;
    if (mode != t_mode) return OPE_BAD_VALUE;
    (void)sstv_ring_put(&t->g, row, x0, px, n);   /* a row behind the one on air or past the ring: dropped, want says */
    return 0;
}

void Pmr171Sstv_TxMsg(struct oproto_msg *m)
{
    struct sstv_send *const t = T;
    m->type = OP_SSTV_TX;
    m->u.sstv_tx.state = t_state;
    m->u.sstv_tx.mode = t_mode;
    m->u.sstv_tx.want = t ? sstv_ring_want(&t->g) : 0u;
    m->u.sstv_tx.row = t ? t->g.next : 0u;
    m->u.sstv_tx.late = t ? t->g.late : 0u;
}

uint8_t Pmr171Sstv_TxAudio(void)
{
    if (t_live(t_state)) return t_done ? 1u : 2u;
    return t_keyed ? 1u : 0u;               /* ended or stopped while TX is held: silence, never the PC's audio */
}

uint32_t Pmr171Sstv_TxFill(float *out, uint32_t n)
{
    struct sstv_send *const t = T;
    t_keyed = 1;
    const uint32_t got = t ? (uint32_t)sstv_tx_render(&t->tx, out, n) : 0u;
    if (got < n) t_done = 1;
    return got;
}

/* the session that armed a send ended (HELLO again on its port, BYE, DTR falling, the link lost): the send stops */
void Pmr171Sstv_SessionEnd(int port) { if (port == t_port) t_gone = 1; }

/* each pass: the state from what the interrupt did, a stop on a mode, source, Crypt change, its session's end or
 * the arm's time limit, SSTV_TX on a change */
static void sstv_send_tick(void)
{
    const bool on = ts.txrx_mode == TRX_MODE_TX;
    const bool stop = t_gone || !usb_dig() || !T || Pmr171Crypt_ClearRefuse(PMR171_CRYPT_NO_SSTV);
    const uint8_t s = sstv_send_step(t_state, t_keyed, t_done, on, stop, HAL_GetTick() - t_arm_ms);   /* firmware/sstv/sstv_send.h */
    t_state = s;
    if (!on) t_keyed = 0;
    struct oproto_msg m;
    Pmr171Sstv_TxMsg(&m);
    if (t_pushed.state == 0xFFu && s == OPROTO_SSTV_IDLE) return;  /* nothing sent yet: nothing to say */
    if (m.u.sstv_tx.state != t_pushed.state || m.u.sstv_tx.want != t_pushed.want || m.u.sstv_tx.row != t_pushed.row
        || m.u.sstv_tx.late != t_pushed.late) {
        if (Pmr171Oproto_PushDecode(&m) != 0) {     /* -1: no link wants it; else wait for room */
            t_pushed.state = m.u.sstv_tx.state; t_pushed.want = m.u.sstv_tx.want;
            t_pushed.row = m.u.sstv_tx.row; t_pushed.late = m.u.sstv_tx.late;
        }
    }
}
#else
void Pmr171Sstv_SessionEnd(int port) { (void)port; }
static void sstv_send_close(void) { }
static void sstv_send_tick(void) { }
#endif

void Pmr171Dec_Tick(void)
{
    sstv_send_tick();
    const uint8_t want = pmr171_decoder <= DECODER_MAX ? pmr171_decoder : 0u;
    const bool fm = want == DECRX_DSC_VHF || want == DECRX_APRS;
    const uint32_t rate = fm ? seen_fm : seen_ssb;
    const uint8_t cfg = wefax_cfg();      /* WeFax: a new lpm or IOC opens it again */
    if (open_mode && (want != open_mode || rate != open_rate || (open_mode == DECRX_WEFAX && cfg != w_cfg))) dec_close();
    if (!want) fail_mode = 0;
    if (!open_mode && want && rate && !(want == fail_mode && rate == fail_rate && (want != DECRX_WEFAX || cfg == fail_cfg))) dec_open(want, rate);
    if (!open_mode) return;

    const uint32_t now = HAL_GetTick();
    /* TX on, or a key-up on its way (PTT, CAT, tune, a stop not yet done): no copy, no feed, what waited dropped */
    const bool tx = ts.txrx_mode != TRX_MODE_RX || ts.ptt_req || ts.tx_stop_req || ts.tune || CatDriver_CatPttActive();
    const bool demod = fm ? ts.dmod_mode == DEMOD_FM : ts.dmod_mode == DEMOD_USB;
    tap_on = !tx && demod;
    static float blk[256];
    uint32_t total = 0, got;
    while (total < DEC_DRAIN && (got = decrx_ring_pop(&R, blk, 256u)) > 0) {
        total += got;
        if (!tap_on) continue;
        decrx_feed(&D, blk, got);
    }
    if ((int32_t)(now - flush_at) >= 0) { decrx_flush(&D); flush_at = now + DEC_FLUSH_MS; }
    push_rec();
    if (open_mode == DECRX_SSTV) sstv_push();
    if (open_mode == DECRX_WEFAX) { wefax_tick(); wefax_state_push(); wefax_push(); }
}
