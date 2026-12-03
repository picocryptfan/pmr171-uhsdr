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
#include "decrx.h"
#include "oproto.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_dec_glue.h"
#include "pmr171_crypt_glue.h"
#include "pmr171_hop_glue.h"
#include "pmr171_ft8_glue.h"
#include "arena.h"
#include "sstv.h"
#include "ui_lcd_hy28.h"
#include "ui_spectrum.h"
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

uint8_t Pmr171Dec_Covers(void) { return open_mode == DECRX_SSTV; }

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

static void dec_close(void)
{
    tap_on = false;
    if (open_mode == DECRX_SSTV) {          /* the arena back, the spectrum redrawn */
        (void)arena_release(SA, ARENA_SSTV);
        S = NULL;
        UiSpectrum_Init();
    }
    open_mode = 0;
}

static void dec_open(uint8_t mode, uint32_t rate)
{
    if (mode == DECRX_SSTV ? !sstv_open(rate) : !decrx_open(&D, mode, rate, screen, NULL)) { fail_mode = mode; fail_rate = rate; return; }   /* not tried again until either changes */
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

void Pmr171Dec_Tick(void)
{
    const uint8_t want = pmr171_decoder <= DECODER_MAX ? pmr171_decoder : 0u;
    const bool fm = want == DECRX_DSC_VHF || want == DECRX_APRS;
    const uint32_t rate = fm ? seen_fm : seen_ssb;
    if (open_mode && (want != open_mode || rate != open_rate)) dec_close();
    if (!want) fail_mode = 0;
    if (!open_mode && want && rate && !(want == fail_mode && rate == fail_rate)) dec_open(want, rate);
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
}
