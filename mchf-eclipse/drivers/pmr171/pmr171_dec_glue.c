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

static void dec_close(void)
{
    tap_on = false;
    open_mode = 0;
}

static void dec_open(uint8_t mode, uint32_t rate)
{
    if (!decrx_open(&D, mode, rate, screen, NULL)) { fail_mode = mode; fail_rate = rate; return; }   /* not tried again until either changes */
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
}
