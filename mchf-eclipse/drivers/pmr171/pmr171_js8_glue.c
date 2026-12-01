/* PMR-171: JS8 receive (firmware/js8). The FT8 glue owns the audio tap, the ring,
 * the mode arena and the clock, and hands JS8 the samples while a JS8 submode is
 * the FT8 setting's choice (config id 523, 3-6). Decoded frames are joined into
 * messages and kept in the station's activity, heartbeat and inbox tables.
 * Receive only: no auto reply or heartbeat goes out (js8-tx).
 *
 * Licence: GNU GPLv3 */
#include <stdio.h>
#include <string.h>
#include "uhsdr_board.h"
#include "arena.h"
#include "js8.h"
#include "js8_msg.h"
#include "js8_station.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_js8_glue.h"

#define JS8_ROWS 4u     /* search rows a slice (test_js8 test_sliced) */
#define JS8_CAND 1      /* candidates a slice once the search is done */

static struct js8 *J;
static struct js8_join join;
static struct js8_station st;
static struct js8_rx list[JS8_MAX_DECODES];
static int nlist;
static bool busy;                   /* a slot's decode under way */
static uint32_t gen, msgs, slice_max;
static uint32_t dec_k, acc_n;       /* the tap's rate over 12 kHz, samples summed */
static float acc, blk[256];

bool Pmr171Js8_Open(struct arena *a, uint8_t mode, uint32_t rate)
{
    if (J || mode < JS8_MODE_FIRST || mode > FT8_MODE_MAX || rate < JS8_RATE || rate % JS8_RATE) return false;
    struct js8_cfg c;
    enum arena_rc rc;
    js8_cfg_default(&c, (enum js8_sub)(mode - JS8_MODE_FIRST));
    J = js8_open(a, &c, &rc);
    if (!J) return false;
    dec_k = rate / JS8_RATE;
    acc = 0.0f;
    acc_n = 0;
    nlist = 0;
    busy = false;
    slice_max = 0;
    js8_join_init(&join);
    char t[24];
    Pmr171Ft8_StationText(t, sizeof t);              /* FT8's callsign and grid (ids 525-530) */
    char *g = strchr(t, ' ');
    if (g) *g++ = 0;
    js8_station_init(&st, t, g ? g : "");
    return true;
}

void Pmr171Js8_Close(void)
{
    if (J) js8_close(J);
    J = NULL;
    nlist = 0;
    busy = false;
}

bool Pmr171Js8_IsOpen(void) { return J != NULL; }

/* to 12 kHz by the mean of dec_k samples: the receive filter has already cut above 3 kHz */
void Pmr171Js8_Feed(const float *x, uint32_t n, int64_t t_ms)
{
    if (!J) return;
    uint32_t m = 0;
    int64_t t0 = t_ms;
    for (uint32_t i = 0; i < n; i++) {
        acc += x[i];
        if (++acc_n < dec_k) continue;
        if (m == 0) t0 = t_ms + (int64_t)((uint64_t)i * 1000u / ((uint64_t)JS8_RATE * dec_k));
        blk[m++] = acc / (float)dec_k;
        acc = 0.0f;
        acc_n = 0;
        if (m == sizeof blk / sizeof blk[0]) { js8_feed(J, blk, m, t0); m = 0; }
    }
    if (m) js8_feed(J, blk, m, t0);
}

void Pmr171Js8_Run(uint32_t now, int64_t off, bool tx)
{
    if (!J) return;
    js8_set_offset(J, off);
    if (!tx && (js8_poll(J, (int64_t)now, NULL) & JS8_EV_DECODE)) busy = true;
    if (tx || !busy) return;                        /* no decode slice while TX is on or on its way */
    const uint32_t c0 = DWT->CYCCNT;
    const int r = js8_decode_step(J, JS8_ROWS, JS8_CAND);
    const uint32_t dc = DWT->CYCCNT - c0;
    if (dc > slice_max) slice_max = dc;
    if (r == JS8_DECODE_MORE) return;
    busy = false;
    if (r < 0) return;
    int n;
    const struct js8_rx *l = js8_list(J, &n);
    nlist = n;
    memcpy(list, l, (size_t)n * sizeof *l);
    gen++;
    for (int i = 0; i < n; i++) {
        struct js8_air a;
        memcpy(a.text, l[i].text, sizeof a.text);
        a.i3 = l[i].i3;
        struct js8_frame f;
        struct js8_msg m;
        if (js8_frame_unpack(&a, &f) != 0 || js8_join_add(&join, &f, &l[i], &m) <= 0) continue;
        char reply[JS8_TEXT_LEN];
        (void)js8_station_heard(&st, &m, (int64_t)now + off, reply, sizeof reply);   /* receive only: no reply is sent */
        msgs++;
    }
}

const struct js8_rx *Pmr171Js8_Decodes(int *n, uint32_t *g)
{
    *g = gen;
    *n = J ? nlist : 0;
    return *n ? list : NULL;
}

const struct js8_station *Pmr171Js8_Station(uint32_t *m)
{
    if (m) *m = msgs;
    return J ? &st : NULL;
}

/* the screen's decode list: a frame as JS8Call shows it, the raw air text when it won't unpack */
int Pmr171Js8_Line(int i, char *out, size_t n)
{
    if (!J || i < 0 || i >= nlist) return -1;
    struct js8_air a;
    memcpy(a.text, list[i].text, sizeof a.text);
    a.i3 = list[i].i3;
    struct js8_frame f;
    if (js8_frame_unpack(&a, &f) != 0) { snprintf(out, n, "%s", list[i].text); return 0; }
    const char *c = f.cmd >= 0 ? js8_cmd_name(f.cmd) : NULL;
    char num[8] = "";
    if (f.num != JS8_NO_NUM) snprintf(num, sizeof num, " %+d", f.num);
    switch (f.kind) {
    case JS8_K_HEARTBEAT: snprintf(out, n, "%s %s %s", f.cq ? "CQ" : "HB", f.call, f.grid); break;
    case JS8_K_COMPOUND: snprintf(out, n, "%s %s", f.call, f.grid); break;
    case JS8_K_COMPOUND_DIRECTED: case JS8_K_DIRECTED: snprintf(out, n, "%s: %s%s%s", f.from, f.to, c ? c : "", num); break;
    default: snprintf(out, n, "%s", f.text); break;
    }
    return 0;
}

uint32_t Pmr171Js8_SliceMax(void) { return slice_max; }
