/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 front panel keys for UHSDR's keypad layer (firmware/keys).
 */
#ifndef PMR171_KEYS_GLUE_H
#define PMR171_KEYS_GLUE_H

#include <stdint.h>

void     Pmr171Keys_Init(void);
int      Pmr171Keys_MenuHeldAtStart(void);   /* MENU held at power-on (rx-waterfall-2) */
/* One scan, debounced: UHSDR button bits (1 << BUTTON_*_PRESSED); raw gets the
 * debounced stock key codes. */
uint32_t Pmr171Keys_Scan(uint32_t *raw);
uint32_t Pmr171Keys_Physical(void);   /* the last scan's panel keys, without the link's */
int Pmr171Keys_FromPanel(uint8_t code); /* the key's latest press was the panel's (marked as it began) */
int Pmr171Keys_Began(uint8_t code, uint32_t *ms); /* when the key's latest press began; 0 when none is on record */
/* The main tuning encoder: set up PD4/PD5 and EXTI 4; the edge handler; the count
 * UHSDR reads in place of its dial timer's (0 to ENCODER_RANGE, wrapping). */
void     Pmr171Keys_EncoderInit(void);
void     Pmr171Keys_EncoderEdge(void);
uint32_t Pmr171Keys_EncoderCount(void);
int32_t Pmr171Keys_DialSteps(void);       /* dial-own: the knob's detents since the last call (keys_dial_take) */
void Pmr171Keys_DialDone(int lo_written); /* dial-own: after the dial's read; times detents to their LO write */
/* review-fixes-2: the link's key as the last scan left it, for its KEY_DONE */
#define PMR171_LINK_BUSY 1u   /* a link key down, or its event not yet given (a release's debounce, a double's wait) */
#define PMR171_LINK_LONG 2u   /* the link's held key has given its long */
uint8_t  Pmr171Keys_LinkScan(void);
int32_t  Pmr171Keys_LinkSteps(void);       /* link-keys: the link's turns for the dial, taken */
int32_t  Pmr171Keys_LinkStepsLeft(void);   /* and not yet taken */

/* encoder-first: counters for the link's dial turns, read over SWD (symbol pmr171_linkdiag), no
 * behaviour change. Cleared (but magic and hellos) by each link HELLO. Word order is fixed. */
typedef struct {
    uint32_t magic;          /* 0x4C4B4431 */
    uint32_t hellos;         /* clears so far */
    uint32_t lt_turns;       /* Pmr171Keys_EncoderCount took a link turn */
    uint32_t lt_steps;       /* their steps, each counted as its size */
    uint32_t drop_update;    /* dropped: the update's question */
    uint32_t drop_cancel;    /* dropped: a knob turn cancelled it */
    uint32_t drop_chan;      /* went to channel mode */
    uint32_t drop_take;      /* went to the band list, a panel, an apps screen or FT8's list */
    uint32_t take_why;       /* the last drop_take: 1 a panel or apps screen, 2 a mode screen up, 4 UHSDR's menu */
    uint32_t to_dial;        /* passed to the dial (km_link_steps) */
    uint32_t dial_seen;      /* UiDriver_CheckFrequencyEncoder took link steps */
    uint32_t drop_tx;        /* there, dropped: not RX */
    uint32_t drop_btn;       /* there, dropped: ks.button_just_pressed */
    uint32_t drop_lock;      /* there, dropped: frequency lock */
    uint32_t tuned;          /* there, df.tune_new moved */
    uint32_t tune_pre;       /* the last 10 ms block that took link steps: df.tune_new at its start */
    uint32_t tune_check;     /* after UiDriver_CheckFrequencyEncoder */
    uint32_t tune_post;      /* at the block's end */
    uint32_t old_post;       /* df.tune_old at the block's end */
    uint32_t tune_next;      /* df.tune_new at the next block's start */
    uint32_t old_next;       /* df.tune_old there */
    uint32_t block_ms;       /* that block's length */
    uint32_t max_block_ms;   /* the longest such block */
    uint32_t max_uikeys_ms;  /* the longest Pmr171UiKeys_Poll */
    uint32_t max_chanui_ms;  /* the longest Pmr171ChanUi_Tick */
    uint32_t max_pass_ms;    /* the longest time between two main-loop passes */
    uint32_t max_lv_step_ms; /* linked-off: the longest pass of the linked view's staged draw or close */
    uint32_t lv_page_ms;     /* the last linked view page: its band passes summed */
    uint32_t lv_clear_ms;    /* the last close: its clear's band passes summed */
    uint32_t lv_uncover_ms;  /* the last close: Pmr171UiKeys_Uncover's start (linked-off-2: its parts below, a pass each) */
    uint32_t uc_clear_ms;    /* linked-off-2, the staged uncover: the last clear's band passes summed */
    uint32_t uc_frame_ms;    /* the last frame pass (linked-off-3: Pmr171MainView_DrawFramePart 0, the top area's rows) */
    uint32_t uc_refresh_ms;  /* the last strip pass (Pmr171MainView_Refresh) */
    uint32_t uc_freq_ms;     /* the last frequency pass (UiDriver_FrequencyUpdateLOandDisplay) */
    uint32_t uc_spec_ms;     /* the last spectrum pass (linked-off-3: its end, ClearEnd and the grid and labels) */
    uint32_t uc_max_ms;      /* the longest single pass of any uncover */
    uint32_t uc_done;        /* uncovers run to the end */
    uint32_t uc_cancels;     /* cancelled: a screen opened mid-way */
    uint32_t uc_menu;        /* passes started over by UHSDR's menu */
    uint32_t uc_flushes;     /* finished in one go: a panel opened mid-way */
    uint32_t uc_scale_ms;    /* linked-off-3: the last scale pass (DrawFramePart 1, the meter's scale and the key line) */
    uint32_t uc_start_ms;    /* the last spectrum start (UiSpectrum_InitStart, layout and data) */
    uint32_t uc_fill_ms;     /* the longest band of the last spectrum window fill (Pmr171Scope_ClearRows) */
    /* dial-own: the radio's own knob; Pmr171LinkDiag_Clear keeps these, they count from boot */
    uint32_t dial_detents;   /* the knob's detents read (all, wherever they went) */
    uint32_t dial_timed;     /* detent reads that reached the dial and wrote the LO, each timed */
    uint32_t dial_last_ms;   /* the last: ms from its first detent (SysTick poll) to its LO write */
    uint32_t dial_max_ms;    /* the longest of those */
    uint32_t boot_pass_ms;   /* the longest time between two main-loop passes since boot */
} pmr171_linkdiag_t;
extern volatile pmr171_linkdiag_t pmr171_linkdiag;
void Pmr171LinkDiag_Clear(void);
void Pmr171LinkDiag_Pass(void);
void Pmr171LinkDiag_Block(unsigned phase, uint32_t tune_new, uint32_t tune_old, uint32_t ms);   /* 0 start, 1 after the dial, 2 end */
void Pmr171LinkDiag_Max(volatile uint32_t *max, uint32_t t0);   /* *max at least HAL_GetTick() - t0 */

/* Read over SWD by symbol (`pmr171_keylog`, tools/swd/run.py's key-code row), so the
 * keys with no name yet are named on the radio. Written only by Pmr171Keys_Scan. */
#define PMR171_KEYLOG_MAGIC 0x4B455953u   /* "KEYS" */
typedef struct {
    uint32_t magic;
    uint32_t last;    /* the last key event: code | kind << 8 (1 short, 2 long) | 1 << 16 from the panel */
    uint32_t count;   /* key events since start */
    uint32_t seen;    /* one bit per code that has made an event */
    uint32_t timing;  /* the last event: held ms (low 16) | ms since the event before (high 16), capped */
} pmr171_keylog_t;
extern volatile pmr171_keylog_t pmr171_keylog;

/* enc-step: the knob press, pin to action, read over SWD by symbol (`pmr171_knobdiag`,
 * tools/swd/run.py diag's `knob:` line). Counts from boot; panel presses only, but link. */
#define PMR171_KNOBDIAG_MAGIC 0x4B4E4232u   /* "KNB2": KNB1 and the four words of enc-step part 2 */
typedef struct {
    uint32_t magic;
    uint32_t edges;    /* presses at the pin: PG9 debounced in the 1 kHz poll (keys_tap_poll) */
    uint32_t events;   /* knob events the scan gave (short or hold) */
    uint32_t held;     /* of the presses the scan had, those held down for it after the pin let go */
    uint32_t acted;    /* taken off the panel's queue by a screen (Pmr171UiKeys_Poll) */
    uint32_t busy;     /* dropped: the scan had it while another key was held */
    uint32_t full;     /* dropped: the panel's queue full */
    uint32_t stop;     /* taken as the stop of a carrier or FT8 run, nothing else */
    uint32_t fast;     /* dropped: more than KEYS_TAP_PEND waiting for the scan */
    uint32_t chan;     /* went to channel mode or its list */
    uint32_t other;    /* routed nowhere */
    uint32_t link;     /* knob events from the link (the app), not counted above */
    uint32_t stepped;  /* enc-step part 2: of those acted on, the ones the main screen took as the next step */
    uint32_t woke;     /* of those acted on, the ones taken as the wake of a sleeping screen (uk_press) */
    uint32_t last_act; /* the uk act of the last knob key that reached apply(), 0xff none yet */
    uint32_t step_hz;  /* df.tuning_step right after that key */
} pmr171_knobdiag_t;
extern volatile pmr171_knobdiag_t pmr171_knobdiag;

#endif
