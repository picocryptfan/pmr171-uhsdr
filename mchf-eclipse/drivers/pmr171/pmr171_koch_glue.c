/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the Koch sender on the radio. cwt_koch_lesson's groups go one at a time through a
 * cwt_sender of their own; the receive audio interrupt steps it and adds a tone at the CW sidetone
 * frequency, at the key beep's level, where UHSDR adds the key beep. It never asks for TX. Each group
 * shows on the text line once it has been sent, so the listener copies before seeing it. */
#include <string.h>
#include "uhsdr_board.h"
#include "drivers/audio/audio_driver.h"
#include "drivers/audio/softdds/softdds.h"
#include "ui_driver.h"
#include "cwtext.h"
#include "pmr171_koch_glue.h"

uint8_t pmr171_koch_lesson = 1, pmr171_koch_wpm = PMR171_KOCH_WPM_DEFAULT, pmr171_koch_eff;

#define K_GROUP  5u
#define K_GROUPS 10u
#define K_RAMP   0.25f              /* the tone's gain step a block: edges of about 3 ms */

static struct cwt_sender k_snd;        /* the interrupt steps it while k_on */
static volatile uint8_t k_on;
static char k_text[K_GROUPS * (K_GROUP + 1) + 1];
static uint16_t k_len, k_pos;       /* the lesson, and the next group's start */
static char k_group[K_GROUP + 2];   /* the group sent now, shown when it ends */
static uint8_t k_queued;
static soft_dds_t k_dds;
static float32_t k_gain;

const char *Pmr171Koch_Start(void)
{
    struct cwt_cfg c;
    k_on = 0;
    memset(&c, 0, sizeof c);
    c.mode = CWT_CW;
    c.wpm = pmr171_koch_wpm;
    c.eff_wpm = PMR171_KOCH_EFF_ON(pmr171_koch_eff, pmr171_koch_wpm) ? pmr171_koch_eff : 0u;
    c.dot_s = CWT_DOT_S_MIN;
    if (!cwt_init(&k_snd, &c)) return "BAD SPEED";
    k_len = (uint16_t)cwt_koch_lesson(pmr171_koch_lesson, HAL_GetTick() | 1u, K_GROUP, K_GROUPS, k_text, sizeof k_text);
    if (k_len == 0) return "BAD LESSON";
    k_pos = 0;
    k_queued = 0;
    softdds_setFreqDDS(&k_dds, ts.cw_sidetone_freq, ts.samp_rate, false);
    UiDriver_TextMsgClear();
    k_on = 1;
    return NULL;
}

void Pmr171Koch_Stop(void) { k_on = 0; }
int  Pmr171Koch_Running(void) { return k_on; }
char Pmr171Koch_NewChar(uint8_t lesson) { return lesson >= 1 && lesson < CWT_KOCH_N ? cwt_koch_order[lesson] : '?'; }

void Pmr171Koch_Poll(void)
{
    if (!k_on || cwt_sending(&k_snd)) return;
    if (k_queued) {                 /* the group just sent, then a space */
        for (const char *p = k_group; *p; p++) UiDriver_TextMsgPutChar(*p);
        k_queued = 0;
    }
    while (k_pos < k_len && k_text[k_pos] == ' ') k_pos++;
    if (k_pos >= k_len) { k_on = 0; return; }   /* the lesson's groups are done */
    uint16_t n = 0;
    while (k_pos < k_len && k_text[k_pos] != ' ' && n < K_GROUP) k_group[n++] = k_text[k_pos++];
    k_group[n++] = ' ';             /* a word gap after the group */
    k_group[n] = 0;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    (void)cwt_append(&k_snd, k_group);
    __set_PRIMASK(primask);
    k_queued = 1;
}

void Pmr171Koch_Mix(float *left, float *right, uint32_t n)
{
    const bool down = k_on && cwt_step(&k_snd, HAL_GetTick()).down;
    k_gain += down ? K_RAMP : -K_RAMP;
    if (k_gain > 1.0f) k_gain = 1.0f;
    if (k_gain <= 0.0f) { k_gain = 0.0f; return; }
#ifdef USE_TWO_CHANNEL_AUDIO
    softdds_addSingleToneToTwobuffers(&k_dds, left, right, n, ads.beep_loudness_factor * k_gain);
#else
    (void)left;
    softdds_addSingleTone(&k_dds, right, n, ads.beep_loudness_factor * k_gain);
#endif
}
