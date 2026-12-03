/* pmr171_afx.c: the audiofx cores (firmware/audiofx) in UHSDR's audio
 * paths.  The EQ's coefficients come from afx_eq only when a band changes,
 * in the main loop, and run through CMSIS's arm_biquad_cascade_df1_f32 in
 * the interrupt: a band at 0 dB is left out of the cascade, so all five at
 * 0 cost nothing.  Two sets each path: the interrupt reads the live one
 * while the main loop fills the other.  GPLv3. */
#include "uhsdr_board.h"
#include "audio_driver.h"
#include "pmr171_afx.h"
#include "audiofx.h"
#include <string.h>

int16_t pmr171_eq_rx[PMR171_EQ_PEAKS];
int16_t pmr171_eq_tx[PMR171_EQ_PEAKS];
uint8_t pmr171_tx_comp;

struct eq_bank {
    struct afx_eq eq;
    uint8_t init;
    volatile uint8_t live;                          /* the set the interrupt runs */
    uint8_t stages[2];
    float32_t c[2][AFX_EQ_BANDS * 5];
    float32_t st[2][NUM_AUDIO_CHANNELS][AFX_EQ_BANDS * 4];
    arm_biquad_casd_df1_inst_f32 inst[2][NUM_AUDIO_CHANNELS];
};

static struct eq_bank rx_bank, tx_bank;

static void eq_load(struct eq_bank *b, enum afx_path path, const int g[AFX_EQ_BANDS])
{
    int changed = 0;
    if (!b->init) {
        afx_eq_init(&b->eq, path, (float)AUDIO_SAMPLE_RATE);
        b->init = 1;
        changed = 1;
    }
    for (unsigned i = 0; i < AFX_EQ_BANDS; i++) changed |= afx_eq_set_gain(&b->eq, i, g[i]);
    if (!changed) return;
    const uint8_t k = b->live ^ 1u;
    const unsigned s = afx_eq_stages(&b->eq, b->c[k]);
    for (unsigned ch = 0; ch < NUM_AUDIO_CHANNELS; ch++)
        arm_biquad_cascade_df1_init_f32(&b->inst[k][ch], s ? s : 1u, b->c[k], b->st[k][ch]);   /* clears the state */
    b->stages[k] = (uint8_t)s;
    __DMB();
    b->live = k;
}

void Pmr171Afx_SetRx(void)
{
    const int g[AFX_EQ_BANDS] = { ts.dsp.bass_gain, ts.dsp.treble_gain, pmr171_eq_rx[0], pmr171_eq_rx[1], pmr171_eq_rx[2] };
    eq_load(&rx_bank, AFX_RX, g);
}

void Pmr171Afx_SetTx(void)
{
    const int g[AFX_EQ_BANDS] = { ts.dsp.tx_bass_gain, ts.dsp.tx_treble_gain, pmr171_eq_tx[0], pmr171_eq_tx[1], pmr171_eq_tx[2] };
    eq_load(&tx_bank, AFX_TX, g);
}

static inline void eq_run(struct eq_bank *b, float32_t *buf, unsigned ch, unsigned n)
{
    const uint8_t k = b->live;
    if (b->init && b->stages[k] && ch < NUM_AUDIO_CHANNELS)
        arm_biquad_cascade_df1_f32(&b->inst[k][ch], buf, buf, n);
}

void Pmr171Afx_RxEq(float32_t *buf, unsigned ch, unsigned n) { eq_run(&rx_bank, buf, ch, n); }
void Pmr171Afx_TxEq(float32_t *buf, unsigned n) { eq_run(&tx_bank, buf, 0, n); }

/* the compressor: two copies, the idle one gets the live one's running gain
 * and the new level, then one byte store makes it live */
static struct afx_comp comp[2];
static volatile uint8_t comp_live;
static uint8_t comp_init, comp_level;

void Pmr171Afx_SetComp(void)
{
    uint8_t lv = pmr171_tx_comp > PMR171_TX_COMP_MAX ? PMR171_TX_COMP_MAX : pmr171_tx_comp;
    if (!comp_init) {
        afx_comp_init(&comp[0], (float)AUDIO_SAMPLE_RATE, 32768.0f);
        comp[1] = comp[0];
        comp_init = 1;
        comp_level = 0;
    }
    if (lv == comp_level) return;
    const uint8_t k = comp_live ^ 1u;
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();                                /* the interrupt writes the live copy's gain: no torn copy */
    comp[k] = comp[comp_live];
    __set_PRIMASK(pm);
    afx_comp_set_level(&comp[k], lv);
    comp_level = lv;
    __DMB();
    comp_live = k;
}

void Pmr171Afx_TxComp(float32_t *buf, unsigned n)
{
    if (!comp_init) return;
    struct afx_comp *c = &comp[comp_live];
    if (c->on) afx_comp_process(c, buf, n);
}

/* UHSDR's level, 0 (the gentlest: unity post-filter gain, the ALC as a
 * limiter) while ours is on, and also while both are off and a TX peak band
 * is above 0 dB: those go to +20 dB, past UHSDR's +5 dB shelves, and need a
 * limiter ahead of the modulator.  With every peak at 0 dB nothing differs. */
int16_t Pmr171Afx_UhsdrCompLevel(int16_t level)
{
    if (pmr171_tx_comp) return 0;
    if (level < 0)
        for (unsigned i = 0; i < PMR171_EQ_PEAKS; i++)
            if (pmr171_eq_tx[i] > 0) return 0;
    return level;
}
