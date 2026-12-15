/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 board: the meters' ADC reads (pmr171_meters_glue.h).
 */
#include "uhsdr_board.h"
#include "adc.h"
#include "ui_driver.h"
#include "radio_management.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_meters_glue.h"
#include "pmr171_txprotect_glue.h"
#include "pmr171_swrsweep_glue.h"
#include "pmr171_tuner_glue.h"
#include "pmr171_txcarrier_glue.h"
#include "pmr171_eepromcal_glue.h"
#include "meters.h"
#include "eepromcal.h"
#include "dac.h"   /* tx-meter: the drive at the forward peak */

static meters_t meters;
uint16_t pmr171_meter_scale = METERS_SCALE_DEFAULT;   /* tx-meter: setting 876 */
__attribute__((used)) meters_txlast_t pmr171_txlast = { .magic = METERS_TXLAST_MAGIC };   /* run.py diag */
static bool meters_ready;

static meters_t *Pmr171Meters_State(void)
{
    if (!meters_ready) {
        meters_init(&meters, pmr171_rfpath_model, METERS_ANY_VARIANT);
        meters_ready = true;
    }
    return &meters;
}

static const uint32_t adc_channel[] = {
    ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_CHANNEL_2, ADC_CHANNEL_3, ADC_CHANNEL_4, ADC_CHANNEL_5,
    ADC_CHANNEL_6, ADC_CHANNEL_7, ADC_CHANNEL_8, ADC_CHANNEL_9, ADC_CHANNEL_10,
};

uint16_t Pmr171Meters_Read(uint8_t adc, uint8_t ch)
{
    ADC_HandleTypeDef *h = adc == 1 ? &hadc1 : adc == 3 ? &hadc3 : NULL;
    if (h == NULL || ch >= sizeof adc_channel / sizeof adc_channel[0])
        return 0;
    ADC_ChannelConfTypeDef c = {
        .Channel = adc_channel[ch],
        .Rank = ADC_REGULAR_RANK_1,
        .SamplingTime = ADC_SAMPLETIME_1CYCLE_5,
        .SingleDiff = ADC_SINGLE_ENDED,
        .OffsetNumber = ADC_OFFSET_NONE,
        .Offset = 0,
    };
    if (HAL_ADC_ConfigChannel(h, &c) != HAL_OK || HAL_ADC_Start(h) != HAL_OK
        || HAL_ADC_PollForConversion(h, 10) != HAL_OK)
        return 0;
    return (uint16_t)HAL_ADC_GetValue(h);
}

int Pmr171Meters_Tick(uint32_t ms)
{
    meters_t *m = Pmr171Meters_State();
    if (!meters_tick(m, ms, Pmr171Meters_Read, (uint16_t)ts.voltmeter_calibrate))
        return false;
    bool changed = pwmt.voltage != m->battery_10mv;
    pwmt.voltage = m->battery_10mv;
    return changed;   /* the low-battery setting does not act yet */
}

int Pmr171Meters_UpdatePowerAndVSWR(void)
{
    meters_t *m = Pmr171Meters_State();
    uint16_t fwd = Pmr171Meters_Read(m->b->in.fwd_adc, m->b->in.fwd_ch);
    uint16_t rev = Pmr171Meters_Read(m->b->in.rev_adc, m->b->in.rev_ch);
    /* the shown SWR's trim for the stock's band index (x1 when never imported or in no band, the cautious side) */
    const uint32_t tx_hz = RadioManagement_GetTXDialFrequency();
    uint8_t band = Pmr171EepromCal_BandIndex(tx_hz);
    /* tx-vu-2: UHSDR's coupling table ends at 60 MHz (radio_management.c, mchf_rf_coupling); above it no
     * band's factor is left over from the last band tuned: x1 (a key-up there is refused, 59).
     * tx-vu-3: the band from the TX dial, as refusal 59 checks it, not ts.coupling_band (the LO's) */
    const uint8_t coupling = eepromcal_cpl_factor(tx_hz, swrm.coupling_calc, SWR_COUPLING_DEFAULT);
    /* tx-vu-4: the forward trim of the band the drive comes from (shown), and between bands the other
     * neighbour's too: the SWR trip takes the larger SWR, the watt limit the larger forward watts */
    uint16_t trim, trim_other;
    Pmr171EepromCal_FwdTrimsTx(tx_hz, &trim, &trim_other);
    m->meter_scale = pmr171_meter_scale;   /* tx-meter: forward and reflected x the unit's scale */
    if (!meters_feed_pwr_trip(m, fwd, rev, swrm.sensor_null, coupling, trim, trim_other))
        return false;
    swrm.fwd_pwr = m->pwr.fwd_w;
    swrm.rev_pwr = m->pwr.rev_w;
    swrm.fwd_dbm = m->pwr.fwd_dbm;
    swrm.rev_dbm = m->pwr.rev_dbm;
    if (ts.txrx_mode == TRX_MODE_TX) {   /* tx-meter: the key-up's peaks and the drive at the forward peak */
        const meters_drive_t d = {
            .step = (uint8_t)(ts.power_level < PMR171_POWER_STEPS ? PMR171_POWER_STEPS - ts.power_level : 0u),
            .dac1 = (uint16_t)HAL_DAC_GetValue(&hdac, DAC_CHANNEL_1),
            .dac2 = (uint16_t)HAL_DAC_GetValue(&hdac, DAC_CHANNEL_2),
            .factor_x1000 = (uint16_t)(ts.tx_power_factor > 65.0f ? 65535u : ts.tx_power_factor * 1000.0f + 0.5f),
            .fwd_trim = trim, .meter_scale = m->meter_scale,
        };
        meters_txlast_reading(&pmr171_txlast, &m->pwr, &d);
    }
    /* the meter shows the trimmed SWR (the stock's rule, which only lowers it; its
     * gate flag ts+0x143 is not traced); the trip keeps the untrimmed one, the larger */
    /* with a tuner, the band trim applies only matched, in TX (tun_trim_applies) */
    float shown = Pmr171Tuner_TrimApplies(ts.txrx_mode == TRX_MODE_TX)
                ? eepromcal_swr_trimmed(m->pwr.swr, eepromcal_swr_trim(&pmr171_cal_bands, band), band) : m->pwr.swr;
    swrm.vswr = shown >= 1.0f ? shown : 1.0f;   /* clamped only for the bar and UHSDR's uses */
    Pmr171TxProtect_SwrResult(m->trip_swr, m->trip_fwd_w);  /* the SWR and watt trips count results; NaN counts as over */
    Pmr171SwrSweep_Reading(m->pwr.fwd_w, m->pwr.rev_w);
    Pmr171Tuner_Reading(m->pwr.fwd_w, m->pwr.rev_w);
    Pmr171TxCarrier_Reading(m->pwr.fwd_w);   /* txc-fm-digi-2: the FM power loop */
    return true;
}

void Pmr171Meters_TxLastKey(int keyed, uint32_t ms, uint32_t hz, int temp_known, int16_t temp_c)
{
    meters_txlast_key(&pmr171_txlast, keyed != 0, ms, hz, temp_known ? temp_c : (int16_t)METERS_TXL_TEMP_NONE);
}

void Pmr171Meters_TxLastTrip(uint8_t reason, int watt, int swr, int heat)
{
    meters_txlast_trip(&pmr171_txlast, reason, watt != 0, swr != 0, heat != 0);
}

int Pmr171Meters_PaTempC(int16_t *deg_c)
{
    return meters_pa_temp_c(Pmr171Meters_State(), deg_c);
}

int Pmr171Meters_FanTempC(int16_t *deg_c)
{
    return meters_fan_temp_c(Pmr171Meters_State(), deg_c);
}

const char *Pmr171Meters_StartupTempRow(void)
{
    meters_t s;   /* a state of its own: the running meters and the fan rule's timing stay as they are */
    meters_init(&s, pmr171_rfpath_model, METERS_ANY_VARIANT);
    for (unsigned i = 0; i < METERS_TEMP_FIRST; i++) {
        uint16_t bat = Pmr171Meters_Read(s.b->in.battery_adc, s.b->in.battery_ch);
        uint16_t ntc = Pmr171Meters_Read(s.b->in.temp_adc, s.b->in.temp_ch);
        meters_feed_adc1(&s, bat, ntc, (uint16_t)ts.voltmeter_calibrate);
    }
    return meters_temp_row(&s);
}

int Pmr171Meters_PaTempFailed(void)
{
    return meters_temp_failed(Pmr171Meters_State());
}
