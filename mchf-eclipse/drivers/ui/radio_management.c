/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*-  */
/************************************************************************************
 **                                                                                 **
 **                                        UHSDR                                    **
 **               a powerful firmware for STM32 based SDR transceivers              **
 **                                                                                 **
 **---------------------------------------------------------------------------------**
 **                                                                                 **
 **  File name:                                                                     **
 **  Description:                                                                   **
 **  Last Modified:                                                                 **
 **  Licence:		GNU GPLv3                                                      **
 ************************************************************************************/

// Common
#include <assert.h>
#ifdef PMR171_BOARD
#include "rfp_board.h"   /* the board found at start-up (firmware/rfpath, on the path for PMR-171 builds only) */
#endif
#include "radio_management.h"
#ifdef PMR171_BOARD
#include "txprotect.h"
#endif
#ifdef PMR171_RX_ONLY
#include "pmr171_txpolicy_glue.h"
#endif
#include "profiling.h"
#include "adc.h"

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <soft_tcxo.h>

#include "uhsdr_hw_i2c.h"

#include "freedv_uhsdr.h"
// SI570 control
#include "osc_interface.h"
#include "codec.h"
#include "audio_driver.h"
#include "audio_management.h"

#include "cat_driver.h"
#include "ui_spectrum.h"


#include "ui_configuration.h"
#include "ui_menu.h"  // for CONFIG_160M_FULL_POWER_ADJUST and Co.
#include "ui_driver.h" // for SWR_MIN_CALC_POWER

#include "config_storage.h"

#include "cw_gen.h"

#include "cw_decoder.h"

#include "psk.h"
#include "rtty.h"
#include "uhsdr_digi_buffer.h"

#include "audio_nr.h"
#ifdef PMR171_BOARD
#ifdef PMR171_CAT
#include "pmr171_hop_glue.h"
#include "pmr171_crypt_clear.h"
#endif
#include "pmr171_txrefuse_glue.h"
extern uint8_t pmr171_cw_practice;   /* dead-settings: CW practice refuses TX */
#include "pmr171_txcarrier_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_txprotect_glue.h"
#include "pttpin.h"
#include "pmr171_txswitch_glue.h"
#include "pmr171_eepromcal_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_fm_glue.h"
#include "pmr171_cat_glue.h"
#include "pmr171_pll_glue.h"
#include "bandfollow.h"
#include "pmr171_tune_glue.h"
#include "pmr171_bk4819_glue.h"
#ifdef PMR171_CAT
#include "pmr171_oproto_glue.h"
#include "pmr171_vox_glue.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_aprs_glue.h"
#endif
#endif

#define SWR_SAMPLES_SKP             1   //5000
#define SWR_SAMPLES_CNT             5//10
#define SWR_ADC_FULL_SCALE          4095    // full scale of A/D converter (4095 = 10 bits)
#define SWR_ADC_VOLT_REFERENCE          3.3     // NOMINAL A/D reference voltage.  The PRECISE value is calibrated by a menu item!  (Probably "FWD/REV ADC Cal.")
//
// coefficients for very low power (<75 milliwatt) power levels.  Do NOT use this above approx. 0.07 volts input!
//
#define LOW_RF_PWR_COEFF_A          -0.0338205168744131     // constant (offset)
#define LOW_RF_PWR_COEFF_B          5.02584652062682        // "b" coefficient (for x)
#define LOW_RF_PWR_COEFF_C          -106.610490958242       // "c" coefficient (for x^2)
#define LOW_RF_PWR_COEFF_D          853.156505329744        // "d" coefficient (for x^3)
//
// coefficients for higher power levels (>50 milliwatts).  This is actually good down to 25 milliwatts or so.
//
#define HIGH_RF_PWR_COEFF_A         0.01209 //0.0120972709513557        // constant (offset)
#define HIGH_RF_PWR_COEFF_B         0.8334  //0.833438917330908     // "b" coefficient (for x)
#define HIGH_RF_PWR_COEFF_C             1.569   //1.56930042559198      // "c" coefficient (for x^2)

#define LOW_POWER_CALC_THRESHOLD        0.05    // voltage from sensor below which we use the "low power" calculations, above


// SWR/Power meter
SWRMeter                    swrm;

// ------------------------------------------------
// Frequency public
DialFrequency               df;

//
// Bands definition
//
//
// We first define all individual band definitions
static const BandInfo bi_2200m_all =   { .tune = 135700,       .size = 2100,       .name = "2200m", BAND_MODE_2200};
static const BandInfo bi_630m_all =    { .tune = 472000,       .size = 7000,       .name = "630m",  BAND_MODE_630};
static const BandInfo bi_160m_all =    { .tune = 1810000,      .size = 190000,     .name = "160m",  BAND_MODE_160};
static const BandInfo bi_80m_r1 =      { .tune = 3500000,      .size = 300000,     .name = "80m",   BAND_MODE_80};
static const BandInfo bi_80m_r2 =      { .tune = 3500000,      .size = 500000,     .name = "80m",   BAND_MODE_80};
static const BandInfo bi_80m_r3 =      { .tune = 3500000,      .size = 400000,     .name = "80m",   BAND_MODE_80};
static const BandInfo bi_60m_gen =     { .tune = 5250000,      .size = 200000,     .name = "60m",   BAND_MODE_60};
static const BandInfo bi_40m_r1 =      { .tune = 7000000,      .size = 200000,     .name = "40m",   BAND_MODE_40};
static const BandInfo bi_40m_r2_3 =    { .tune = 7000000,      .size = 300000,     .name = "40m",   BAND_MODE_40};
static const BandInfo bi_30m_all =     { .tune = 10100000,     .size = 50000,      .name = "30m",   BAND_MODE_30};
static const BandInfo bi_20m_all =     { .tune = 14000000,     .size = 350000,     .name = "20m",   BAND_MODE_20};
static const BandInfo bi_17m_all =     { .tune = 18068000,     .size = 100000,     .name = "17m",   BAND_MODE_17};
static const BandInfo bi_15m_all =     { .tune = 21000000,     .size = 450000,     .name = "15m",   BAND_MODE_15};
static const BandInfo bi_12m_all =     { .tune = 24890000,     .size = 100000,     .name = "12m",   BAND_MODE_12};
static const BandInfo bi_10m_all =     { .tune = 28000000,     .size = 1700000,    .name = "10m",   BAND_MODE_10};
static const BandInfo bi_6m_r2_3 =     { .tune = 50000000,     .size = 4000000,    .name = "6m",    BAND_MODE_6};
static const BandInfo bi_4m_gen =      { .tune = 70000000,     .size = 500000,     .name = "4m",    BAND_MODE_4};
static const BandInfo bi_2m_r1 =       { .tune = 144000000,    .size = 2000000,    .name = "2m",    BAND_MODE_2};
static const BandInfo bi_2m_r2_3 =     { .tune = 144000000,    .size = 4000000,    .name = "2m",    BAND_MODE_2};
static const BandInfo bi_70cm_r1 =     { .tune = 430000000,    .size = 10000000,   .name = "70cm",  BAND_MODE_70};
static const BandInfo bi_70cm_r2_3 =   { .tune = 430000000,    .size = 20000000,   .name = "70cm",  BAND_MODE_70};
static const BandInfo bi_23cm_all =    { .tune = 1240000000,   .size = 60000000,   .name = "23cm",  BAND_MODE_23};

static const BandInfo bi_160m_r3_thai ={ .tune = 1800000,      .size = 200000,     .name = "160m",  BAND_MODE_160};
static const BandInfo bi_80m_r3_thai = { .tune = 3500000,      .size = 100000,     .name = "80m",   BAND_MODE_80};
static const BandInfo bi_2m_r3_thai =  { .tune = 144000000,    .size = 3000000,    .name = "2m",    BAND_MODE_2};
static const BandInfo bi_60m_rx =     { .tune = 5250000,      .size = 200000,     .name = "60m",   .band_mode = BAND_MODE_60, .rx_only = true };
static const BandInfo bi_gen_all =     { .tune = 0,            .size = 0,          .name = "Gen",   BAND_MODE_GEN};

// now we combine from the above defined bands the set of bands for each region
// to be backwards compatible we provide the original set of bands which are
// the maximum band size from the 3 different IARU regions
// IMPORTANT: Right now the order of bands in the list is fixed to the order of BAND_MODE_xxx (low to high)
// TODO: Make this list ordered by frequency
static const BandInfo *bandInfo_combined[MAX_BAND_NUM] = 
{
    &bi_80m_r2,
    &bi_60m_gen,
    &bi_40m_r2_3,
    &bi_30m_all,
    &bi_20m_all,
    &bi_17m_all,
    &bi_15m_all,
    &bi_12m_all,
    &bi_10m_all,
    &bi_6m_r2_3,
    &bi_4m_gen,
    &bi_2m_r2_3,
    &bi_70cm_r2_3,
    &bi_23cm_all,
    &bi_2200m_all,
    &bi_630m_all,
    &bi_160m_all,
    &bi_gen_all,
};

static const BandInfo* bandInfo_region1[MAX_BAND_NUM] =
{
        &bi_80m_r1,
        &bi_60m_gen, // should cover all regions
        &bi_40m_r1,
        &bi_30m_all,
        &bi_20m_all,
        &bi_17m_all,
        &bi_15m_all,
        &bi_12m_all,
        &bi_10m_all,
        &bi_6m_r2_3,
        &bi_4m_gen,
        &bi_2m_r1,
        &bi_70cm_r1,
        &bi_23cm_all,
        &bi_2200m_all,
        &bi_630m_all,
        &bi_160m_all,
        &bi_gen_all,
};

static const BandInfo* bandInfo_region2[MAX_BAND_NUM] =
{
        &bi_80m_r2,
        &bi_60m_gen, // should cover all regions
        &bi_40m_r2_3,
        &bi_30m_all,
        &bi_20m_all,
        &bi_17m_all,
        &bi_15m_all,
        &bi_12m_all,
        &bi_10m_all,
        &bi_6m_r2_3,
        &bi_4m_gen,
        &bi_2m_r2_3,
        &bi_70cm_r2_3,
        &bi_23cm_all,
        &bi_2200m_all,
        &bi_630m_all,
        &bi_160m_all,
        &bi_gen_all,
};

static const BandInfo* bandInfo_region3[MAX_BAND_NUM] =
{
        &bi_80m_r3,
        &bi_60m_gen, // should cover all regions
        &bi_40m_r2_3,
        &bi_30m_all,
        &bi_20m_all,
        &bi_17m_all,
        &bi_15m_all,
        &bi_12m_all,
        &bi_10m_all,
        &bi_6m_r2_3,
        &bi_4m_gen,
        &bi_2m_r2_3,
        &bi_70cm_r2_3,
        &bi_23cm_all,
        &bi_2200m_all,
        &bi_630m_all,
        &bi_160m_all,
        &bi_gen_all,
};

static const BandInfo* bandInfo_region3_thai[MAX_BAND_NUM] =
{
        &bi_80m_r3_thai,
        &bi_60m_rx, // should cover all regions
        &bi_40m_r1,
        &bi_30m_all,
        &bi_20m_all,
        &bi_17m_all,
        &bi_15m_all,
        &bi_12m_all,
        &bi_10m_all,
        &bi_6m_r2_3,
        &bi_4m_gen,
        &bi_2m_r3_thai,
        &bi_70cm_r2_3,
        &bi_23cm_all,
        &bi_2200m_all,
        &bi_630m_all,
        &bi_160m_r3_thai,
        &bi_gen_all,
};

// finally we list all of them in a table and give them names for the menu
const BandInfoSet bandInfos[] =
{
        { bandInfo_combined, "R1+2+3" },
        { bandInfo_region1,  "Region 1" },
        { bandInfo_region2,  "Region 2" },
        { bandInfo_region3,  "Region 3" },
        { bandInfo_region3_thai,  "Thailand" },
};

const int BAND_INFO_SET_NUM = sizeof(bandInfos)/sizeof(BandInfoSet);

BandInfo_c **bandInfo = bandInfo_combined;

uint8_t bandinfo_idx; // default init with 0 is fine

/**
 * Searches the band info for a given band memory index
 * This relieves us from ordering the vfo band memories exactly like the
 * band infos.
 *
 * @param new_band_index
 * @return the band with the provided index or if this is not found, the current bandInfo
 */
const BandInfo* RadioManagement_GetBandInfo(uint8_t new_band_index)
{
    const BandInfo* bi = ts.band;

    for (int idx = 0; idx < MAX_BANDS; idx ++)
    {
        if (bandInfo[idx]->band_mode == new_band_index)
        {
            bi = bandInfo[idx];
            break;
        }
    }
    return bi;
}

// this structure MUST match the order of entries in power_level_t !
static const power_level_desc_t mchf_rf_power_levels[] =
{
        { .id = PA_LEVEL_FULL,   .mW = 0,    }, // we use 0 to indicate max power
        { .id = PA_LEVEL_HIGH,   .mW = 5000, },
        { .id = PA_LEVEL_MEDIUM, .mW = 2000, },
        { .id = PA_LEVEL_LOW,    .mW = 1000, },
        { .id = PA_LEVEL_MINIMAL,.mW =  500, },
};


const pa_power_levels_info_t mchf_power_levelsInfo =
{
        .levels = mchf_rf_power_levels,
        .count = sizeof(mchf_rf_power_levels)/sizeof(*mchf_rf_power_levels),
};

#ifdef PMR171_BOARD
/* power-steps-3: on the PMR-171 family (Pmr171EepromCal_PowerSteps) the level is 25 - step: 0 step 25 (the most), 24 step 1.
 * No watts: mW 0 for all; the drive is the stock's rule (Pmr171EepromCal_HfFactor) at the step. */
#define PS_(i) { .id = (power_level_t)(i), .mW = 0 }
static const power_level_desc_t pmr171_step_levels[PMR171_POWER_STEPS] =
{
        PS_(0), PS_(1), PS_(2), PS_(3), PS_(4), PS_(5), PS_(6), PS_(7), PS_(8), PS_(9),
        PS_(10), PS_(11), PS_(12), PS_(13), PS_(14), PS_(15), PS_(16), PS_(17), PS_(18), PS_(19),
        PS_(20), PS_(21), PS_(22), PS_(23), PS_(24),
};
#undef PS_
static const pa_power_levels_info_t pmr171_step_levelsInfo = { .levels = pmr171_step_levels, .count = PMR171_POWER_STEPS };
static uint8_t pmr171_step_now;   /* the step in effect from the last RadioManagement_SetPowerLevel, 0 none */
#endif

const pa_power_levels_info_t* RadioManagement_PowerLevels(void)
{
#ifdef PMR171_BOARD
    if (Pmr171EepromCal_PowerSteps())
    {
        return &pmr171_step_levelsInfo;
    }
#endif
    return &mchf_power_levelsInfo;
}

uint8_t RadioManagement_PowerLevelMin(void)
{
    return (uint8_t)(RadioManagement_PowerLevels()->count - 1u);
}

uint8_t RadioManagement_PowerStepSet(void)
{
#ifdef PMR171_BOARD
    /* tx-review-5 finding 5: in steps by the power levels table; a stored 25 is step 1, never "not in steps" */
    return txpr_step_set(ts.power_level, RadioManagement_PowerLevels() != &mchf_power_levelsInfo);
#else
    return 0;
#endif
}

/* pa-panel: the power step 1-25 on the PMR-171 family (held to 1-25), as the link's STATE_SET set it; the
 * one setter for the link and the PA panel. False, nothing changed, when the board is not in steps. */
bool RadioManagement_SetPowerStep(uint8_t step)
{
#ifdef PMR171_BOARD
    if (RadioManagement_PowerLevels() == &mchf_power_levelsInfo)
    {
        return false;
    }
    const uint8_t st = step < 1u ? 1u : step > PMR171_POWER_STEPS ? PMR171_POWER_STEPS : step;
    RadioManagement_SetPowerLevel(ts.band, (power_level_t)(PMR171_POWER_STEPS - st));
    return true;
#else
    (void)step;
    return false;
#endif
}

uint8_t RadioManagement_PowerStep(void)
{
    const uint8_t set = RadioManagement_PowerStepSet();
#ifdef PMR171_BOARD
    if (set != 0 && pmr171_step_now != 0)
    {
        return pmr171_step_now;
    }
#endif
    return set;
}

#ifdef RF_BRD_MCHF
const pa_info_t mchf_pa =
{
        .name  = "mcHF PA",
        .reference_power = 5000.0,
        .max_freq = 32000000,
        .min_freq =  1800000,
        .max_am_power = 2000,
        .max_power = 10000,
};
#endif  // RF_BRD_MCHF


#ifdef RF_BRD_LAPWING
const pa_info_t mchf_pa =
{
        .name  = "Lapwing PA",
        .reference_power = 5000.0,
        .max_freq = 1300 * 1000000,
        .min_freq = 1240 * 1000000,
        .max_am_power = 2000,
        .max_power = 20000,
};
#endif // LAPWING



// The following descriptor table has to be in the order of the enum digital_modes_t in  radio_management.h
// This table is stored in flash (due to const) and cannot be written to
// for operational data per mode [r/w], use a different table with order of modes
const digital_mode_desc_t digimodes[DigitalMode_Num_Modes] =
{
    { "DIGITAL" , true },
#ifdef USE_FREEDV
    { "FreeDV"  , true },
#endif
    { "RTTY"    , true },
    { "BPSK"    , true },
};

static void RadioManagement_SetCouplingForFrequency(uint32_t freq);
static void RadioManagement_SetHWFiltersForFrequency(uint32_t freq);


/**
 * @brief returns the "real" frequency translation mode for a given transceiver state. This may differ from the configured one due to modulation demands
 *
 */
uint32_t RadioManagement_GetRealFreqTranslationMode(uint32_t txrx_mode, uint32_t dmod_mode, uint32_t iq_freq_mode)
{
    uint32_t retval = iq_freq_mode;
    if (dmod_mode == DEMOD_CW && txrx_mode == TRX_MODE_TX)
    {
        retval = FREQ_IQ_CONV_MODE_OFF;
    }
    return retval;
}


/**
 * @brief permits to dis/enable a digital codec (or get back to analog)
 */
void RadioManagement_ChangeCodec(uint32_t codec, bool enableCodec)
{
    // codec == 0 -> Analog Sound
    // all other codecs -> digital codec
    if (codec == 0)
    {
        ts.dvmode = false;
    }
    else
    {
        ts.dvmode = enableCodec;
    }
    ts.digital_mode = codec;
}







/**
 * Returns the scaling which needs to be applied to the standard signal level (which delivers the PA_REFERENCE_POWER)
 * in order to output  the request power.
 * @param powerMw requested power in mW. mW =< 0.0 returns scale 1
 * @return scaling (gain)
 */
float32_t RadioManagement_CalculatePowerFactorScale(float32_t powerMw)
{
    float32_t retval = 1.0;
    if (powerMw > 0)
    {
        retval = sqrtf(powerMw / mchf_pa.reference_power);
    }
    return retval;
}

/**
 *
 * Depends on globals: ts.pwr_adj, ts.power_level, df.tune_old, ts.flags2 & FLAGS2_LOW_BAND_BIAS_REDUCE
 *                     (PMR171_BOARD, in a band and outside every band: the TX frequency, RadioManagement_GetTXDialFrequency)
 * Impacts globals:    ts.tx_power_factor
 * @param band
 * @return true if the power factor value differs from previous
 */
static bool RadioManagement_SetBandPowerFactor(const BandInfo* band, int32_t power)
{
    float32_t   pf_bandvalue;    // used as a holder for percentage of power output scaling

#ifdef PMR171_BOARD
    /* dial-fix-2: the band of the TX frequency, never the one passed: a power change while keyed passes ts.band
     * (link, CAT, PA panel), which need not be the TX frequency's band (split, a frequency set in TX) */
    band = RadioManagement_GetBand(RadioManagement_GetTXDialFrequency());
#endif

#ifdef PMR171_BOARD
    /* hf-power: on the PMR-171's HF path the stock's own rule (eepromcal_hfp_factor): the band's row or
     * table B by variant A, our level as the stock's step S, capped at 0.55. Inputs not known: no drive,
     * and the key-up is refused (Pmr171TxSwitch_KeyUpRefused). Other models and VHF/UHF: UHSDR's below. */
    {
        float hf_pf = 0;
        const int hf = Pmr171EepromCal_HfFactor(RadioManagement_GetTXDialFrequency(), pmr171_step_now, &hf_pf);   /* power-steps */
        if (hf != 0)
        {
            const float32_t old_pf = ts.tx_power_factor;
            ts.tx_power_factor = hf > 0 ? hf_pf : 0;
            ts.power_modified |= (ts.tx_power_factor == 0);
            return ts.tx_power_factor != old_pf;
        }
    }
    /* power-steps: VHF/UHF on the PMR-171 (refused at key-up until confirmed): the step does nothing there, the factor
     * stays UHSDR's at its lowest level, 0.5 W */
    if (RadioManagement_PowerLevels() != &mchf_power_levelsInfo)
    {
        power = mchf_rf_power_levels[PA_LEVEL_MINIMAL].mW;
    }
#endif

#ifdef PMR171_BOARD
    /* menu-out-fix-6: outside every band of the set (between bands, or a band the set lacks: 27.185 MHz, 7.25 MHz in
     * ITU 1), our TX policy alone has passed the key-up. The factor is the lower of the two bands either side of the
     * frequency in the set, at the same level (full or reference), each with its own bias-reduce scale: never more than
     * either neighbour's calibration gives. Below the lowest band or above the highest, that one band's. Replaces
     * UHSDR's straight line from 80 m to 10 m, which ran past both ends (VHF, UHF) and over a neighbour in between. */
    if (RadioManagement_IsGenericBand(band))
    {
        /* menu-out-fix-8: the TX frequency, not df.tune_old: at a split key-up RadioManagement_ChangeFrequency can skip
         * the LO change (within 5 ticks of the last), leaving tune_old at the RX frequency */
        const uint32_t f = RadioManagement_GetTXDialFrequency();
        const BandInfo* below = NULL;
        const BandInfo* above = NULL;
        for (int idx = 0; idx < MAX_BANDS; idx++)
        {
            const BandInfo* b = bandInfo[idx];
            if (b == NULL || RadioManagement_IsGenericBand(b) || b->band_mode >= MAX_BANDS)
            {
                continue;
            }
            if (b->tune <= f && (below == NULL || b->tune > below->tune))
            {
                below = b;
            }
            if (b->tune > f && (above == NULL || b->tune < above->tune))
            {
                above = b;
            }
        }
        const uint8_t adj = power == 0 ? ADJ_FULL_POWER : ADJ_REF_PWR;
        float32_t pf_below = -1, pf_above = -1;
        if (below != NULL)
        {
            pf_below = ts.pwr_adj[adj][below->band_mode] / (RadioManagement_IsPowerFactorReduce(below->tune)? 400.0: 100.0);
        }
        if (above != NULL)
        {
            pf_above = ts.pwr_adj[adj][above->band_mode] / (RadioManagement_IsPowerFactorReduce(above->tune)? 400.0: 100.0);
        }
        pf_bandvalue = pf_below < 0 ? pf_above : pf_above < 0 ? pf_below : (pf_below < pf_above ? pf_below : pf_above);
        if (pf_bandvalue < 0)
        {
            pf_bandvalue = 0;   /* no band in the set at all: no drive */
        }
    }
    else
#endif
    // FIXME: This code needs fixing, the hack for TX Outside should at least reduce power factor for lower bands
    if (RadioManagement_IsGenericBand(band)) // we are outside a TX band
    {
        // TX outside bands **very dirty hack**
        //  FIXME: calculate based on 2 frequency points close the selected frequency, should be inter-/extrapolated
        uint32_t freq_min = RadioManagement_GetBandInfo(BAND_MODE_80)->tune;
        float32_t adj_min = ts.pwr_adj[ADJ_REF_PWR][BAND_MODE_80] / (RadioManagement_IsPowerFactorReduce(freq_min)? 400.0: 100.0);

        uint32_t freq_max = RadioManagement_GetBandInfo(BAND_MODE_10)->tune;
        float32_t adj_max = ts.pwr_adj[ADJ_REF_PWR][BAND_MODE_10] / (RadioManagement_IsPowerFactorReduce(freq_max)? 400.0: 100.0);

        float32_t delta_f = (float32_t)df.tune_old - (float32_t)freq_min; // we must convert to a signed type
        float32_t delta_points = freq_max - freq_min;

        float32_t freq_mult = delta_f / delta_points;

        pf_bandvalue =  freq_mult * (adj_max - adj_min) + adj_min;
    }
    else
    {
        pf_bandvalue = ts.pwr_adj[power == 0?ADJ_FULL_POWER:ADJ_REF_PWR][band->band_mode];
#ifdef PMR171_BOARD
        /* menu-out-fix-9: the scale from the TX frequency's side of 8 MHz, as between bands (fix-8): at a split key-up
         * df.tune_old can still be the RX frequency, on the other side */
        pf_bandvalue /= RadioManagement_IsPowerFactorReduce(RadioManagement_GetTXDialFrequency())? 400: 100;
#else
        pf_bandvalue /= RadioManagement_IsPowerFactorReduce(df.tune_old)? 400: 100;
#endif
    }

    float32_t power_factor_scale = 1.0 ;
    // now rescale to power levels below reference power (i.e for mcHF <5 watts) if necessary.
    if (power != 0)
    {
        power_factor_scale = RadioManagement_CalculatePowerFactorScale(power);
    }

    float32_t power_factor = pf_bandvalue * power_factor_scale;

    // limit hard limit for power factor since it otherwise may overdrive the PA section

    const float32_t old_pf = ts.tx_power_factor;

    ts.tx_power_factor =
            (power_factor > TX_POWER_FACTOR_MAX_INTERNAL) ?
            TX_POWER_FACTOR_MAX_INTERNAL : power_factor;

    ts.power_modified |=  (power_factor == 0 || ts.tx_power_factor != power_factor);

    return ts.tx_power_factor != old_pf;
}

/**
 * Is the currently active modulation / transceiver mode able to generate a side tone during transmit
 * Can be called during RX and TX
 *
 * @return true if the selected modulation mode permits the use of a side tone
 */
bool RadioManagement_UsesTxSidetone()
{
    return ts.dmod_mode == DEMOD_CW || is_demod_rtty() || is_demod_psk() || (ts.tune && !ts.iq_freq_mode);
}

/**
 * @brief API Function, implements application logic for changing the power level including filter changes
 *
 *
 * @param power_level The requested power level (as PA_LEVEL constants). Invalid values are not accepted
 * @returns true if power level has been changed, false otherwise
 */
bool RadioManagement_SetPowerLevel(const BandInfo* band, power_level_t power_level)
{
    bool retval = false;
    bool power_modified = false;

    const pa_power_levels_info_t* lv = RadioManagement_PowerLevels();
#ifdef PMR171_BOARD
    power_level = (power_level_t)txpr_level_held((uint8_t)power_level, lv != &mchf_power_levelsInfo); // tx-review-5 finding 5: steps 1-25
#endif
    int32_t power = power_level < lv->count ? lv->levels[power_level].mW : -1;

    if (power != -1 && band != NULL)
    {
#ifndef PMR171_BOARD
        /* menu-out-fix-6: not on the PMR-171, where our TX policy (TX lock, region, TX range) alone decides where TX
         * is allowed; a frequency outside UHSDR's band set keeps the user's level, its factor from the neighbouring
         * bands (RadioManagement_SetBandPowerFactor) */
        if (RadioManagement_IsGenericBand(band))
        {
            if(ts.flags1 & FLAGS1_TX_OUTSIDE_BANDS)
            {
                power = 50; // ~50 mW limit;
                power_modified = true;
                // I never will use this function (DF8OE)
            }
            else
            {
                power = 5; // 5mW, use very low value in case of wrong call to this function
                power_modified = true;
            }
        }
#endif

        if(ts.dmod_mode == DEMOD_AM)                // in AM mode?
        {
            if(power > mchf_pa.max_am_power || power == 0)     // yes, power over am limits?
            {
                power = mchf_pa.max_am_power;  // force to keep am limits
                power_modified = true;
            }
        }
        else if(power > mchf_pa.reference_power)
        {
            power = 0; //  0 == full power
            power_level = PA_LEVEL_FULL;
        }


#ifdef PMR171_BOARD
        /* power-steps: the step in effect: AM keeps UHSDR's AM limit as the step it gave (max_am_power / 1000, step 2),
         * and the stock's power range holds it at its top (12 on range 1); either marks the power modified */
        pmr171_step_now = 0;
        if (lv != &mchf_power_levelsInfo)
        {
            const uint8_t set = (uint8_t)(PMR171_POWER_STEPS - power_level);
            const uint8_t am = (uint8_t)(mchf_pa.max_am_power / 1000);
            uint8_t st = (ts.dmod_mode == DEMOD_AM && set > am) ? am : set;
            st = Pmr171EepromCal_StepInEffect(st);
            power_modified |= st != set;
            pmr171_step_now = st;
        }
#endif
        // Calculate TX power factor - see if power changed
        bool pf_change = RadioManagement_SetBandPowerFactor(band, power);

        if (pf_change == true || power != ts.power || ts.power_level != power_level || ts.power_modified != power_modified)
        {
            retval = true;
            ts.power_level = power_level;
            ts.power = power;
            ts.power_modified = power_modified;

            if (RadioManagement_UsesTxSidetone())
            {
                Codec_TxSidetoneSetgain(ts.txrx_mode);
            }
        }
    }

    return retval;
}

#ifdef PMR171_BOARD
volatile uint8_t pmr171_fm_open;
volatile uint32_t pmr171_fm_tx_refusals;
/* Broadcast FM open (pmr171_fm_glue.h): a TX request closes FM first (fmapp: the chip off, its
 * audio lines back), then goes on through every TX check; one whose close can't finish is refused
 * and counted here, before the TX policy's key-up, and FM stays open. */
static int RadioManagement_FmIsOpen(void *u) { (void)u; return pmr171_fm_open; }
static void RadioManagement_FmClose(void *u) { (void)u; Pmr171Fm_Close(); }
static bool RadioManagement_FmRefuse(void)
{
    static const fa_tx_ops_t fm_ops = { RadioManagement_FmIsOpen, RadioManagement_FmClose, NULL };
    if (Pmr171Music_End(MU_END_TX))   // MUSIC first (the owner, 30 Nov 2026): Bluetooth audio off, the route back
    {
        Pmr171TxRefuse_Note(TXR_SWITCH_FAILED); // MUSIC's route write failed: an expander write, as the switch's
        return true;
    }
    if (!fa_tx_handover(&fm_ops))
    {
        return false;
    }
    pmr171_fm_tx_refusals++;
    Pmr171TxRefuse_Note(TXR_FM_OPEN); // tune, PTT, CAT, the link: the screen and the links say why
    return true;
}
#endif

bool RadioManagement_Tune(bool tune)
{
#ifdef PMR171_BOARD
    if (tune && RadioManagement_FmRefuse())
    {
        return false; // tune is TX
    }
#endif
    bool retval = tune;
    const bool may_tune = RadioManagement_IsTxDisabled() == false &&  (ts.dmod_mode != DEMOD_SAM);
#ifdef PMR171_BOARD
    // tx-fix: off ends a TX the carrier keyed whatever TX lock and the mode (txsw_tune_step)
    const txsw_tune_t step = txsw_tune_step(tune, ts.txrx_mode == TRX_MODE_TX, may_tune);
#else
    const int step = may_tune ? (tune ? 1 : 2) : 0;
#endif
    if(step != 0)
    {
        if(tune)
        {
#ifdef PMR171_RX_ONLY
            Pmr171TxPolicy_RxOnlyRefuse(); // tune is TX: refused here, before the TX switch
            retval = false;
#else
            if(ts.tune_power_level != PA_LEVEL_TUNE_KEEP_CURRENT)
            {
                ts.power_temp  = ts.power_level;             //store tx level and set tune level
                ts.power_level = ts.tune_power_level;
            }

            RadioManagement_SwitchTxRx(TRX_MODE_TX,true);
            // tune ON, this will also update the power to use our
            // to our temporarily changed level

            retval = (ts.txrx_mode == TRX_MODE_TX);
            if (retval == false && ts.tune_power_level != PA_LEVEL_TUNE_KEEP_CURRENT)
            {
                ts.power_level = ts.power_temp;   // the TX switch refused the tune: the user's level back
            }
#endif
        }
        else
        {
            RadioManagement_SwitchTxRx(TRX_MODE_RX,true);                // tune OFF
            if(ts.tune_power_level != PA_LEVEL_TUNE_KEEP_CURRENT)
            {
                RadioManagement_SetPowerLevel(RadioManagement_GetBand(df.tune_new), ts.power_temp);
            }

            retval = (ts.txrx_mode == TRX_MODE_TX); // no longer tuning
        }
    }
    else
    {
        retval = false;    // no TUNE mode in AM or FM or with disabled TX!
    }
    return retval;
}

/**
 * @returns offset of tuned frequency to dial frequency in CW mode, in Hz
 */
int32_t RadioManagement_GetCWDialOffset()
{

    int32_t retval = 0;

    switch(ts.cw_offset_mode)
    {
    case CW_OFFSET_USB_SHIFT:    // Yes - USB?
    case CW_OFFSET_LSB_SHIFT:   // LSB?
    case CW_OFFSET_AUTO_SHIFT:  // Auto mode?  Check flag
        if(ts.cw_lsb)
        {
            retval += ts.cw_sidetone_freq;          // it was LSB - raise by sidetone amount
        }
        else
        {
            retval -= ts.cw_sidetone_freq;          // it was USB - lower by sidetone amount
        }
    }

    return retval;
}

/**
 * @brief returns true if the mode parameters tell us we will TX at zero if as opposed to offset frequency
 */
#ifdef PMR171_BOARD
/* the receive tune inside step 8's undo (Pmr171TxCarrier_Abort) */
static uint32_t RadioManagement_Pmr171ApplyPath(uint32_t hz); // the key-up's band path apply (part 3)
static void RadioManagement_Pmr171RxTune(void)
{
    RadioManagement_ChangeFrequency(false, df.tune_new, TRX_MODE_RX);
}
#endif

bool RadioManagement_IsTxAtZeroIF(uint8_t dmod_mode, uint8_t digital_mode)
{
    return  (
                dmod_mode == DEMOD_CW ||
                (dmod_mode == DEMOD_DIGI &&
                    (
#ifdef USE_FREEDV
                            digital_mode == DigitalMode_FreeDV
#else
                            false
#endif
                            || is_demod_psk()
#ifdef USE_RTTY_PROCESSOR
                            || is_demod_rtty()
#endif
                    )
                )
             );
}
uint32_t RadioManagement_Dial2TuneFrequency(const uint32_t dial_freq, uint8_t txrx_mode)
{
    uint32_t tune_freq = dial_freq;

    //
    // Do "Icom" style frequency offset of the LO if in "CW OFFSET" mode.  (Display freq. is also offset!)
    if(ts.dmod_mode == DEMOD_CW)            // In CW mode?
    {
        tune_freq += RadioManagement_GetCWDialOffset();
    }


    // Offset dial frequency if the RX/TX frequency translation is active and we are not transmitting in mode which
    // does not use frequency translation, this permits to use the generated I or Q channel as audio sidetone
    // that is right now RTTY, FreeDV, CW, BPSK
    if(txrx_mode != TRX_MODE_TX || RadioManagement_IsTxAtZeroIF(ts.dmod_mode, ts.digital_mode) == false)
    {
        tune_freq += AudioDriver_GetTranslateFreq();
    }

    // Extra tuning actions
    if(txrx_mode == TRX_MODE_RX)
    {
        tune_freq += (ts.rit_value*20); // Add RIT on receive
    }

    return tune_freq;
}

/**
 * @brief switch off the PA Bias to mute HF output ( even if PTT is on )
 * Using this method the PA will be effectively muted no matter what setting
 * the main bias switch has (which directly connected to the PTT HW Signal)
 * Used to suppress signal path reconfiguration noise during rx/tx and tx/rx switching
 */
void RadioManagement_DisablePaBias()
{
    Board_SetPaBiasValue(0);
}

/**
 * @brief recalculate and set the PA Bias according to requested value
 *
 * Please note that at the mcHF BIAS is only applied if the PTT HW Signal
 * is active (which is controlled using MchfBoard_EnableTXSignalPath())
 */
#ifndef PMR171_BOARD // legacy-startup (T2): the PMR-171's bias and drive come from firmware/txswitch at step 10
void RadioManagement_SetPaBias()
{

    uint32_t   calc_var;

    if((ts.pa_cw_bias) && (ts.dmod_mode == DEMOD_CW))       // is CW PA bias non-zero AND are we in CW mode?
    {
        calc_var = ts.pa_cw_bias;       // use special CW-mode bias setting
    }
    else
    {
        calc_var = ts.pa_bias;      // use "default" bias setting
    }
    calc_var = calc_var *2 + BIAS_OFFSET;

    if(calc_var > 255)
    {
        calc_var = 255;
    }
    Board_SetPaBiasValue(calc_var);
}
#endif // !PMR171_BOARD


#ifdef PMR171_BOARD
static __IO bool  radioManagement_SwitchTxRx_running; // defined below, with RadioManagement_SwitchTxRx
static int32_t radioManagement_xit_on_air; // dead-keys: the XIT the key-up added to the TX frequency, taken off at the unkey
int32_t Pmr171UiKeys_XitHz(void);          // pmr171_uikeys_glue.c: R/X's XIT, 0 unless picked
#endif

bool RadioManagement_ChangeFrequency(bool force_update, uint32_t dial_freq,uint8_t txrx_mode)
{
    // everything else uses main VFO frequency
    // uint32_t    tune_freq;
    bool lo_change_pending = false;

#ifdef PMR171_BOARD
    dial_freq = Pmr171Tune_Clamp(dial_freq); // never past the board's receive limits
    if (txrx_mode == TRX_MODE_TX)
    {
        // TX never leaves the TX policy's bound, whatever moved the frequency (a link, the
        // encoder, CAT): the key-up's check is asked again, and a refusal doesn't move and unkeys.
        const txp_result_t txp = Pmr171TxPolicy_Check(dial_freq, ts.dmod_mode);
        // tx-fix: a move off the key-up's TX switch band (PB1 or PA9 and its drive values), or
        // where the path or a value is not known, unkeys fully first; the stock's own is not known.
        // tx-carrier-2: also where step 8's frequency set can't be redone (Pmr171TxCarrier_Move)
        const bool off_band = txp == TXP_OK && (Pmr171TxSwitch_MoveRefused(dial_freq) || Pmr171TxCarrier_MoveRefused(dial_freq));
        if (txp != TXP_OK || off_band)
        {
            ts.ptt_req = false;
#ifdef PMR171_CAT
            CatDriver_DropPtt(); // a CAT program's key-up ends too; its next PTT on meets the TX check
            if (txp != TXP_OK)
            {
                Pmr171Oproto_TxRefused((uint8_t)txp);
            }
#endif
            if (df.tune_old != 0)
            {
                df.tune_new = df.tune_old; // the dial shows where TX was (protocol.md 6.7); RX comes back there
            }
            if (ts.tune)
            {
                ts.tune = RadioManagement_Tune(false);
            }
            else if (RadioManagement_SwitchTxRx_Possible())
            {
                RadioManagement_SwitchTxRx(TRX_MODE_RX, false); // its own ChangeFrequency is in RX
            }
            else
            {
                ts.tx_stop_req = true;
            }
            if (off_band && ts.txrx_mode == TRX_MODE_RX && !is_splitmode())
            {
                df.tune_new = dial_freq; // unkeyed at the old frequency: the main loop moves there in RX
            }
            return true;
        }
        // The relay rule: keyed, a move that would switch a filter relay or path bit
        // (firmware/rfpath, rfp_would_change) is refused: the frequency stays, TX goes on
        // and the dial goes back. A move inside the same filter goes on. The key-up's and
        // the unkey's own switch is SwitchTxRx's, with the PA bias off.
        if (radioManagement_SwitchTxRx_running == false && pmr171_rfpath_would_switch != NULL
                && pmr171_rfpath_would_switch(RadioManagement_Pmr171SignalHz(dial_freq, txrx_mode)))
        {
            if (df.tune_old != 0)
            {
                df.tune_new = df.tune_old;
            }
            return true;
        }
        // tx-vu-4 (tx-review-8 finding 2): the factor was the key-up's; a move that goes on never leaves it
        // above what a key-up here would get (between bands, the lower neighbour's), and never raises it
        if (radioManagement_SwitchTxRx_running == false)
        {
            ts.tx_power_factor = Pmr171EepromCal_MoveFactor(dial_freq, pmr171_step_now, ts.tx_power_factor);
        }
    }
#endif
    // Calculate actual tune frequency
    ts.tune_freq_req = RadioManagement_Dial2TuneFrequency(dial_freq, txrx_mode);

    if((ts.tune_freq != ts.tune_freq_req) || df.temp_factor_changed || force_update )  // did the frequency NOT change and display refresh NOT requested??
    {

        if(ts.sysclock-ts.last_tuning > 5 || ts.last_tuning == 0)     // prevention for SI570 crash due too fast frequency changes
        {
            Oscillator_ResultCodes_t lo_prep_result = osc->prepareNextFrequency(ts.tune_freq_req, df.temp_factor);
            // first check and mute output if a large step is to be done
            if(osc->isNextStepLarge() == true)     // did the tuning require that a large tuning step occur?
            {
                // 18 is a little more than 10ms (15 ==10ms) which is max for the Si570 to change the frequency
                if (ts.audio_dac_muting_buffer_count < 18)
                {
                    ts.audio_dac_muting_buffer_count = 18;
                }
                if (ts.audio_processor_input_mute_counter < 18)
                {
                    ts.audio_processor_input_mute_counter = 18;
                }
            }

            ts.last_tuning = ts.sysclock;


            ts.last_lo_result  = lo_prep_result;

            Oscillator_ResultCodes_t lo_exec_result = OSC_TUNE_IMPOSSIBLE;
            if (lo_prep_result != OSC_TUNE_IMPOSSIBLE)
            {
                // Set frequency
                lo_exec_result = osc->changeToNextFrequency();
            }

            // if i2c error or verify error, there is a chance that we can fix that, so we mark this
            // as NOT executed, in all other cases we assume the change has happened (but may prevent TX)
            if (lo_exec_result != OSC_COMM_ERROR && lo_exec_result != OSC_ERROR_VERIFY)
            {
                df.temp_factor_changed = false;
                ts.tune_freq = ts.tune_freq_req;        // frequency change required - update change detector
                // Save current freq
                df.tune_old = dial_freq;
            }
            else
            {
                ts.last_lo_result = lo_exec_result;
            }

            if (ts.last_lo_result == OSC_OK || ts.last_lo_result == OSC_TUNE_LIMITED)
            {

                ts.tx_disable &= ~TX_DISABLE_OUTOFRANGE;
            }
            else
            {
                ts.tx_disable |= TX_DISABLE_OUTOFRANGE;
            }

            uint32_t tune_freq_real = ts.tune_freq;

            bool hop_holds = false;
#if defined(PMR171_BOARD) && defined(PMR171_CAT)
            hop_holds = txrx_mode == TRX_MODE_RX && Pmr171Hop_DialTune(); // Hop runs: the LO and band filters stay on the cell
#endif
            RadioManagement_SetCouplingForFrequency(tune_freq_real);    // adjust wattmeter coupling factor
            if (!hop_holds)
            {
#ifdef PMR171_BOARD
                // bandpath-fix part 2: the filters by the signal's frequency (the dial, RIT in receive),
                // never the LO's; where the LO change didn't execute, the dial it still has (tune_old)
                RadioManagement_SetHWFiltersForFrequency(RadioManagement_Pmr171SignalHz(
                        bpf_rx_path_dial(dial_freq, df.tune_old, ts.tune_freq == ts.tune_freq_req), txrx_mode));
#else
                RadioManagement_SetHWFiltersForFrequency(tune_freq_real);  // check the filter status with the new frequency update
#endif
            }
#ifdef PMR171_BOARD
            if (txrx_mode == TRX_MODE_RX && pmr171_pll_tune != NULL && !hop_holds)
            {
                pmr171_pll_tune(tune_freq_real); // the receive LO, never in transmit
                if (pmr171_rx_after_lo != NULL)
                {
                    // expander 4 receive bits, then the BK4819 receive-on; part 2: the band bits by the signal
                    pmr171_rx_after_lo(RadioManagement_Pmr171SignalHz(dial_freq, TRX_MODE_RX));
                }
            }
            else if (txrx_mode == TRX_MODE_TX && Pmr171TxCarrier_Move(dial_freq) != 0)
            {
                // tx-review-4 finding 5: a keyed move re-runs step 8's frequency set; a write failed: TX ends,
                // tx-review-5 finding 3: at once. The move is now refused (Pmr171TxCarrier_MoveRefused), so
                // this call again takes the off-band path above: the full unkey, as an off-band move's
                return RadioManagement_ChangeFrequency(force_update, dial_freq, txrx_mode);
            }
#endif
            AudioManagement_CalcIqPhaseGainAdjust(tune_freq_real);

            // Inform Spectrum Display code that a frequency change has happened
            ts.dial_moved = 1;
        }
        else
        {
            lo_change_pending = true;
        }

    }

    // successfully executed the change
    return lo_change_pending == false;
}

/**
 * @brief temporary muting of the receiver when making changes which may cause audible pops etc., unmuting happens some 10s of milliseconds automatically later
 *
 */
void RadioManagement_MuteTemporarilyRxAudio()
{
    // save us from the loud "POP" that will occur when we change bands
    ts.audio_processor_input_mute_counter = 5 * 15;
    ts.audio_dac_muting_buffer_count = 13 * 15;
}

Oscillator_ResultCodes_t RadioManagement_ValidateFrequencyForTX(uint32_t dial_freq)
{
#ifdef PMR171_BOARD
    // PMR-171 (tx-vu): the TX policy alone decides: the TX range setting, the hardware bound
    // (txp_hw_bound), the board by model id and variant, the calibration, TX lock and region.
    // UHSDR's PA range (mchf_pa, 1.8-32 MHz) refused every key-up above 32 MHz: not asked here.
    Oscillator_ResultCodes_t retval = Pmr171TxPolicy_FreqOk(dial_freq, ts.dmod_mode) ? OSC_OK : OSC_TUNE_IMPOSSIBLE;
#else
    // get bandinfo to check if this is rx_only
    const BandInfo* bi = RadioManagement_GetBand(dial_freq);
    bool band_ok = bi != NULL && bi->rx_only == false;

    // we also check if our PA is able to support this frequency
    bool pa_ok = dial_freq >= mchf_pa.min_freq && dial_freq <= mchf_pa.max_freq;

    Oscillator_ResultCodes_t retval = (pa_ok && band_ok)? OSC_OK : OSC_TUNE_IMPOSSIBLE;
#endif

    if (retval == OSC_OK)
    {
        // PMR-171: the Si5351 is not the LO; its prepare (pmr171_osc_glue.c) and the dummy's return OSC_OK
        // at every frequency, so this refuses nothing there (tx-vu item 2)
        // we check with the si570 code if the frequency is tunable, we do not tune to it.
        retval = osc->prepareNextFrequency(RadioManagement_Dial2TuneFrequency(dial_freq, TRX_MODE_TX), df.temp_factor);
    }

    return retval;
}

/**
 * @brief returns the current LO Tune Frequency for TX
 * @returns LO Frequency in Hz
 */
uint32_t RadioManagement_GetTXDialFrequency()
{
    uint32_t retval;
    if (ts.txrx_mode != TRX_MODE_TX)
    {
        if(is_splitmode())                  // is SPLIT mode active and?
        {
            uint8_t vfo_tx;
            if (is_vfo_b())
            {
                vfo_tx = VFO_A;
            }
            else
            {
                vfo_tx = VFO_B;
            }
            retval = vfo[vfo_tx].band[ts.band->band_mode].dial_value;    // load with VFO-A frequency
        }
        else
        {
            retval = df.tune_new;
        }
    }
    else
    {
        retval = df.tune_new;
    }
    return retval;
}
/**
 * @brief returns the current LO Dial Frequency for RX
 * @returns LO Frequency in Hz
 */
uint32_t RadioManagement_GetRXDialFrequency()
{
    uint32_t baseval;
    if (ts.txrx_mode != TRX_MODE_RX)
    {
        if(is_splitmode())                  // is SPLIT mode active?
        {
            uint8_t vfo_rx;
            if (is_vfo_b())
            {
                vfo_rx = VFO_B;
            }
            else
            {
                vfo_rx = VFO_A;
            }
            baseval = vfo[vfo_rx].band[ts.band->band_mode].dial_value;    // load with VFO-A frequency
        }
        else
        {
            baseval = df.tune_new;
        }
    }
    else
    {
        baseval = df.tune_new;
    }

    return baseval + (ts.rit_value*20);
}

// globals used:
// ts.trx_mode -> R / W
// ts.band -> R
// vfo[] -> r / w
// df.tune_new -> r
// ts.dmod_mode -> r
// ts.cw_text_entry -> r
// functions called:
// RadioManagement_ValidateFrequencyForTX
// RadioManagement_IsTxDisabled()
// ts.audio_dac_muting_buffer_count -> r/w
// ts.audio_dac_muting_flag = true; // let the audio being muted initially as long as we need it
// ads.agc_holder -> w
// ads.agc_val -> r
// RadioManagement_DisablePaBias(); // kill bias to mute the HF output quickly
// Board_RedLed(LED_STATE_ON); // TX
// Board_GreenLed(LED_STATE_OFF);
// Board_EnableTXSignalPath(true); // switch antenna to output and codec output to QSE mixer
// RadioManagement_ChangeFrequency(false,df.tune_new, txrx_mode_final);
// uint8_t tx_band = RadioManagement_GetBand(tune_new);
// RadioManagement_PowerLevelChange(tx_band,ts.power_level);
// RadioManagement_SetBandPowerFactor(tx_band);
// AudioManagement_SetSidetoneForDemodMode(ts.dmod_mode,txrx_mode_final == TRX_MODE_RX?false:tune_mode);
// Codec_SwitchTxRxMode(txrx_mode_final);
// RadioManagement_SetPaBias();
// ts.txrx_switch_audio_muting_timing -> r;
// ts.audio_processor_input_mute_counter -> w;
// ts.audio_dac_muting_buffer_count -> w
// ts.audio_dac_muting_flag -> w;
// ts.tx_audio_source -> r
// ts.power_level -> r

/**
 * @brief check if all resources are available to switch tx/rx mode in an interrupt
 * @return true if all resources are available to switch tx/rx mode in an interrupt
 */
static __IO bool  radioManagement_SwitchTxRx_running;

#ifdef PMR171_BOARD
// bandpath-fix: each main-loop pass, in receive, the band path follows the signal's frequency
// (firmware/rfpath/bandfollow.h): a way in that skipped it, start-up's first apply or a failed
// apply is caught here; hop's cells and transmit are left alone.
void RadioManagement_Pmr171BandPathFollow(void)
{
    static uint8_t tried;
    static uint32_t last_try;
    int hop = 0;
#ifdef PMR171_CAT
    hop = Pmr171Hop_Running();
#endif
    // part 2: the signal's frequency for the dial in use, noted for diag, once the LO has its change
    const uint32_t sig = RadioManagement_Pmr171SignalHz(df.tune_new, ts.txrx_mode);
    Pmr171RfPath_NoteSignal(sig);
    const uint32_t now = HAL_GetTick();
    if (radioManagement_SwitchTxRx_running == false && df.tune_old == df.tune_new && Pmr171Pll_LastHz() != 0
            && bpf_follow_due(ts.txrx_mode == TRX_MODE_RX, hop, sig, Pmr171RfPath_AppliedHz(), tried, now, last_try))
    {
        RadioManagement_SetHWFiltersForFrequency(sig);
        tried = Pmr171RfPath_AppliedHz() != sig;
        last_try = now;
    }
}

// PMR-171: TX lock, the TX range or the region changed while keyed, from any source (the menu,
// CAT, a link): the key-up's TX check is asked again at once, as for a frequency move, and a
// refusal unkeys whatever holds TX (PTT, CAT, the link, VOX, an FT8 send, tune). A change that
// still allows the frequency leaves TX on. Called by Pmr171TxPolicy_Tick, each main-loop pass.
void RadioManagement_Pmr171TxRecheck(void)
{
    if (ts.txrx_mode != TRX_MODE_TX)
    {
        return;
    }
    const txp_result_t txp = Pmr171TxPolicy_Check(df.tune_new, ts.dmod_mode);
    if (txp == TXP_OK)
    {
        return;
    }
    ts.ptt_req = false;
    Pmr171TxRefuse_Note(txr_from_txp(txp)); // the screen and the links say why (tx-indicator)
#ifdef PMR171_CAT
    CatDriver_DropPtt(); // a CAT program's key-up ends too; its next PTT on meets the TX check
#endif
    if (ts.tune)
    {
        ts.tune = RadioManagement_Tune(false);
    }
    else if (RadioManagement_SwitchTxRx_Possible())
    {
        RadioManagement_SwitchTxRx(TRX_MODE_RX, false);
    }
    else
    {
        ts.tx_stop_req = true;
    }
}
#endif

/**
 * This function should only return true if it is absolutely safe to switch between Tx and Rx in an interrupt. Better safe than sorry.
 * @return true if we can switch because no code is running in a critical section
 */
bool RadioManagement_SwitchTxRx_Possible()
{
#ifdef PMR171_BOARD
    // PMR-171: switching writes the expanders and the codec on the soft I2C bus, which
    // has no lock against an interrupt (pmr171_expander_glue.h). Never from an interrupt,
    // whatever oscillator was found (the dummy one says it is ready). From the main loop,
    // the only bus user, the oscillator needs no check: the Si5351's always says no.
    if (__get_IPSR() != 0)
    {
        return false;
    }
    return RadioManagement_TxRxSwitching_IsEnabled() && Codec_ReadyForIrqCall() && radioManagement_SwitchTxRx_running == false;
#endif
    // we check all resources which may be locked by a user mode (non-interrupt activity)
    return RadioManagement_TxRxSwitching_IsEnabled() && osc->readyForIrqCall() && Codec_ReadyForIrqCall() && radioManagement_SwitchTxRx_running == false;
}

#ifdef PMR171_BOARD
static volatile uint8_t tx_by; // who asked for the pending key-up (txsw_by_t): a line (tx-review-3 finding 5), CAT (keyup-exp-2), VOX (keyup-exp-3)
#endif

void RadioManagement_SwitchTxRx(uint8_t txrx_mode, bool tune_mode)
{
#ifdef PMR171_BOARD
    if (__get_IPSR() != 0)
    {
        if (txrx_mode != TRX_MODE_RX)
        {
            Pmr171TxRefuse_Note(TXR_BUSY);
        }
        return; // never from an interrupt: the soft I2C bus has no lock against one
    }
    if (txrx_mode != TRX_MODE_RX && RadioManagement_FmRefuse())
    {
        return; // broadcast FM open: whatever path asked, no TX
    }
#endif
#ifdef PMR171_RX_ONLY
    if (txrx_mode != TRX_MODE_RX)
    {
        Pmr171TxPolicy_RxOnlyRefuse(); // never reached: every caller refuses first
        return;
    }
#endif
    radioManagement_SwitchTxRx_running = true;
    uint32_t tune_new;
    bool tx_ok = false;
    bool tx_pa_disabled = false;
#ifdef PMR171_BOARD
    txsw_op_t txsw_ops[TXSW_MAX_OPS]; // the stock's TX switching steps (firmware/txswitch)
    uint32_t rx_dial = df.tune_new; // bandpath-fix part 3: the dial a refused key-up leaves (in split, the RX VFO's)
    const int keyed_before = ts.txrx_mode == TRX_MODE_TX;
#endif

    // ts.last_tuning = 0;                  // prevents transmitting on wrong frequency during "RX bk phases"

    if(is_splitmode())                  // is SPLIT mode active?
    {
        uint8_t vfo_tx,vfo_rx;
        if (is_vfo_b())
        {
            vfo_rx = VFO_B;
            vfo_tx = VFO_A;
        }
        else
        {
            vfo_rx = VFO_A;
            vfo_tx = VFO_B;
        }
        if(txrx_mode == TRX_MODE_TX)     // are we in TX mode?
        {
            if(ts.txrx_mode == TRX_MODE_RX)                         // did we want to enter TX mode?
            {
                vfo[vfo_rx].band[ts.band->band_mode].dial_value = df.tune_new; // yes - save current RX frequency in RX VFO location
            }
            tune_new = vfo[vfo_tx].band[ts.band->band_mode].dial_value;    // load with TX VFO frequency
        }
        else                    // we are in RX mode
        {
            tune_new = vfo[vfo_rx].band[ts.band->band_mode].dial_value;    // load with RX VFO frequency
        }
#ifdef PMR171_BOARD
        rx_dial = vfo[vfo_rx].band[ts.band->band_mode].dial_value;
#endif
    }
    else
    {
        // we just take the current one if not in split mode
        tune_new = df.tune_new;
    }

#ifdef PMR171_BOARD
    if (txrx_mode == TRX_MODE_TX)
    {
        if (ts.txrx_mode == TRX_MODE_RX)
        {   // dead-keys: XIT moves TX only: every key-up check below, and the TX frequency set, get the shifted one
            radioManagement_xit_on_air = Pmr171UiKeys_XitHz();
            tune_new = txp_tx_hz(tune_new, radioManagement_xit_on_air);
        }
        tune_new = Pmr171Tune_Clamp(tune_new); // tx-fix: every key-up check asks for what ChangeFrequency sets
    }
    else if (ts.txrx_mode == TRX_MODE_TX)
    {   // dead-keys: the unkey: the dial back where it was (in split, RX comes from its own VFO)
        if (!is_splitmode())
        {
            tune_new = txp_tx_hz(tune_new, -radioManagement_xit_on_air);
        }
        radioManagement_xit_on_air = 0;
    }
#endif
    if(txrx_mode == TRX_MODE_TX)
    {
        // FIXME: Not very robust code, make sure Validate always returns TUNE_IMPOSSIBLE in case of issues
        tx_ok = RadioManagement_ValidateFrequencyForTX(tune_new) != OSC_TUNE_IMPOSSIBLE;
#ifdef PMR171_BOARD
        uint8_t why = tx_ok ? TXR_NONE : TXR_FREQ; // tx-indicator: the reason a refusal shows, the policy's first
#endif


        // this code handles the ts.tx_disable
        // even if ts.tx_disble is set in CW and only in CW we still switch to TX
        // but leave the PA disabled. This is for support of CW training right with the mcHF.
        if (RadioManagement_IsTxDisabled() || ts.cw_text_entry)
        {
            if ((tx_ok == true && ts.dmod_mode == DEMOD_CW) || ts.cw_text_entry)
            {
                tx_pa_disabled = true;
            }
            else
            {
                // in any other case, it is not okay to transmit with ts.tx_disable == true
                tx_ok = false;
#ifdef PMR171_BOARD
                if (why == TXR_NONE)
                {
                    why = TXR_TX_DISABLED; // TX lock itself: the policy's TXP_REFUSED_TX_LOCK below
                }
#endif
            }
        }

#ifdef PMR171_BOARD
        // PMR-171: no TX unless the TX policy allows it, whatever path got here.
        // Under TX lock this also ends UHSDR's sidetone-only CW "TX".
        // The TX protection (SWR, PA temperature, battery, TX timer) is part of the
        // hardware-bound stage: after the bound, before TX lock and region lock.
        const txp_result_t txp = Pmr171TxPolicy_KeyUp(tune_new, ts.dmod_mode); // sets pmr171_tx_pa from the row
        const uint8_t why_uhsdr = why; // cat-modes: UHSDR's own refusal (frequency, TX disable): first match wins
        bool why_policy = false;       // except over the policy's and the protection's reason, as TX lock's
        int txpr = TXPR_OK; // the protection is asked as before: not after the bound or an unknown mode
        if (txp == TXP_REFUSED_HW_BOUND || txp == TXP_REFUSED_BAD_MODE
                || (txpr = Pmr171TxProtect_KeyUp()) != 0 || txp != TXP_OK)
        {
            tx_ok = false;
            why = txpr != TXPR_OK ? txr_from_txpr((txpr_reason_t)txpr) : txr_from_txp(txp);
            why_policy = true;
        }
        else if (pmr171_cw_practice != 0) // dead-settings: CW practice (the stock's TRAINING): no TX at all
        {
            tx_ok = false;
            why = TXR_PRACTICE;
        }
        else if (Pmr171TxCarrier_Faulted()) // tx-review-4 finding 2: an unkey's BK4819 write never went out: no key-up until a restart
        {
            tx_ok = false;
            ts.ptt_req = false;
#ifdef PMR171_CAT
            CatDriver_DropPtt();
#endif
            why = TXR_UNKEY_FAILED;
        }
        else if (Pmr171TxCarrier_IfRefused(tune_new)) // txif-import: the TX IF (stock ids 74, 73) not loaded or out of range: nothing switches
        {
            tx_ok = false;
            ts.ptt_req = false;
#ifdef PMR171_CAT
            CatDriver_DropPtt();
#endif
            why = TXR_TX_IF_UNKNOWN; // its own reason, on the screen and to the links (56)
        }
        else if (Pmr171TxSwitch_VuRefused(tune_new)) // tx-vu: VHF/UHF's drive not confirmed (PMR171_VU_CONFIRM): its own reason
        {
            tx_ok = false;
            ts.ptt_req = false;
#ifdef PMR171_CAT
            CatDriver_DropPtt();
#endif
            why = TXR_VU_UNKNOWN; // 57 to the links, its text on the screen
        }
        else if (Pmr171TxCarrier_FmHiRefused(tune_new)) // tx-vu: FM from 17 MHz, a BK4819 direct value not known: its own reason
        {
            tx_ok = false;
            ts.ptt_req = false;
#ifdef PMR171_CAT
            CatDriver_DropPtt();
#endif
            why = TXR_FM_HI_UNKNOWN; // 58
        }
        else if (!Pmr171EepromCal_CouplingHeld(tune_new)) // tx-vu-2: the meter's coupling factor not the unit's own (not in its store, or above 60 MHz): its own reason
        {
            tx_ok = false;
            ts.ptt_req = false;
#ifdef PMR171_CAT
            CatDriver_DropPtt();
#endif
            why = TXR_PWR_CAL_UNKNOWN; // 59
        }
        else if ((txpr = Pmr171TxSwitch_KeyUpRefused(tune_new)) != 0) // no TX path known here, or a value this band needs: nothing switches
        {
            tx_ok = false;
            ts.ptt_req = false;
            why = txr_from_txpr((txpr_reason_t)txpr); // the links get 46 or 45; the protection's strip shows the text
        }
#ifdef PMR171_CAT
        else if (Pmr171Hop_TxRefuse()) // Hop on: no TX hops yet (PMR171_HOP_TX_REASON in the strip); nothing keys
        {
            tx_ok = false;
            ts.ptt_req = false;
            CatDriver_DropPtt();
            why = TXR_HOP; // the app sees HOP_STATE on too
        }
        else if (ts.dmod_mode == DEMOD_DIGI && Pmr171Crypt_ClearRefuse(
#ifdef USE_FREEDV
                    ts.digital_mode == DigitalMode_FreeDV ? PMR171_CRYPT_NO_VOICE :
#endif
                    PMR171_CRYPT_NO_DIGI)) // Crypt on: FreeDV, PSK and RTTY aren't sealed; nothing keys
        {
            tx_ok = false;
            ts.ptt_req = false;
            CatDriver_DropPtt();
            why = TXR_CRYPT; // the reason in the strip
        }
#endif
        if (!tx_ok)
        {
            if (why_uhsdr != TXR_NONE && !why_policy)
            {
                why = why_uhsdr; // cat-modes: a check after the policy's no longer hides it (test_txchain)
            }
            Pmr171TxRefuse_Note(why); // the screen and the links say why (tx-indicator)
        }
#endif

        if (is_demod_psk())
        {
        	Psk_Modulator_PrepareTx();
        }
    }

    uint8_t txrx_mode_final = tx_ok?txrx_mode:TRX_MODE_RX;

    // only switch mode if tx was permitted or rx was requested
    if (txrx_mode_final != ts.txrx_mode || txrx_mode_final == TRX_MODE_RX)
    {
        // there is in fact a switch happening
        // which may cause audio issues
        if (txrx_mode_final != ts.txrx_mode)
        {

            ts.audio_dac_muting_buffer_count = 2; // wait at least 2 buffer cycles
            ts.audio_dac_muting_flag = true; // let the audio being muted initially as long as we need it
            RadioManagement_DisablePaBias(); // kill bias to mute the HF output quickly
        }

        if(txrx_mode_final == TRX_MODE_TX)
        {


            // We mute the audio BEFORE we activate the PTT.
            // This is necessary since U3 is switched the instant that we do so,
            // rerouting audio paths and causing all sorts of disruption including CLICKs and squeaks.
            Codec_PrepareTx(ts.txrx_mode); // 5ms

            while (ts.audio_dac_muting_buffer_count >0)
            {
                // TODO: Find a better solution here
                asm("nop"); // just wait a little for the silence to come out of the audio path
                // this can take up to 1.2ms (time for processing two audio buffer dma requests
            }

            // this is here to allow CW training
            // with ts.tx_disabled on nothing will be transmitted but you can hear the sidetone
            if (tx_pa_disabled == false)
            {
#ifdef PMR171_BOARD
                // the stock's steps 4-6 (tuner source code, PB1 or PA9, exp 1 bits 8-10), then the LEDs (step 7).
                // tx-review-3 finding 3: a failed step undoes them all and the rest runs as the switch to
                // receive: refused before PB1 or PA9 went high, unkeyed fully after; the reason shown.
                const unsigned kn = Pmr171TxSwitch_KeyOps(txsw_ops, tune_mode ? TXSW_BY_TUNE : tx_by);
                tx_by = TXSW_BY_OTHER;
                if (txsw_key_failed(txsw_ops, kn, Pmr171TxSwitch_Run(txsw_ops, kn, 1)) != TXSW_KEY_DONE)
                {
                    Pmr171TxSwitch_Run(txsw_ops, Pmr171TxSwitch_UnkeyOps(txsw_ops), 0);
                    ts.ptt_req = false;
#ifdef PMR171_CAT
                    CatDriver_DropPtt();
#endif
                    Pmr171TxRefuse_Note(TXR_SWITCH_FAILED);
                    txrx_mode_final = TRX_MODE_RX;
                }
                Board_RedLed(LED_STATE_ON); // TX
                Board_GreenLed(LED_STATE_OFF);
#else
                Board_RedLed(LED_STATE_ON); // TX
                Board_GreenLed(LED_STATE_OFF);
                Board_EnableTXSignalPath(true); // switch antenna to output and codec output to QSE mixer
#endif
            }
        }

#ifdef PMR171_BOARD
        if (txrx_mode == TRX_MODE_TX && txrx_mode_final == TRX_MODE_RX)
        {   // dead-keys: a refused key-up: the dial stays where it was (part 3: in split too)
            tune_new = bpf_refused_dial(rx_dial, keyed_before, is_splitmode(), radioManagement_xit_on_air);
            radioManagement_xit_on_air = 0;
        }
#endif
        df.tune_new = tune_new;
#ifdef PMR171_BOARD
        if (txrx_mode_final == TRX_MODE_RX)
        {
            Pmr171TxCarrier_Unkey(0); // tx-carrier: the stock's receive frequency set, the Si5351 first
        }
#endif
#ifdef PMR171_BOARD
        int path_off = 0; // bandpath-fix: the key-up's band path check
#endif
        RadioManagement_ChangeFrequency(false,df.tune_new, txrx_mode_final);
#ifdef PMR171_BOARD
        if (txrx_mode_final == TRX_MODE_RX)
        {
            Pmr171TxCarrier_Unkey(1); // then the BK4819 receive-on and the exp 7 code
        }
        else if ((path_off = bpf_keyup_refused(RadioManagement_Pmr171SignalHz(df.tune_new, TRX_MODE_TX),
                Pmr171RfPath_AppliedHz(), keyed_before, RadioManagement_Pmr171ApplyPath)) != 0 || Pmr171TxCarrier_Key(tune_new) != 0)
        {
            // step 8 (the TX frequency set) refused or a write failed: undone, then the
            // switch's unkey and the rest as the switch to receive, the reason shown
            // tx-review-4 finding 6: in the stock's unkey order, the BK4819's receive-on before PB1 low
            ts.ptt_req = false;
#ifdef PMR171_CAT
            CatDriver_DropPtt();
#endif
            // bandpath-fix: the band path not the TX frequency's (bandfollow): nothing keys, undone the same way
            Pmr171TxRefuse_Note(path_off ? TXR_PATH_MISMATCH : TXR_SWITCH_FAILED);
            txrx_mode_final = TRX_MODE_RX;
            // part 3 (bandpath-review finding 1): the dial as it was, XIT not left added, before the receive tune
            tune_new = df.tune_new = bpf_refused_dial(rx_dial, keyed_before, is_splitmode(), radioManagement_xit_on_air);
            radioManagement_xit_on_air = 0;
            Pmr171TxCarrier_Abort(RadioManagement_Pmr171RxTune);
        }
#endif
        // ts.audio_dac_muting_flag = true; // let the audio being muted initially as long as we need it

        // there might have been a band change between the modes, make sure to have the power settings fitting the mode
        if (txrx_mode_final == TRX_MODE_TX)
        {
            RadioManagement_SetPowerLevel(RadioManagement_GetBand(tune_new),ts.power_level);
        }

        AudioManagement_SetSidetoneForDemodMode(ts.dmod_mode,txrx_mode_final == TRX_MODE_RX?false:tune_mode);
        // make sure the audio is set properly according to txrx and tune modes

        if (txrx_mode_final == TRX_MODE_RX)
        {

            while (ts.audio_dac_muting_buffer_count >0)
            {
                // TODO: Find a better solution here
                asm("nop"); // just wait a little for the silence to come out of the audio path
                // this can take up to 1.2ms (time for processing two audio buffer dma requests
            }

            Board_EnableTXSignalPath(false); // switch antenna to input and codec output to lineout
#ifdef PMR171_BOARD
            // the stock's unkey: DACs 0, PB1 low, PA9 low, exp 2 bits 3 and 4 low, tuner codes 6 then 4
            Pmr171TxSwitch_Run(txsw_ops, Pmr171TxSwitch_UnkeyOps(txsw_ops), 0);
#endif
            Board_RedLed(LED_STATE_OFF);      // TX led off
            Board_GreenLed(LED_STATE_ON);      // TX led off
            ts.audio_dac_muting_flag = false; // unmute audio output
            //CwGen_PrepareTx(); // make sure the keyer is set correctly for next round
            // commented out as resetting now part of cw_gen state machine
        }

        if (ts.txrx_mode != txrx_mode_final)
        {
            Codec_SwitchTxRxMode(txrx_mode_final);

            if (txrx_mode_final == TRX_MODE_TX)
            {
#ifdef PMR171_BOARD
                // legacy-startup (T2): UHSDR's RadioManagement_SetPaBias stood here and wrote nothing (its value is
                // at least BIAS_OFFSET 25, and Board_SetPaBiasValue writes only for 0): firmware/test/test_keyup_ops.c
                Pmr171TxSwitch_Run(txsw_ops, Pmr171TxSwitch_DriveOps(txsw_ops), 0); // step 10, after the codec (step 9)
#else
                RadioManagement_SetPaBias();
#endif
                uint32_t input_mute_time = 0, dac_mute_time = 0, dac_mute_time_mode = 0, input_mute_time_mode = 0; // aka 1.3ms
                // calculate expire time for audio muting in interrupts, it is 15 interrupts per 10ms
                dac_mute_time = ts.txrx_switch_audio_muting_timing * 15;

                if (ts.dmod_mode != DEMOD_CW)
                {
                    switch(ts.tx_audio_source)
                    {

                    case TX_AUDIO_DIG:
                        dac_mute_time_mode = 0* 15; // Minimum time is 0ms
                        break;
                    case TX_AUDIO_LINEIN_L:
                    case TX_AUDIO_LINEIN_R:
                        dac_mute_time_mode = 4 * 15; // Minimum time is 40ms
                        input_mute_time_mode = dac_mute_time_mode;
                        break;
                    case TX_AUDIO_MIC:
                        dac_mute_time_mode = 4* 15; // Minimum time is 40ms
                        input_mute_time_mode = dac_mute_time_mode;
                        break;
                    }
                }

                dac_mute_time = (dac_mute_time > dac_mute_time_mode)? dac_mute_time : dac_mute_time_mode;
                input_mute_time = (input_mute_time > input_mute_time_mode)? input_mute_time : input_mute_time_mode;

                ts.audio_processor_input_mute_counter = input_mute_time;
                ts.audio_dac_muting_buffer_count =   dac_mute_time; // 15 == 10ms

                ts.audio_dac_muting_flag = false; // unmute audio output unless timed muting is active
            }
            ts.txrx_mode = txrx_mode_final;
        }
    }
    radioManagement_SwitchTxRx_running = false;
}



/*
 * @returns: false -> use USB, true -> use LSB
 */
bool RadioManagement_CalculateCWSidebandMode()
{
    bool retval = false;
    switch(RadioManagement_CWConfigValueToModeEntry(ts.cw_offset_mode)->sideband_mode)
    {
    case CW_SB_AUTO:                     // For "auto" modes determine if we are above or below threshold frequency
        // if (RadioManagement_SSB_AutoSideBand(df.tune_new) == DEMOD_USB)   // is the current frequency above the USB threshold?
        retval = (df.tune_new <= USB_FREQ_THRESHOLD && RadioManagement_GetBand(df.tune_new)->band_mode != BAND_MODE_60);
        // is the current frequency below the USB threshold AND is it not 60m? -> LSB
        break;
    case CW_SB_LSB:
        retval = true;
        break;
    case CW_SB_USB:
    default:
        retval = false;
        break;
    }
    return retval;
}


typedef struct BandFilterDescriptor
{
    uint32_t upper;
    uint16_t band_mode;
} BandFilterDescriptor;

// TODO: This code below approach assumes that all filter hardware uses a set of separate filter banks
// other approaches such as configurable filters need a different approach, should be factored out
// into some hardware abstraction at some point

// The descriptor array below has to be ordered from the lowest BPF frequency filter
// to the highest.
static const BandFilterDescriptor mchf_rf_bandFilters[] =
{
    {  4000000,  0 },
    {  8000000,  1 },
    { 16000000,  2 },
    { 32000000,  3 },
};

const int BAND_FILTER_NUM = sizeof(mchf_rf_bandFilters)/sizeof(BandFilterDescriptor);


/**
 * @brief Select and activate the correct BPF for the frequency given in @p freq
 *
 *
 * @param freq The frequency to activate the BPF for in Hz
 *
 * @warning  If the frequency given in @p freq is too high for any of the filters, no filter change is executed.
 */
#ifdef PMR171_BOARD
uint8_t pmr171_rfpath_model = PMR171_RFPATH_MODEL_DEFAULT;
rfp_board_t pmr171_board = { RFP_BOARD_UNKNOWN, RFP_BOARD_UNKNOWN };
int (*pmr171_rfpath_switch)(uint32_t hz);
int (*pmr171_rfpath_would_switch)(uint32_t hz);
void (*pmr171_pll_tune)(uint32_t hz); // the receive LO on SPI4 (pmr171_pll_glue.c)
void (*pmr171_rx_after_lo)(uint32_t hz); // after it: expander 4, the BK4819 (pmr171_bk4819_glue.c)
#endif

#ifdef PMR171_BOARD
/* bandpath-fix part 2: the signal's frequency the filters are chosen by (firmware/rfpath/bandfollow.h) */
uint32_t RadioManagement_Pmr171SignalHz(uint32_t dial_freq, uint8_t txrx_mode)
{
    // part 3 (bandpath-review finding 4): keyed, CW's shift modes key on the carrier, the dial plus or minus the sidetone
    return bpf_signal_hz(dial_freq, txrx_mode == TRX_MODE_RX, txrx_mode == TRX_MODE_RX ? (int32_t)ts.rit_value * 20 : 0,
            txrx_mode == TRX_MODE_TX && ts.dmod_mode == DEMOD_CW ? Pmr171TxCarrier_CwOffset(dial_freq) : 0);
}
/* part 3: the key-up's band path apply (bpf_keyup_refused), outside the LO retune guard: the path's frequency after */
static uint32_t RadioManagement_Pmr171ApplyPath(uint32_t hz)
{
    RadioManagement_SetHWFiltersForFrequency(hz);
    return Pmr171RfPath_AppliedHz();
}
void RadioManagement_SetHWFiltersForTune(uint32_t tune_freq)
{
    RadioManagement_SetHWFiltersForFrequency(tune_freq);
}
#endif
static void RadioManagement_SetHWFiltersForFrequency(uint32_t freq)
{
#ifdef PMR171_BOARD
    if (pmr171_rfpath_switch != NULL && pmr171_rfpath_switch(freq))   // the PMR-171's filters are on the expanders (firmware/rfpath)
    {
        nr_params.first_time = 1; // a filter changed: restart the NR routine, as below
    }
    return;
#endif
    for (int idx = 0; idx < BAND_FILTER_NUM; idx++)
    {
        if(freq < mchf_rf_bandFilters[idx].upper)       // are we low enough if frequency for this band filter?
        {
            if(ts.filter_band != mchf_rf_bandFilters[idx].band_mode)
            {
                Board_SelectLpfBpf(mchf_rf_bandFilters[idx].band_mode);
                ts.filter_band = mchf_rf_bandFilters[idx].band_mode;
                nr_params.first_time = 1; // in case of any Bandfilter change restart the NR routine
            }
            break;
        }
    }
}

typedef struct
{
    uint32_t upper;
    uint16_t coupling_band;
} CouplingDescriptor;

static const CouplingDescriptor mchf_rf_coupling[] =
{
    { 200000,  COUPLING_2200M},
    { 600000,  COUPLING_630M},
    { 2500000, COUPLING_160M},
    { 4250000, COUPLING_80M},
    { 8000000, COUPLING_40M},
    { 16000000, COUPLING_20M},
    { 32000000, COUPLING_15M},
    { 60000000, COUPLING_6M},
};

const int COUPLING_NUM = sizeof(mchf_rf_coupling)/sizeof(CouplingDescriptor);


/**
 * @brief Select and activate the correct coupling factor for the wattmeter for the frequency given in @p freq
 *
 *
 * @param freq The frequency in Hz
 *
 * @warning  If the frequency given in @p freq is too high , no change is executed.
 */
static void RadioManagement_SetCouplingForFrequency(uint32_t freq)
{
    for (int idx = 0; idx < COUPLING_NUM; idx++)
    {
        if(freq < mchf_rf_coupling[idx].upper)       // are we low enough if frequency for this coupling factor?
        {
            ts.coupling_band = mchf_rf_coupling[idx].coupling_band;
            break;
        }
    }
}

/**
 * @brief shall the stored power factor be interpreted as coarse or fine (4*resolution of coarse)
 * @param freq in Hertz
 */
bool RadioManagement_IsPowerFactorReduce(uint32_t freq)
{
    return (((freq < 8000000) && (ts.flags2 & FLAGS2_LOW_BAND_BIAS_REDUCE))
        || ((freq >= 8000000) && (ts.flags2 & FLAGS2_HIGH_BAND_BIAS_REDUCE))) != 0;

}




/*
 * @brief returns the band according to the given frequency
 * @param freq  frequency to get band for. Unit is Hertz. This value is used without any further adjustments and should be the intended RX/TX frequency and NOT the IQ center frequency
 *
 */
void RadioManagement_SetDemodMode(uint8_t new_mode)
{
    ts.dsp.inhibit++;
    ads.af_disabled++;

    if (new_mode == DEMOD_DIGI)
    {
        // pmr171: DigitalMode_None stays: DIGI with no codec, the audio to and from the USB sound card
        // (UHSDR made it the first codec, FreeDV, so DIGI fell to FreeDV)
        RadioManagement_ChangeCodec(ts.digital_mode,1);
    }
    else if (ts.dmod_mode == DEMOD_DIGI)
    {
            RadioManagement_ChangeCodec(ts.digital_mode,0);
            // FIXME:  Maybe we should better handle the
            // mode switching centrally for all modes
            AudioNr_Prepare(); // prepare AudioNr for use after FreeDV using the same buffer
    }

    if (new_mode == DEMOD_FM && ts.dmod_mode != DEMOD_FM)
    {
        // ads.fm_squelched = true;
        // ads.fm_sql_avg = 1;
    }

    if (ts.cw_offset_shift_keep_signal == true && (ts.cw_offset_mode == CW_OFFSET_AUTO_SHIFT || ts.cw_offset_mode == CW_OFFSET_LSB_SHIFT || ts.cw_offset_mode == CW_OFFSET_USB_SHIFT))
    {
        static  int16_t sidetone_mult = 0;

        if (new_mode == DEMOD_CW && ts.dmod_mode != DEMOD_CW)
        {
            // we come from a non-CW mode
            if (RadioManagement_UsesBothSidebands(ts.dmod_mode) == false)
            {
                sidetone_mult = RadioManagement_LSBActive(ts.dmod_mode) ? -1 : 1;
                // if we have a sideband mode
                // adjust dial frequency by side tone offset
                // if the sidetone frequency is not change, we return exactly to the frequency we have been before
                // this is important if we just cycle through the modes.
                df.tune_new += sidetone_mult * ts.cw_sidetone_freq;
            }
            else
            {
                sidetone_mult = 0;
            }
        }
        if (new_mode != DEMOD_CW && ts.dmod_mode == DEMOD_CW)
        {
             // we revert now our frequency change
             // we go to a non-CW mode
             // adjust dial frequency by former side tone offset
             df.tune_new -= sidetone_mult * ts.cw_sidetone_freq;
         }
    }
    AudioDriver_SetProcessingChain(new_mode, false);
    AudioManagement_SetSidetoneForDemodMode(new_mode,false);

    if (new_mode == DEMOD_SAM)
    {
        ts.tx_disable |= TX_DISABLE_RXMODE; // set  bit
    }
    else
    {
        ts.tx_disable &= ~TX_DISABLE_RXMODE; // clear bit
    }
    ts.dmod_mode = new_mode;

    if  (ads.af_disabled) { ads.af_disabled--; }
    if (ts.dsp.inhibit) { ts.dsp.inhibit--; }
    nr_params.first_time = 1; // re-initialize spectral noise reduction, when dmod_mode was changed

}

/**
 *  * Is the given frequency in the limits of a band?
 * @param bandInfo* ptr to band info for this band
 * @param freq the frequency to check
 */
bool RadioManagement_FreqIsInBand(const BandInfo* bandinfo, const uint32_t freq)
{
    assert(bandinfo != NULL);
    return (freq >= bandinfo->tune) && (freq <= (bandinfo->tune + bandinfo->size));
}

bool band_enabled[MAX_BAND_NUM]; // we store which band is to be used (or ignored)

/**
 * Is the given frequency in an enabled band?
 * @param freq the frequency to check
 * @returns true if in any of the currently enabled bands
 */
bool RadioManagement_FreqIsInEnabledBand ( uint32_t freq )
{
    bool retval = false;
    for ( int idx = 0; idx < MAX_BAND_NUM; idx++ )
    {
        if ( band_enabled[idx] )
        {
            retval = true;
            RadioManagement_FreqIsInBand( bandInfo[idx], freq);
            break; // we found the first enabled band following the current one
        }
    }
    return retval;
}

/**
 * Identify ham band for a given frequency
 * @param freq in Hz
 * @return the ham band info or generic band info if not a known ham band
 */
const BandInfo* RadioManagement_GetBand(uint32_t freq)
{
    static const BandInfo* band_scan_old = &bi_gen_all;

    const BandInfo*   band_scan = &bi_gen_all;
    // generic band, which we return if we can't find a match


    // first try the previously selected band, and see if it is an match
    if (RadioManagement_FreqIsInBand(band_scan_old, freq) == true)
    {
        band_scan = band_scan_old;
    }
    else
    {
        // search trough all bands, except the generic band (which is last)
        for(int band_idx = 0; band_idx < MAX_BANDS; band_idx++)
        {
            if(RadioManagement_FreqIsInBand(bandInfo[band_idx],freq))   // Is this frequency within this band?
            {
                band_scan = bandInfo[band_idx];
                break;  // yes - stop the scan
            }
        }
    }

    band_scan_old = band_scan; // remember last result

    return band_scan;       // return with the band
}

uint32_t RadioManagement_SSB_AutoSideBand(uint32_t freq) {
    uint32_t retval;

    if((ts.lsb_usb_auto_select == AUTO_LSB_USB_60M) && ((freq < USB_FREQ_THRESHOLD) && (RadioManagement_GetBand(freq)->band_mode != BAND_MODE_60)))       // are we <10 MHz and NOT on 60 meters?
    {
        retval = DEMOD_LSB;
    }
    else if((ts.lsb_usb_auto_select == AUTO_LSB_USB_ON) && (freq < USB_FREQ_THRESHOLD))      // are we <10 MHz (not in 60 meter mode)
    {
        retval = DEMOD_LSB;
    }
    else        // we must be > 10 MHz OR on 60 meters
    {
        retval = DEMOD_USB;
    }
    return retval;
}

/**
 * Call this to switch off transmit as soon as possible
 * Please note, this is an asynchronous request, there may be a delay until TX is switched off!
 */
// A key-up from a line on the radio (the mic's PTT or the paddle): on HF PA9 goes high with PB1
void RadioManagement_Request_TxOnLine()
{
    RadioManagement_Request_TxOn();
#ifdef PMR171_BOARD
    tx_by = ts.ptt_req ? TXSW_BY_LINE : TXSW_BY_OTHER;
#endif
}

// A key-up from CAT's PTT: the stock's PTT source 2 (0x08094ecc), so exp 1 bits 8-10 are not written
void RadioManagement_Request_TxOnCat()
{
    RadioManagement_Request_TxOn();
#ifdef PMR171_BOARD
    tx_by = ts.ptt_req ? TXSW_BY_CAT : TXSW_BY_OTHER;
#endif
}

// A key-up from the dit or dah paddle: no PTT source write, the last key-up's kept (vu-exp2; the stock's 0x08095174)
void RadioManagement_Request_TxOnPaddle()
{
    RadioManagement_Request_TxOn();
#ifdef PMR171_BOARD
    tx_by = ts.ptt_req ? TXSW_BY_PADDLE : TXSW_BY_OTHER;
#endif
}

// A key-up from VOX: the stock's PTT source 2 (0x0806bf82), as CAT's
void RadioManagement_Request_TxOnVox()
{
    RadioManagement_Request_TxOn();
#ifdef PMR171_BOARD
    tx_by = ts.ptt_req ? TXSW_BY_VOX : TXSW_BY_OTHER;
#endif
}

void RadioManagement_Request_TxOn()
{
#ifdef PMR171_BOARD
    tx_by = TXSW_BY_OTHER; // any other key-up: a link, an app
#endif
#ifdef PMR171_RX_ONLY
    if (__get_IPSR() == 0) // apps-review finding 2: MUSIC's route close writes the expander, never from an interrupt
    {
        (void)Pmr171Music_End(MU_END_TX); // MUSIC ends on any TX request, taken or not
    }
    Pmr171TxPolicy_RxOnlyRefuse(); // PTT, CAT, the link, CW keying: no TX request is taken
    Pmr171TxRefuse_Note(TXR_RX_ONLY);
#else
#ifdef PMR171_BOARD
    // apps-review finding 2: closing MUSIC or FM writes the expander on the soft I2C bus, which has no lock against
    // an interrupt (cw_gen.c's digi buffer asks TX from the I2S callback). From an interrupt the request is only
    // noted; SwitchTxRx, on the main loop, closes them (FmRefuse) before any TX switch write, as for every key-up.
    if (__get_IPSR() == 0 && RadioManagement_FmRefuse())
    {
        return; // PTT, CAT, the link, CW keying: refused while broadcast FM is open
    }
#endif
    ts.ptt_req = true;
#endif
}

/**
 * Call this to switch off transmit as soon as possible
 * Please note, this is an asynchronous request, there may be a delay until TX is switched off!
 */
void RadioManagement_Request_TxOff()
{

    // we have to do both here to handle a potential race condition if
    // the CAT code deasserts RTS before we actually switched to TX.
    ts.ptt_req = false;
    ts.tx_stop_req = true;
}

const int32_t ptt_debounce_time = 3; // n*10ms, delay for debouncing manually started TX (using the PTT button / input line)

#define PTT_BREAK_IDLE (-1)
void RadioManagement_HandlePttOnOff()
{
    static int64_t ptt_break_timer = PTT_BREAK_IDLE;
#ifdef PMR171_BOARD
    const int64_t ptt_clock = HAL_GetTick() / 10u; // 10 ms units, off SysTick, not the audio clock
#else
    const int64_t ptt_clock = ts.sysclock;
#endif

    // not when tuning, in this case we are TXing already anyway until tune is being stopped
    if(ts.tune == false)
    {
        // we are asked to start TX
        if(ts.ptt_req)
        {
            if(ts.txrx_mode == TRX_MODE_RX && (RadioManagement_IsTxDisabled() == false || ts.dmod_mode == DEMOD_CW || ts.cw_text_entry)) // FIXME cw_text_entry situation is not correctly processed
            {
#ifdef PMR171_RX_ONLY
                Pmr171TxPolicy_RxOnlyRefuse(); // never reached: RadioManagement_Request_TxOn refuses first
                ts.ptt_req = false;
#else
                RadioManagement_SwitchTxRx(TRX_MODE_TX,false);
#endif
            }
#ifdef PMR171_BOARD
            else if (ts.txrx_mode == TRX_MODE_RX) // TX disabled outside CW: dropped here, before the TX switch's check
            {
                Pmr171TxRefuse_Note(Pmr171TxPolicy_Check(df.tune_new, ts.dmod_mode) == TXP_REFUSED_TX_LOCK ? TXR_TX_LOCK : TXR_TX_DISABLED);
            }
#endif

            // if we have a ptt request, all stop requests are cancelled
            ts.tx_stop_req = false;
            // the ptt request has been processed
            ts.ptt_req = false;
        }
#if defined(PMR171_BOARD) && defined(PMR171_CAT)
        else if (CatDriver_CatPttActive() == false
                 && ((Pmr171Vox_Holding() == false && Pmr171Ft8_Holding() == false && Pmr171Aprs_Holding() == false) || ts.tx_stop_req == true)) // VOX and a keyed FT8/FT4 or APRS send hold TX as CAT does
#else
        else if (CatDriver_CatPttActive() == false)
#endif
        {
            // When CAT driver "pressed" PTT skip auto return to RX
        	if (ts.tx_stop_req == true && is_demod_psk() && Psk_Modulator_GetState() == PSK_MOD_ACTIVE)
        	{
        		Psk_Modulator_SetState(PSK_MOD_POSTAMBLE);
        		ts.tx_stop_req = false;
        	}
        	else if(!(ts.dmod_mode == DEMOD_CW || is_demod_rtty() || is_demod_psk() || ts.cw_text_entry) || ts.tx_stop_req == true)
            {
        	    // we get here either if there is an explicit request to stop transmission no matter which mode we are in
        	    // or if the mode relies on us to switch off after PTT has been released (we defines this by exclusion
        	    // of modes which control transmission state via paddles or keyboard)

        	    // If we are in TX
                if(ts.txrx_mode == TRX_MODE_TX)
                {
#ifdef PMR171_BOARD
                    // the stock's release: 3 ticks of our clock (10 ms each) after the release
                    if (pttpin_release(&ptt_break_timer, Board_PttDahLinePressed(), ptt_clock) || ts.tx_stop_req == true)
                    {
                        RadioManagement_SwitchTxRx(TRX_MODE_RX,false);
                        ptt_break_timer = PTT_BREAK_IDLE;
                    }
#else
                    // ... the PTT line is released ...
                    if(Board_PttDahLinePressed() == false)
                    {
                        // ... we start the break timer if not started already!
                        if (ptt_break_timer == PTT_BREAK_IDLE)
                        {
                            ptt_break_timer = ptt_clock + ptt_debounce_time;
                        }
                    }
                    else
                    {
                        // ... but if not released we stop the break timer
                        ptt_break_timer = PTT_BREAK_IDLE;
                    }

                    // ... if break time is over or we are forced to leave TX immediately ...
                    if((ptt_break_timer < ptt_clock && ptt_break_timer != PTT_BREAK_IDLE) || ts.tx_stop_req == true) {
                        // ... go back to RX and ...
                        RadioManagement_SwitchTxRx(TRX_MODE_RX,false);
                        // ... stop the timer
                        ptt_break_timer = PTT_BREAK_IDLE;
                    }
#endif
                }
                // if we are here a stop request has been processed completely
                ts.tx_stop_req = false;
            }
        }
    }
}

bool RadioManagement_IsApplicableDemodMode(uint32_t demod_mode)
{
    bool retval = false;
    switch(demod_mode)
    {
    case DEMOD_LSB:
    case DEMOD_USB:
        if((ts.lsb_usb_auto_select))       // is auto-select LSB/USB mode enabled AND mode-skip NOT enabled?
        {
            retval = RadioManagement_SSB_AutoSideBand(df.tune_new) == demod_mode;       // is this a voice mode, subject to "auto" LSB/USB select?
        }
        else
        {
            retval = true;
        }
        break;
    case DEMOD_AM:
        retval = (ts.demod_mode_disable & DEMOD_AM_DISABLE) == 0;      // is AM enabled?
        break;
    case DEMOD_DIGI:
        retval = (ts.demod_mode_disable & DEMOD_DIGI_DISABLE) == 0;      // is DIGI enabled?
        if((ts.lsb_usb_auto_select) && retval == true)       // is auto-select LSB/USB mode enabled AND mode-skip NOT enabled?
        {
            // TODO: this is only true for FreeDV, but since we have only FreeDV...
            ts.digi_lsb = RadioManagement_SSB_AutoSideBand(df.tune_new) == DEMOD_LSB;
            // is this a voice mode, subject to "auto" LSB/USB select?
        }
        break;
    case DEMOD_CW:
        retval = (ts.demod_mode_disable & DEMOD_CW_DISABLE) == 0;      // is CW enabled?
        break;
    case DEMOD_FM:
        // FIXME: ts.lsb_usb_auto_select acts as fm select here. Rename!
        retval = (ts.iq_freq_mode != FREQ_IQ_CONV_MODE_OFF) && (((ts.flags2 & FLAGS2_FM_MODE_ENABLE) != 0) || (ts.band->band_mode == BAND_MODE_10 && ts.lsb_usb_auto_select));   // is FM enabled?
        break;
    case DEMOD_SAM:
        retval =( ts.flags1 & FLAGS1_SAM_ENABLE) != 0;        // is SAM enabled?
        break;
#ifdef USE_TWO_CHANNEL_AUDIO
    case DEMOD_SSBSTEREO:
    case DEMOD_IQ:
    	if(!ts.stereo_enable)
    	{
    		retval = false;
    	}
    	else
    	{
    		retval = true;
    	}
    	break;
#endif
    default:
        retval = true;
    }
    return retval;
}

/**
 * @brief finds next related alternative modes for a given mode (e.g. for USB it returns  LSB)
 * @returns next mode OR same mode if none found.
 */
uint32_t RadioManagement_NextAlternativeDemodMode(uint32_t loc_mode)
{
    uint32_t retval = loc_mode;
    // default is to simply return the original mode
    switch(loc_mode)
    {
    case DEMOD_USB:
        retval = DEMOD_LSB;
        break;
    case DEMOD_LSB:
        retval = DEMOD_USB;
        break;
    case DEMOD_CW:
        // FIXME: get rid of ts.cw_lsb
        // better use it generally to indicate selected side band (also in SSB)
        ts.cw_lsb = !ts.cw_lsb;
        break;
    case DEMOD_AM:
        retval = DEMOD_SAM;
        break;
    case DEMOD_SAM:
        ads.sam_sideband ++;

        // stereo SAM is only switchable if you have stereo modes enabled
#ifdef USE_TWO_CHANNEL_AUDIO
        if (ts.stereo_enable == false && ads.sam_sideband == SAM_SIDEBAND_STEREO)
        {
            // skip if we have stereo disabled
            ads.sam_sideband ++;
        }
#endif
        if (ads.sam_sideband >= SAM_SIDEBAND_MAX)
        {
            ads.sam_sideband = SAM_SIDEBAND_BOTH;
            retval = DEMOD_AM;
        }
        break;
    case DEMOD_DIGI:
        ts.digi_lsb = !ts.digi_lsb;
        break;
    case DEMOD_FM:
        // toggle between narrow and wide fm
        RadioManagement_FmDevSet5khz( !RadioManagement_FmDevIs5khz() );
    }
    // if there is no explicit alternative mode
    // we return the original mode.
    return retval;
}

/**
 * @brief find the next "different" demodulation mode which is enabled.
 * @returns new mode, or current mode if no other mode is available
 */
uint32_t RadioManagement_NextNormalDemodMode(uint32_t loc_mode)
{
    uint32_t retval = loc_mode;
    // default is to simply return the original mode
    do {
        retval++;
        if (retval > DEMOD_MAX_MODE)
        {
            retval = 0;
            // wrap around;
        }
    }    while (RadioManagement_IsApplicableDemodMode(retval) == false && retval != loc_mode);
    // if we loop around to the initial mode, there is no other option than the original mode
    // so we return it, otherwise we provide the new mode.

    return retval;
}


bool RadioManagement_UsesBothSidebands(uint16_t dmod_mode)
{
    bool retval =
            (
                    (dmod_mode == DEMOD_AM)
                    ||(dmod_mode == DEMOD_SAM && (ads.sam_sideband == SAM_SIDEBAND_BOTH))
                    || (dmod_mode == DEMOD_FM)
            );


#ifdef USE_TWO_CHANNEL_AUDIO
    // if we support two channel audio, then both bands are used by some additional modes
    retval = retval ||
            (
                    (dmod_mode == DEMOD_SSBSTEREO)
                    || (dmod_mode == DEMOD_IQ)
                    || (dmod_mode == DEMOD_SAM && ads.sam_sideband == SAM_SIDEBAND_STEREO )
            );
#endif
    return retval;
}

bool RadioManagement_LSBActive(uint16_t dmod_mode)
{
    bool    is_lsb;

    switch(dmod_mode)        // determine if the receiver is set to LSB or USB or FM
    {
    case DEMOD_SAM:
        is_lsb = ads.sam_sideband == SAM_SIDEBAND_LSB;
        break;
    case DEMOD_LSB:
        is_lsb = true;      // it is LSB
        break;
    case DEMOD_CW:
        is_lsb = ts.cw_lsb; // is this USB RX mode?  (LSB of mode byte was zero)
        break;
    case DEMOD_DIGI:
        is_lsb = ts.digi_lsb;
        break;
    case DEMOD_USB:
    default:
        is_lsb = false;     // it is USB
        break;
    }

    return is_lsb;
}

bool RadioManagement_USBActive(uint16_t dmod_mode)
{
    return RadioManagement_UsesBothSidebands(dmod_mode) == false && RadioManagement_LSBActive(dmod_mode) == false;
}


static void RadioManagement_PowerFromADCValue(float inval, float sensor_null, float coupling_calc,volatile float* pwr_ptr, volatile float* dbm_ptr)
{
    float32_t pwr;
    const float32_t val = sensor_null + ((inval * SWR_ADC_VOLT_REFERENCE) / SWR_ADC_FULL_SCALE);
    // get nominal A/D reference voltage
    // divide by full-scale A/D count to yield actual input voltage from detector
    // offset result

    if(val <= LOW_POWER_CALC_THRESHOLD)     // is this low power as evidenced by low voltage from the sensor?
    {
        pwr = LOW_RF_PWR_COEFF_A + (LOW_RF_PWR_COEFF_B * val) + (LOW_RF_PWR_COEFF_C * (val * val) ) + (LOW_RF_PWR_COEFF_D * powf(val, 3));
    }
    else            // it is high power
    {
        pwr = HIGH_RF_PWR_COEFF_A + (HIGH_RF_PWR_COEFF_B * val) + (HIGH_RF_PWR_COEFF_C * (val * val));
    }
    // calculate forward and reverse RF power in watts (p = a + bx + cx^2) for high power (above 50-60

    if(pwr < 0)     // prevent negative power readings from emerging from the equations - particularly at zero output power
    {
        pwr = 0;
    }

    const float32_t dbm = (10 * (log10f(pwr))) + 30 + coupling_calc;
    *dbm_ptr = dbm;
    *pwr_ptr = pow10f(dbm/10)/1000;
}

/*
 * @brief Measures and calculates TX Power Output and SWR, has to be called regularly
 * @returns true if new values have been calculated
 */
#ifdef PMR171_BOARD
#include "pmr171_meters_glue.h"
#endif
bool RadioManagement_UpdatePowerAndVSWR()
{
#ifdef PMR171_BOARD
    (void)RadioManagement_PowerFromADCValue; // UHSDR's curve, for the other boards
    return Pmr171Meters_UpdatePowerAndVSWR(); // read only (pmr171_meters_glue.c)
#else

    uint16_t  val_p,val_s = 0;
    float sensor_null, coupling_calc;
    bool retval = false;

    // Collect samples
    if(swrm.p_curr < SWR_SAMPLES_CNT)
    {
        // Get next sample
        if(!(ts.flags1 & FLAGS1_SWAP_FWDREV_SENSE))       // is bit NOT set?  If this is so, do NOT swap FWD/REV inputs from power detectors
        {
            val_p = HAL_ADC_GetValue(&hadc2); // forward
            val_s = HAL_ADC_GetValue(&hadc3); // return
        }
        else        // FWD/REV bits should be swapped
        {
            val_p = HAL_ADC_GetValue(&hadc3); // forward
            val_s = HAL_ADC_GetValue(&hadc2); // return
        }

        // Add to accumulator to average A/D values
        swrm.fwd_calc += val_p;
        swrm.rev_calc += val_s;

        swrm.p_curr++;
    }
    else
    {
        // obtain and calculate power meter coupling coefficients
        coupling_calc = (swrm.coupling_calc[ts.coupling_band] - 100.0)/10.0;
        // offset to zero and rescale to 0.1 dB/unit


        sensor_null = (swrm.sensor_null - 100.0) / 1000 ;
        // get calibration factor
        // offset it so that 100 = 0
        // divide so that each step = 1 millivolt

        // Compute average values
        RadioManagement_PowerFromADCValue(swrm.fwd_calc / SWR_SAMPLES_CNT, sensor_null, coupling_calc,&swrm.fwd_pwr, &swrm.fwd_dbm);
        RadioManagement_PowerFromADCValue(swrm.rev_calc / SWR_SAMPLES_CNT, sensor_null, coupling_calc,&swrm.rev_pwr, &swrm.rev_dbm);

        // Reset accumulators and variables for power measurements
        swrm.p_curr   = 0;
        swrm.fwd_calc = 0;
        swrm.rev_calc = 0;
        // Calculate VSWR from power readings

        swrm.vswr = (1+sqrtf(swrm.rev_pwr/swrm.fwd_pwr))/(1-sqrtf(swrm.rev_pwr/swrm.fwd_pwr));

		// Perform VSWR protection iff threshold is > 1 AND enough forward power exists for a valid calculation
        if ( ts.vswr_protection_threshold > 1 && swrm.fwd_pwr >= SWR_MIN_CALC_POWER)
        {
            if ( swrm.vswr > ts.vswr_protection_threshold )
            {
                RadioManagement_DisablePaBias ( );
                swrm.high_vswr_detected = true;

                // change output power to "PA_LEVEL_0_5W" when VSWR protection is active
                RadioManagement_SetPowerLevel ( RadioManagement_GetBand ( df.tune_new), (power_level_t)RadioManagement_PowerLevelMin() );
            }
        }

        retval = true;
    }
    return retval;
#endif
}

/**
 * @brief Calculation and setting of RX Audio Codec gain for ADC of IQ signal and detects signal clipping, needs to be called regularly every 40ms.
 */
void RadioManagement_HandleRxIQSignalCodecGain()
{
    static  uint16_t    rfg_timer= 0;   // counter used for timing RFG control decay
    static  float       auto_rfg = 8;
    float   rfg_calc;
    float gcalc;

    // ************************
    // Update S-Meter and control the input gain of the codec to maximize A/D and receiver dynamic range
    // ************************
    //
    // Calculate attenuation of "RF Codec Gain" setting so that S-meter reading can be compensated.
    // for input RF attenuation setting
    //
    if(ts.rf_codec_gain == RF_CODEC_GAIN_AUTO)      // Is RF gain in "AUTO" mode?
    {
        rfg_calc = auto_rfg;
    }
    else                    // not in "AUTO" mode
    {
        rfg_calc = ts.rf_codec_gain;     // get copy of RF gain setting
        auto_rfg = rfg_calc;        // keep "auto" variable updated with manual setting when in manual mode
        rfg_timer = 0;
    }

    // rfg_calc = (auto_rfg + 1) * 2 + 13; --> 9 * 2 + 13 = 31 !
    rfg_calc += 1;  // offset to prevent zero
    rfg_calc *= 2;  // double the range of adjustment
    rfg_calc += 13; // offset, as bottom of range of A/D gain control is not useful (e.g. ADC saturates before RX hardware)
    if(rfg_calc >31)    // limit calc to hardware range
    {
        rfg_calc = 31;
    }

    Codec_IQInGainAdj(rfg_calc); // set the RX gain on the codec

    // Now calculate the RF gain setting
    gcalc = pow10(((rfg_calc * 1.5) - 34.5) / 10) ;

    // codec has 1.5 dB/step
    // offset codec setting by 34.5db (full gain = 12dB)
    // convert to power ratio

    ads.codec_gain_calc = sqrtf(gcalc);     // convert to voltage ratio - we now have current A/D (codec) gain setting

    // Now handle automatic A/D input gain control timing
    rfg_timer++;    // bump RFG timer

    if(rfg_timer > 10000)   // limit count of RFG timer
    {
        rfg_timer = 10000;
    }

    if(ads.adc_half_clip)       // did clipping almost occur?
    {
        if(rfg_timer >= AUTO_RFG_DECREASE_LOCKOUT)      // has enough time passed since the last gain decrease?
        {
            if(auto_rfg)        // yes - is this NOT zero?
            {
                auto_rfg -= 0.5;    // decrease gain one step, 1.5dB (it is multiplied by 2, above)
                rfg_timer = 0;  // reset the adjustment timer
            }
        }
    }
    else if(!ads.adc_quarter_clip)      // no clipping occurred
    {
        if(rfg_timer >= AUTO_RFG_INCREASE_TIMER)        // has it been long enough since the last increase?
        {
            auto_rfg += 0.5;    // increase gain by one step, 1.5dB (it is multiplied by 2, above)
            rfg_timer = 0;  // reset the timer to prevent this from executing too often
            if(auto_rfg > 8)    // limit it to 8
            {
                auto_rfg = 8;
            }
        }
    }

    ads.adc_half_clip = false;      // clear "half clip" indicator that tells us that we should decrease gain
    ads.adc_quarter_clip = false;   // clear indicator that, if not triggered, indicates that we can increase gain
}

const cw_mode_map_entry_t cw_mode_map[] =
{
        {CW_OFFSET_TX, CW_SB_USB},      // 0
        {CW_OFFSET_TX, CW_SB_LSB},      // 1
        {CW_OFFSET_TX, CW_SB_AUTO},     // 2
        {CW_OFFSET_RX, CW_SB_USB},      // 3
        {CW_OFFSET_RX, CW_SB_LSB},      // 4
        {CW_OFFSET_RX, CW_SB_AUTO},     // 5
        {CW_OFFSET_SHIFT, CW_SB_USB},   // 6
        {CW_OFFSET_SHIFT, CW_SB_LSB},   // 7
        {CW_OFFSET_SHIFT, CW_SB_AUTO},  // 8
};


const cw_mode_map_entry_t* RadioManagement_CWConfigValueToModeEntry(uint8_t cw_offset_mode)
{
    const cw_mode_map_entry_t* retval = &cw_mode_map[0];

    if (cw_offset_mode < CW_OFFSET_NUM)
    {
        retval = &cw_mode_map[cw_offset_mode];
    }
    return  retval;
}

uint8_t RadioManagement_CWModeEntryToConfigValue(const cw_mode_map_entry_t* mode_entry)
{
    uint8_t retval = CW_OFFSET_MODE_DEFAULT;

    for (uint8_t cw_offset_mode = 0; cw_offset_mode < CW_OFFSET_NUM; cw_offset_mode++)
    {
        if (cw_mode_map[cw_offset_mode].dial_mode == mode_entry->dial_mode
                && cw_mode_map[cw_offset_mode].sideband_mode == mode_entry->sideband_mode
        )
        {
            retval = cw_offset_mode;
            break;
        }
    }
    return  retval;
}

void RadioManagement_ToggleVfoAB()
{
    uint8_t vfo_new,vfo_active;

    if(is_vfo_b())          // LSB on VFO mode byte set?
    {
        vfo_new = VFO_A;
        vfo_active = VFO_B;
        ts.vfo_mem_mode &= ~VFO_MEM_MODE_VFO_B; // yes, it's now VFO-B mode, so clear it, setting it to VFO A mode
    }
    else                            // LSB on VFO mode byte NOT set?
    {
        ts.vfo_mem_mode |= VFO_MEM_MODE_VFO_B;          // yes, it's now in VFO-A mode, so set it, setting it to VFO B mode
        vfo_new = VFO_B;
        vfo_active = VFO_A;
    }
    vfo[vfo_active].band[ts.band->band_mode].dial_value = df.tune_old; //band_dial_value[ts.band];     // save "VFO B" settings
    vfo[vfo_active].band[ts.band->band_mode].decod_mode = ts.dmod_mode;    //band_decod_mode[ts.band];
    vfo[vfo_active].band[ts.band->band_mode].digital_mode = ts.digital_mode;

    df.tune_new = vfo[vfo_new].band[ts.band->band_mode].dial_value;

    bool digitalModeDiffers = ts.digital_mode != vfo[vfo_new].band[ts.band->band_mode].digital_mode;
    bool newIsDigitalMode = vfo[vfo_new].band[ts.band->band_mode].decod_mode == DEMOD_DIGI;
    ts.digital_mode = vfo[vfo_new].band[ts.band->band_mode].digital_mode;

    if(ts.dmod_mode != vfo[vfo_new].band[ts.band->band_mode].decod_mode || (newIsDigitalMode &&  digitalModeDiffers) )
    {
        RadioManagement_SetDemodMode(vfo[vfo_new].band[ts.band->band_mode].decod_mode);
    }
    nr_params.first_time = 1; // restart in case of VFO-Toggle
}

/**
 * @returns true == fm deviation 5khz, false == fm deviation = 2.5khz
 */
bool RadioManagement_FmDevIs5khz()
{
    return (ts.flags2 & FLAGS2_FM_MODE_DEVIATION_5KHZ) != 0;
}

/**
 * @param is5khz true == fm deviation 5khz, false == fm deviation = 2.5khz
 */
void RadioManagement_FmDevSet5khz(bool is5khz)
{
    if (is5khz)
    {
        ts.flags2 |= FLAGS2_FM_MODE_DEVIATION_5KHZ;
    }
    else
    {
        ts.flags2 &= ~FLAGS2_FM_MODE_DEVIATION_5KHZ;
    }
}

bool RadioManagement_TxPermitted()
{
    return ts.dmod_mode != DEMOD_SAM && RadioManagement_IsTxDisabled();
}

bool RadioManagement_Transverter_IsEnabled()
{
    return (ts.xverter_mode & 0xf) > 0;
    }

uint64_t RadioManagement_Transverter_GetFreq(const uint32_t dial_freq, const uint8_t trx_mode)
{
    uint32_t xverter_offset = (ts.xverter_offset_tx != 0 && trx_mode == TRX_MODE_TX) ? ts.xverter_offset_tx : ts.xverter_offset;

    uint64_t offset_multiplier = xverter_offset>XVERTER_OFFSET_MAX_HZ? 1000 : 1;
    uint64_t offset_offset = xverter_offset - (xverter_offset>XVERTER_OFFSET_MAX_HZ ? ((XVERTER_OFFSET_MAX_HZ)-XVERTER_OFFSET_MAX_HZ/1000)  : 0);

    return dial_freq * ts.xverter_mode + offset_offset * offset_multiplier;
}
