/* SPDX-License-Identifier: GPL-3.0-or-later
 * UHSDR's colour names and its system information texts, moved out of ui_menu.c (menu-out) so the
 * PMR-171 image keeps them without UHSDR's menu: the spectrum and the old driver map colours, the
 * Settings page's System rows and the About app read the texts. */
#include <src/uhsdr_version.h>
#include "uhsdr_board.h"
#ifdef PMR171_BOARD
#include "pmr171_version.h"
#endif
#include "ui_menu.h"
#include "ui_menu_internal.h"
#include "ui_configuration.h"
#include "config_storage.h"
#include "serial_eeprom.h"
#include "ui_spectrum.h"
#include "rtc.h"
#include "uhsdr_hmc1023.h"

#include <stdio.h>
#include <stdlib.h>

#include "arm_math.h"
#include "math.h"
#include "codec.h"
#include "radio_management.h"
#include "soft_tcxo.h"
#include "cw_decoder.h"

#include "osc_si5351a.h"
#include "osc_si570.h"

#include "audio_nr.h"
#include "audio_agc.h"

#include "fm_subaudible_tone_table.h"
#include "tx_processor.h"
#ifdef PMR171_BOARD
#include "pmr171_menu_glue.h"
#include "pmr171_cwtext_glue.h"
#include "pmr171_koch_glue.h"
#include "pmr171_lmsnr.h"
#include "dspctl.h"
#include "pmr171_notch.h"
#include "pmr171_afx.h"
#include "pmr171_nb.h"
#if defined(PMR171_BOARD) && defined(PMR171_CAT)
#include "pmr171_bt_glue.h"
#include "pmr171_lights_glue.h"
#include "pmr171_vox_glue.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_olivia_glue.h"
#include "pmr171_aprs_glue.h"
#include "pmr171_crypt_glue.h"
#include "pmr171_hop_glue.h"
#include "uiapps.h"
#include "pmr171_uiapps_glue.h"
#include "pmr171_fdv.h"
#include "pmr171_dec_glue.h"
#include "pmr171_gps_glue.h"
#include "vox.h"
#include "bandpull.h"
#endif   /* the open protocol reads values through the step helpers */
#endif
#include "ui_lcd_hy28.h" // for colors!

#include "uhsdr_hw_i2c.h"
#include "uhsdr_rtc.h"

// Codec control
#include "codec.h"
#include "softdds.h"

#include "audio_driver.h"
#include "audio_filter.h"
#include "audio_management.h"
#include "ui_driver.h"
#include "cat_driver.h"

// CW generation
#include "cw_gen.h"
#ifdef PMR171_BOARD
#include "pmr171_txpolicy_glue.h"
#ifdef PMR171_CAT
#include "pmr171_chan_glue.h"
#if defined(PMR171_CAT) && defined(PMR171_BOARD)
#include "pmr171_chanui_glue.h"
#endif
#endif
#include "pmr171_txprotect_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_tuner_glue.h"
#include "pmr171_sat_glue.h"
#include "pmr171_fm_glue.h"
#include "pmr171_usb_glue.h"
#include "pmr171_uart_glue.h"
#include "pmr171_expander_glue.h"
#endif

const ColorNameValue MchfColor_Id2ValueName[SPEC_MAX_COLOUR] =
{
        { White,    "Whit"},
        { Grey,     "Grey"},
        { Blue,     "Blue"},
        { Red,      "Red1"},
        { Red2,     "Red2"},
        { Red3,     "Red3"},
        { Magenta,  "Mgnt"},
        { Green,    "Gren"},
        { Cyan,     "Cyan"},
        { Yellow,   "Yelw"},
        { Orange,   "Oran"},
        { Cream,    "Crea"},
        { Black,    "Blck"},
        { Grey1,    "Gry1"},
        { Grey2,    "Gry2"},
        { Grey3,    "Gry3"},
        { Grey4,    "Gry4"},
        { Grey5,    "Gry5"},
        { Grey6,    "Gry6"},
};



void __attribute__ ((noinline)) UiMenu_MapColors(uint32_t color ,char* options,volatile uint32_t* clr_ptr)
{
    const ColorNameValue* cnv;
    if (color < SPEC_MAX_COLOUR)
    {
        cnv = &MchfColor_Id2ValueName[color];
    }
    else
    {
     cnv = &MchfColor_Id2ValueName[SPEC_GREY];
    }
    if (options != NULL)
    {
        strcpy(options,cnv->name);
    }
    *clr_ptr = cnv->value;
}
void __attribute__ ((noinline)) UiDriverMenuMapStrings(char* output, uint32_t value ,const uint32_t string_max, const char** strings)
{
    strcpy(output,(value <= string_max)?strings[value]:"UNDEFINED");
}

/**
 * @returns: information for requested item as string. Do not write to this string.
 */
const char* UiMenu_GetSystemInfo(uint32_t* m_clr_ptr, int info_item)
{
    static char out[48];
    const char* outs = NULL;
    *m_clr_ptr = White;

    out[0] = 0;

    switch (info_item)
    {
    case INFO_DISPLAY:
    {
        outs = UiLcdHy28_DisplayInfoGet(ts.display->display_type)->name;
        break;
    }
    case INFO_DISPLAY_CTRL:
    {
        // const char* disp_com = ts.display_type==3?"parallel":"SPI";
        // snprintf(out,32,"ILI%04x %s",ts.DeviceCode,disp_com);
    	if(ts.display->DeviceCode==0x8875)
    	{
    		snprintf(out,32,"RA%04x",ts.display->DeviceCode);
    	}
    	else
    	{
    		snprintf(out,32,"ILI%04x",ts.display->DeviceCode);
    	}
        break;
    }
#ifdef USE_OSC_SI570
    case INFO_SI570:
    {
        if (osc->type == OSC_SI570) {
            float suf = Si570_GetStartupFrequency();
            int vorkomma = (int)(suf);
            int nachkomma = (int) roundf((suf-vorkomma)*10000);
            snprintf(out,32,"%xh / %u.%04u MHz",(Si570_GetI2CAddress() >> 1),vorkomma,nachkomma);
        }
        else
        {
            outs = "Not applicable";
            if (osc == NULL)
            {
            	*m_clr_ptr = Red;
            }
        }
    }
    break;
#endif
    case INFO_OSC_NAME:
    {
        if (osc->isPresent) {
        	outs = osc->name;
        }
        else
        {
            outs = "Not present";
            *m_clr_ptr = Red;
        }
    }
    break;
    case INFO_TP:
        outs = (ts.tp->present == 0)?"n/a":"XPT2046";
        break;
    case INFO_RFBOARD:
        switch(ts.rf_board)
        {
        case FOUND_RF_BOARD_OVI40:
            outs = "OVI40 RF Board";
            break;
        default:
            outs = "mcHF RF Board";
            break;
        }
        break;
    case INFO_FLASH:
            snprintf(out,32,"%d",(STM32_GetFlashSize()));
            break;
    case INFO_CPU:
            snprintf(out,32,"%3lx:%04lxh",HAL_GetDEVID(),HAL_GetREVID());
            break;
    case INFO_RAM:
            snprintf(out,32,"%d",(ts.ramsize));
            break;
    case INFO_EEPROM:
    {
        const char* label = "";
        switch(ts.configstore_in_use)
         {
         case CONFIGSTORE_IN_USE_I2C:
             label = " [used]";
             *m_clr_ptr = Green;
             break; // in use & ok
         case CONFIGSTORE_IN_USE_ERROR: // not ok
             label = " [error]";
             *m_clr_ptr = Red;
             break;
		 default:
            label = " [not used]";
            if (ts.ser_eeprom_type >= SERIAL_EEPROM_DESC_REAL &&
                    SerialEEPROM_eepromTypeDescs[ts.ser_eeprom_type].size < SERIAL_EEPROM_MIN_USEABLE_SIZE)
            {
                label = " [too small]";
            }

             *m_clr_ptr = Red;
         }

        const char* i2c_size_unit = "K";
        uint i2c_size = 0;

        if(ts.ser_eeprom_type < SERIAL_EEPROM_DESC_NUM)
        {
            i2c_size = SerialEEPROM_eepromTypeDescs[ts.ser_eeprom_type].size / 1024;
        }

        // in case we have no or very small eeprom (less than 1K)
        if (i2c_size == 0)
        {
            i2c_size = SerialEEPROM_eepromTypeDescs[ts.ser_eeprom_type].size;
            i2c_size_unit = "B";
        }
        snprintf(out,48,"%s/%u%s%s",SerialEEPROM_eepromTypeDescs[ts.ser_eeprom_type].name, i2c_size, i2c_size_unit, label);
    }
    break;
    case INFO_BL_VERSION:
    {
        outs = Board_BootloaderVersion();
    }
    break;
    case INFO_FW_VERSION:
    {
#ifdef PMR171_BOARD
        snprintf(out,32, "%s", Pmr171_FirmwareName());   /* our release name only; UHSDR's version is the Based on row */
#else
  		#ifdef OFFICIAL_BUILD
  		  #ifdef IS_SMALL_BUILD
      		snprintf(out,32, "S%s", UHSDR_VERSION+4);
		  #else
      		snprintf(out,32, "D%s", UHSDR_VERSION+4);
		  #endif
		#else
			snprintf(out,32, "%s", UHSDR_VERSION+4);
    	#endif
#endif
    }
    break;
    case INFO_BUILD:
    {
        snprintf(out,32, "%s", UHSDR_BUILD_DAT+4);
    }
    break;
    case INFO_RTC:
    {
        snprintf(out,32, "%s", ts.rtc_present?"Yes":"N/A");
    }
    break;
    case INFO_VBAT:
    {
        snprintf(out,32, "%s", ts.vbat_present?"Yes":"N/A");
    }
    break;
    case INFO_CODEC:
    {
#ifdef PMR171_BOARD
        int n = snprintf(out,32, "%s %lu NAK", ts.codec_present?"Yes":"N/A", (unsigned long)pmr171_codec.nacks);
        if (pmr171_i2c_stalls != 0 && n >= 0 && n < 32)
        {
            n += snprintf(out + n, 32 - n, " %lu stall", (unsigned long)pmr171_i2c_stalls);
        }
        if (pmr171_codec_restarts_lost != 0 && n >= 0 && n < 32)
        {
            snprintf(out + n, 32 - n, " %lu lost", (unsigned long)pmr171_codec_restarts_lost);
        }
#else
        snprintf(out,32, "%s", ts.codec_present?"Yes":"N/A");
#endif
    }
    break;
    case INFO_CODEC_TWINPEAKS:
    {
        if (ts.iq_auto_correction == 1)
        {
            switch (ts.twinpeaks_tested)
            {
            case TWINPEAKS_UNCORRECTABLE:
                outs = "Failed";
                break;
            case TWINPEAKS_DONE:
                outs = "Done";
                break;
            default:
                outs = "Not done";
            }
        }
        else
        {
            outs = "Deactivated"; // IQ correction is off, Twinpeaks auto correction cannot be done.
        }
    }
    break;
    case INFO_LICENCE:
    {
#ifdef PMR171_BOARD
        snprintf(out,32, "GPLv3, no warranty");   /* the text: COPYING in the source archive (the row's help) */
#else
        snprintf(out,32, "%s", UHSDR_LICENCE);
#endif
    }
    break;
#ifdef PMR171_BOARD
    case INFO_PMR171_BASED:
    {
        snprintf(out,32, "UHSDR %s", UHSDR_VERSION+4);
    }
    break;
#endif

#if defined(PMR171_BOARD) && defined(PMR171_CAT)
    case INFO_PMR171_BT_FAMILY:     // btmod's family byte (enum bt_family), not stored
    {
        static const char *const fam[] = { "Probing", "A", "B", "Moved", "None" };
        const uint8_t f = Pmr171Bt_Family();
        snprintf(out,32, "%s", f < sizeof fam / sizeof fam[0] ? fam[f] : "?");
    }
    break;
#endif
#ifdef TRX_HW_LIC
    case INFO_HWLICENCE:
    {
        snprintf(out,32, "%s", TRX_HW_LIC);
    }
    break;
#endif
    default:
        outs = "NO INFO";
    }
    if (outs == NULL) {
        outs = out;
    }
    return outs;
}
