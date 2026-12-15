#
# Author: Harald Baumgart DL4SAI
# everybody may  copy, use or modify this file
# there is no guarantee for anything by the author
#
# HB 20.8.2015
#
# Rev. 09/08/2015 corrected by Andreas Richter DF8OE 
# Rev. 2016-04-06 cleanup - Stephan HB9ocq
# Rev. 06/12/2016 possibility of choosing individual toolchain - Andreas Richter DF8OE
# Rev. 2017-01-06 HB9ocq - added versioning of build: extracted from source, propagated to env.vars
# Rev. 20/11/2018 RV9YW (m-chichikalov) - fixed limitation of parameter length on cmd.exe windows by passing all obj. as one file to linker

#  -*- makefile -*-
# if you want to build in a different directory than this one
# go to the directory, figure out the path from the new diretory you are in to this one and call make like this
# make -f replace_with_pfad_to_makefile/Makefile ROOTLOC=replace_with_pfad_to_makefile desired_maketarget
# for example to build the bootloader in the build-bl folder inside this directory
# make -f ../Makefile ROOTLOC=".." bootloader 

# to invoke asserts into the build use make with DEBUG=1; -> make -f "../Makefile" ROOTLOC=".." DEBUG=1 all

# you can set the MCU you want to build for here or via environment variable (F4 or F4-512KB or F7 or H7)
ifndef BUILDFOR
  BUILDFOR=F4
endif

# default value for building the mcHF UI board.
ifndef CONFIGFLAGS
  CONFIGFLAGS=-DUI_BRD_MCHF -DRF_BRD_MCHF
endif

# We have to use "override" since we pass some of these things from
# the commandline but then change / append to it
# see https://www.gnu.org/software/make/manual/html_node/Override-Directive.html#Override-Directive
# BUILDFOR, CONFIGFLAGS are affected by this


# F4-512KB results in "small build for F4"
ifeq ($(BUILDFOR),F4-512KB)
  FW_LINKERFILE_F4=arm-gcc-link_f4_flash512k.ld
  override BUILDFOR=F4
  override CONFIGFLAGS +=-DIS_SMALL_BUILD
else
  FW_LINKERFILE_F4=arm-gcc-link_f4_flash1024k.ld
endif

ifdef DEBUG
  override CONFIGFLAGS += -DDEBUG -DUSE_FULL_ASSERT -DTRACE
else
  override CONFIGFLAGS += -DNDEBUG
endif

ifeq ($(BUILDFOR),F7)
  TRX_NAME="OVI40 F7"
endif
ifeq ($(BUILDFOR),H7)
  TRX_NAME="OVI40 H7"
endif

ROOTLOC=.
vpath %.c $(ROOTLOC)
vpath %.cpp $(ROOTLOC)
vpath %.S $(ROOTLOC)

# you can set these environment to your individual values here or via environment variables
# TRX_ID maximum lenght is 5 characters!!
ifndef TRX_ID
  TRX_ID=mchf
endif
ifeq ($(TRX_NAME),mcHF)
  TRX_NAME='mcHF QRP'
endif
ifndef TRX_NAME
  TRX_NAME='mcHF QRP'
endif

# If you want to hold different toolchains on Linux in /opt you can get them from
# https://launchpad.net/gcc-arm-embedded . Copy unpacked files as 'root' to /opt .
# If you want to use other toolchain than system-wide  installed proceed as following:
# Type on a terminal
# OPT_GCC_ARM=/opt/folder-of-your-toolchain
# export OPT_GCC_ARM
# Now 'make all' uses choosen toolchain instead of system wide installed.
# If yu want to switch back to system wide type
# OPT_GCC_ARM=

ifdef OPT_GCC_ARM
  PREFIX = $(OPT_GCC_ARM)/bin/
else
  PREFIX = 
endif

# Under MacOS we have to use gsed instead of sed
# This mechanism can be used also for other flavours
OS := $(shell uname)
SED = sed
ifeq ($(OS),Darwin)
  SED = gsed
endif

COMPILEFLAGS := -D_GNU_SOURCE -DTRX_ID=\"$(TRX_ID)\" -DTRX_NAME=\"$(TRX_NAME)\" $(CONFIGFLAGS) -DUSE_HAL_DRIVER\
	-DFDV_ARM_MATH -DFREEDV_MODE_EN_DEFAULT=0 -DFREEDV_MODE_1600_EN=1 -DCODEC2_MODE_EN_DEFAULT=0 -DCODEC2_MODE_1300_EN=1\
	-ffunction-sections -fdata-sections -flto -Wall -Wuninitialized -Wextra -Wno-unused-parameter -Wno-unused-function -Wno-sign-compare -g3

# identifying of "official builds by DF8OE"
ifneq (,$(wildcard ../DF8OE))
  COMPILEFLAGS += -DOFFICIAL_BUILD=\"1\"
endif

# compilation options
# the fork commit the PMR-171 start-up view shows
PMR171_FORK_COMMIT := $(shell git rev-parse --short=8 HEAD 2>/dev/null)
COMPILEFLAGS += -DPMR171_FORK_COMMIT=\"$(PMR171_FORK_COMMIT)\"

MACHFLAGS_F4 := -mcpu=cortex-m4 -mfloat-abi=hard -mfpu=fpv4-sp-d16 -mthumb -DARM_MATH_CM4 -DCORTEX_M4 -DSTM32F407xx -D__FPU_PRESENT=1U
MACHFLAGS_F7 := -mcpu=cortex-m7 -mfloat-abi=hard -mfpu=fpv5-d16    -mthumb -DARM_MATH_CM7 -DCORTEX_M7 -DSTM32F767xx -D__FPU_PRESENT=1
MACHFLAGS_H7 := -mcpu=cortex-m7 -mfloat-abi=hard -mfpu=fpv5-d16    -mthumb -DARM_MATH_CM7 -DCORTEX_M7 -DSTM32H743xx -D__FPU_PRESENT=1

BASECFLAGS_F4  = $(MACHFLAGS_F4)  $(COMPILEFLAGS) $(EXTRACFLAGS)
BASECFLAGS_F7  = $(MACHFLAGS_F7)  $(COMPILEFLAGS) $(EXTRACFLAGS) -DFREEDV_MODE_700D_EN=1 -DCODEC2_MODE_700C_EN=1
BASECFLAGS_H7  = $(MACHFLAGS_H7)  $(COMPILEFLAGS) $(EXTRACFLAGS) -DFREEDV_MODE_700D_EN=1 -DCODEC2_MODE_700C_EN=1

LINKERLOC=$(ROOTLOC)/linker

LDFLAGS_BASE = -L$(LINKERLOC) -flto -g3 $(CFLAGS) $(CXXFLAGS)
LDFLAGS_F4 = $(LDFLAGS_BASE) $(MACHFLAGS_F4)
LDFLAGS_F7 = $(LDFLAGS_BASE) $(MACHFLAGS_F7) 
LDFLAGS_H7 = $(LDFLAGS_BASE) $(MACHFLAGS_H7) 

LIBS :=--specs=nosys.specs --specs=nano.specs

# ------------- nothing to change below this line ---------------------- 

# propagate version info from source to environment variables
PROJECT_VERSION_FILE := $(ROOTLOC)/src/uhsdr_version.h

ifdef MSYSTEM
$(eval  $(shell $(SED) -n -e \'s/\"//g\' -e '/[^-]UHSDR_VER_MAJOR/{s!\#define\s*!!;   s!\s\s*!=!p}' $(PROJECT_VERSION_FILE) ))
$(eval  $(shell $(SED) -n -e \'s/\"//g\' -e '/[^.]UHSDR_VER_MINOR/{s!\#define\s*!!;   s!\s\s*!=!p}' $(PROJECT_VERSION_FILE) ))
$(eval  $(shell $(SED) -n -e \'s/\"//g\' -e '/[^.]UHSDR_VER_RELEASE/{s!\#define\s*!!; s!\s\s*!=!p}' $(PROJECT_VERSION_FILE) ))
else
$(eval  $(shell $(SED) -n -e 's/"//g' -e '/UHSDR_VER_MAJOR/{s!#define\s*!!;   s!\s\s*!=!p}' $(PROJECT_VERSION_FILE) ))
$(eval  $(shell $(SED) -n -e 's/"//g' -e '/UHSDR_VER_MINOR/{s!#define\s*!!;   s!\s\s*!=!p}' $(PROJECT_VERSION_FILE) ))
$(eval  $(shell $(SED) -n -e 's/"//g' -e '/UHSDR_VER_RELEASE/{s!#define\s*!!; s!\s\s*!=!p}' $(PROJECT_VERSION_FILE) ))
endif

UHSDR_VER_TAINT := $(shell  git status . | grep --quiet 'working directory clean' && echo "" || echo "+")

BOOTLOADER=bl-$(TRX_ID)
FIRMWARE=fw-$(TRX_ID)

# Every subdirectory with header files must be mentioned here
include $(ROOTLOC)/include.mak

# every source-file has to be mentioned here 
include $(ROOTLOC)/files.mak

include $(ROOTLOC)/bootloader.mak

ifeq ($(BUILDFOR),F4)

$(BOOTLOADER).elf : CFLAGS = ${BASECFLAGS_F4} -Os -DBOOTLOADER_BUILD
$(FIRMWARE).elf : CFLAGS = ${BASECFLAGS_F4} -O2
$(BOOTLOADER).elf : LDFLAGS = ${LDFLAGS_F4} -T$(LINKERLOC)/arm-gcc-link-bootloader_f4.ld
$(FIRMWARE).elf : LDFLAGS = ${LDFLAGS_F4} -T$(LINKERLOC)/$(FW_LINKERFILE_F4)

	# Every subdirectory with header files must be mentioned here
	include $(ROOTLOC)/f4-include.mak

	# every source-file has to be mentioned here 
	include $(ROOTLOC)/f4-files.mak

	include $(ROOTLOC)/f4-bootloader.mak

endif
ifeq ($(BUILDFOR),F7)

$(BOOTLOADER).elf: CFLAGS = ${BASECFLAGS_F7} -Os -DBOOTLOADER_BUILD
$(FIRMWARE).elf : CFLAGS = ${BASECFLAGS_F7} -O2
$(BOOTLOADER).elf : LDFLAGS = ${LDFLAGS_F7} -T$(LINKERLOC)/arm-gcc-link-bootloader_f7.ld
$(FIRMWARE).elf : LDFLAGS = ${LDFLAGS_F7} -T$(LINKERLOC)/arm-gcc-link_f7.ld

	# Every subdirectory with header files must be mentioned here
	include $(ROOTLOC)/f7-include.mak

	# every source-file has to be mentioned here 
	include $(ROOTLOC)/f7-files.mak

	include $(ROOTLOC)/f7-bootloader.mak

endif
ifeq ($(BUILDFOR),H7)

$(BOOTLOADER).elf: CFLAGS = ${BASECFLAGS_H7} -Os -DBOOTLOADER_BUILD
$(FIRMWARE).elf : CFLAGS = ${BASECFLAGS_H7} -O2
$(BOOTLOADER).elf : LDFLAGS = ${LDFLAGS_H7} -T$(LINKERLOC)/arm-gcc-link-bootloader_h7.ld
$(FIRMWARE).elf : LDFLAGS = ${LDFLAGS_H7} -T$(LINKERLOC)/arm-gcc-link_h7.ld

	# Every subdirectory with header files must be mentioned here
	include $(ROOTLOC)/h7-include.mak

	# every source-file has to be mentioned here 
	include $(ROOTLOC)/h7-files.mak

	include $(ROOTLOC)/h7-bootloader.mak

endif

INC_DIRS = $(foreach d, $(SUBDIRS) $(HAL_SUBDIRS), -I$(ROOTLOC)/$d)

# the noise blanker (UHSDR's LPC one) with its pulse count: every board, as audio_nr.c calls it
SRC += drivers/pmr171/pmr171_nb.c
# menu-out: UHSDR's menu is out of the PMR-171 image; every setting is a row of the Settings table
ifneq (,$(findstring -DPMR171_BOARD,$(CONFIGFLAGS)))
  SRC := $(filter-out drivers/ui/menu/ui_menu.c drivers/ui/menu/ui_menu_internal.c drivers/ui/menu/ui_menu_structure.c,$(SRC))
  # osc-own: drivers/pmr171/pmr171_osc_glue.c drives the Si5351 in its place (tools/legacy-symbols.txt H5)
  SRC := $(filter-out drivers/ui/oscillator/osc_si5351a.c,$(SRC))
endif

# PMR-171 CAT protocol (CONFIGFLAGS += -DPMR171_CAT): replaces the FT-817
# emulation with the PMR-171 CAT and channel modules, compiled in place from
# the pmr171-open-source repository (PMR171_FW), never copied.
ifneq (,$(findstring -DPMR171_CAT,$(CONFIGFLAGS)))
  PMR171_FW ?= ../../firmware
  SRC := $(filter-out drivers/cat/cat_driver.c,$(SRC)) \
	drivers/pmr171/pmr171_cat_glue.c \
	drivers/pmr171/pmr171_ft817.c \
	$(PMR171_FW)/cat/cat_proto.c \
	$(PMR171_FW)/cat/cat_dispatch.c \
	$(PMR171_FW)/cat/cat_status.c \
	$(PMR171_FW)/cat/cat_ports.c \
	$(PMR171_FW)/spidma/spidma.c \
	$(PMR171_FW)/dspctl/dspctl.c \
	$(PMR171_FW)/rxpanel/rxpanel.c \
	$(PMR171_FW)/rxpanel/cwpanel.c \
	$(PMR171_FW)/channel/channel_manager.c
  INC_DIRS += -I$(ROOTLOC)/drivers/pmr171 -I$(PMR171_FW)/cwprac -I$(PMR171_FW)/cat -I$(PMR171_FW)/rxpanel -I$(PMR171_FW)/dspctl -I$(PMR171_FW)/spidma -I$(PMR171_FW)/channel -I$(PMR171_FW)/power
  ifneq (,$(findstring -DPMR171_BOARD,$(CONFIGFLAGS)))
    SRC += drivers/pmr171/pmr171_uart_glue.c   # CAT on the RS-232 jack, UART7
    SRC += drivers/pmr171/pmr171_bt_glue.c $(PMR171_FW)/btmod/btmod.c   # the Bluetooth module, USART1
    SRC += drivers/pmr171/pmr171_gps_glue.c $(PMR171_FW)/gps/gps.c   # the GPS module, USART2 RX and UART4 TX
    INC_DIRS += -I$(PMR171_FW)/gps
    SRC += drivers/pmr171/pmr171_compass_glue.c $(PMR171_FW)/compass/compass.c   # the compass module, soft I2C
    INC_DIRS += -I$(PMR171_FW)/compass -I$(PMR171_FW)/include   # include: bank2.h, BANK2_CODE
    INC_DIRS += -I$(PMR171_FW)/btmod
    SRC += drivers/pmr171/pmr171_menu_glue.c $(PMR171_FW)/menuwalk/menuwalk.c   # the menu over the open protocol
    SRC += drivers/pmr171/pmr171_hop_glue.c   # receive hopping, the Hop rows (hop-glue)
    SRC += drivers/pmr171/pmr171_crypt_glue.c $(PMR171_FW)/keyslot/keyslot.c $(PMR171_FW)/keyslot/keymsg.c $(PMR171_FW)/crypt/crypt.c $(PMR171_FW)/third_party/monocypher/src/monocypher.c $(PMR171_FW)/third_party/monocypher/src/optional/monocypher-ed25519.c   # the key slots, KEY_* (crypt cap bit 19), over Monocypher
    INC_DIRS += -I$(PMR171_FW)/keyslot -I$(PMR171_FW)/crypt -I$(PMR171_FW)/third_party/monocypher/src -I$(PMR171_FW)/third_party/monocypher/src/optional
    SRC += $(PMR171_FW)/cryptdata/cryptdata.c $(PMR171_FW)/cryptlink/cryptlink.c $(PMR171_FW)/rng/rng.c $(PMR171_FW)/hop/hop.c $(PMR171_FW)/hop/hopsync.c $(PMR171_FW)/hop/hoprun.c   # sealed data on the packet paths (crypt-glue)
    INC_DIRS += -I$(PMR171_FW)/cryptdata -I$(PMR171_FW)/cryptlink -I$(PMR171_FW)/rng -I$(PMR171_FW)/hop -I$(PMR171_FW)/aprsapp
    SRC += drivers/pmr171/pmr171_fwprog.c drivers/pmr171/fwprog/fwprog_blob.S   # the serial update's writer, carried in sectors 8-9, and its handoff (fwprog)
    INC_DIRS += -I$(PMR171_FW)/fwwriter
    SRC += drivers/pmr171/pmr171_oproto_glue.c $(PMR171_FW)/oproto/oproto.c $(PMR171_FW)/rtsrule/rtsrule.c $(PMR171_FW)/opctl/opctl.c $(PMR171_FW)/packet/kiss.c $(PMR171_FW)/packet/kissport.c   # the open protocol on USB; KISS beside it
    SRC += drivers/pmr171/pmr171_chan_glue.c $(PMR171_FW)/chanstore/chanstore.c $(PMR171_FW)/chanstore/chanimport.c $(PMR171_FW)/calib/calib.c $(PMR171_FW)/memmap/memmap.c drivers/pmr171/pmr171_chansets_glue.c $(PMR171_FW)/chansets/chansets.c   # channels in sectors 12-13, MEM, the channel sets
    SRC += drivers/pmr171/pmr171_chanui_glue.c $(PMR171_FW)/chanui/chanui.c $(PMR171_FW)/scan/scan.c   # channel mode, memory and band scan
    SRC += drivers/pmr171/pmr171_fm_glue.c $(PMR171_FW)/fmchip/fmchip.c $(PMR171_FW)/fmapp/fmapp.c $(PMR171_FW)/musicapp/musicapp.c   # broadcast FM; MUSIC (Bluetooth audio), the RDA5807-class chip on the expander bus
    INC_DIRS += -I$(PMR171_FW)/fmchip -I$(PMR171_FW)/fmapp -I$(PMR171_FW)/musicapp
    SRC += drivers/pmr171/pmr171_mainview_glue.c $(PMR171_FW)/mainview/mainview.c   # the main view: layout table, strip, S-meter, key labels
    SRC += drivers/pmr171/pmr171_scope_glue.c $(PMR171_FW)/scope/scope.c   # scope-draw: the scope and waterfall from the model
    INC_DIRS += -I$(PMR171_FW)/scope
    SRC += drivers/pmr171/pmr171_font.c drivers/pmr171/pmr171_font_tables.c   # the main view's antialiased text (tools/fonts/)
    INC_DIRS += -I$(PMR171_FW)/mainview
    SRC += drivers/pmr171/pmr171_uikeys_glue.c drivers/pmr171/pmr171_modekey_glue.c $(PMR171_FW)/uikeys/uikeys.c drivers/pmr171/pmr171_uiapps_glue.c $(PMR171_FW)/uiapps/uiapps.c $(PMR171_FW)/settings/settings.c drivers/pmr171/pmr171_fwupdate_glue.c $(PMR171_FW)/fwupdate/fwupdate.c $(PMR171_FW)/fwupdate/serupd.c $(PMR171_FW)/fwwriter/fwwriter.c $(PMR171_FW)/keyscreen/keyscreen.c drivers/pmr171/pmr171_uimodes_glue.c $(PMR171_FW)/uimodes/uimodes.c   # the apps screens, our key map on the main screen, the hand mic keys
    INC_DIRS += -I$(PMR171_FW)/uikeys -I$(PMR171_FW)/uiapps -I$(PMR171_FW)/settings -I$(PMR171_FW)/fwupdate -I$(PMR171_FW)/fwwriter -I$(PMR171_FW)/uimodes -I$(PMR171_FW)/keyscreen
    SRC += drivers/pmr171/pmr171_about_glue.c   # the About screen's reads: the MCU's id, the calibration's state
    # the About screen: the main repository's commit (no comment after it: make keeps the spaces before one)
    PMR171_MAIN_COMMIT := $(shell git -C $(PMR171_FW) rev-parse --short=8 HEAD 2>/dev/null)
    COMPILEFLAGS += -DPMR171_MAIN_COMMIT=\"$(PMR171_MAIN_COMMIT)\"
    SRC += drivers/pmr171/pmr171_lights_glue.c $(PMR171_FW)/lights/lights.c   # the SET menu's green LED and fan patterns, the fan rule
    INC_DIRS += -I$(PMR171_FW)/lights
    SRC += drivers/pmr171/pmr171_vox_glue.c $(PMR171_FW)/vox/vox.c $(PMR171_FW)/bandpull/bandpull.c   # VOX on USB audio, the OUT-BAND-EN recall rule
    INC_DIRS += -I$(PMR171_FW)/vox -I$(PMR171_FW)/bandpull
    SRC += drivers/pmr171/pmr171_notch.c   # the manual notch's biquad with its width a setting
    SRC += drivers/pmr171/pmr171_afx.c $(PMR171_FW)/audiofx/afx_eq.c $(PMR171_FW)/audiofx/afx_comp.c $(PMR171_FW)/audiofx/afx_bp.c   # the five-band EQ, receive and TX, and the TX compressor (audio-eq-2)
    INC_DIRS += -I$(PMR171_FW)/audiofx
    SRC += drivers/pmr171/pmr171_sat_glue.c $(PMR171_FW)/sat/sat.c $(PMR171_FW)/sat/sat_look.c   # satellite tracking: it calls the GPS, crypt and oproto glue
    SRC += drivers/pmr171/pmr171_lmsnr.c   # UHSDR's leaky LMS NR, moved out of audio_driver.c, a choice beside the spectral one
    SRC += drivers/pmr171/pmr171_cwtext_glue.c $(PMR171_FW)/cwtext/cwtext.c   # typed CW on the keyer, TEXT_SEND target 1 (cw-glue); empty in the receive-only image
    INC_DIRS += -I$(PMR171_FW)/cwtext
    SRC += drivers/pmr171/pmr171_acall_glue.c $(PMR171_FW)/acall/acall.c   # the A-CALL app's store and run (acall); both images, the receive-only one refuses sends
    INC_DIRS += -I$(PMR171_FW)/acall
    SRC += $(PMR171_FW)/t9/t9.c $(PMR171_FW)/t9/t9_words.c $(PMR171_FW)/t9/t9_noen.c $(PMR171_FW)/cwtext/ita2.c   # acall-2: A-CALL's slot texts typed on the keypad; radio words only (t9_noen.c says why)
    INC_DIRS += -I$(PMR171_FW)/t9
    SRC += $(PMR171_FW)/cwprac/cwprac.c   # CW practice's keyer (dead-settings); both images
    SRC += drivers/pmr171/pmr171_koch_glue.c   # the Koch sender, sidetone only (cw-glue-2); both images
    SRC += drivers/pmr171/pmr171_kbdrx_glue.c   # the CW, RTTY and PSK decoders' text to the link (TEXT, stream 4; kbd-rx); both images
    CONFIGFLAGS += -DUSE_LEAKY_LMS
    FTL = $(PMR171_FW)/third_party/ft8_lib
    SRC += drivers/pmr171/pmr171_ft8_glue.c $(PMR171_FW)/sbflip/sbflip.c $(PMR171_FW)/arena/arena.c $(PMR171_FW)/ft8/fx_engine.c $(PMR171_FW)/ft8/fx_ring.c $(PMR171_FW)/ft8/fx_clock.c
    SRC += drivers/pmr171/pmr171_wspr_glue.c drivers/pmr171/pmr171_wspr_ui.c $(PMR171_FW)/wspr/wspr_enc.c $(PMR171_FW)/wspr/wspr_rx.c   # WSPR receive, id 523's mode 7
    SRC += drivers/pmr171/pmr171_olivia_glue.c $(PMR171_FW)/olivia/ol_core.c $(PMR171_FW)/olivia/ol_rx.c $(PMR171_FW)/olivia/ol_tx.c $(PMR171_FW)/rsmp/rsmp.c   # Olivia and Contestia receive, id 523's mode 8; ol_tx.c unreferenced, dropped by --gc-sections
    SRC += $(PMR171_FW)/ft8/fx_tx.c $(PMR171_FW)/ft8/fx_seq.c $(PMR171_FW)/ft8/fx_run.c   # the send: unreferenced in the receive-only image, so dropped by --gc-sections
    # ft8_lib: objects in build-ftl/ (the submodule tree stays clean), its own warnings off (not ours to fix)
    FTL_SRC := $(FTL)/ft8/constants.c $(FTL)/ft8/crc.c $(FTL)/ft8/decode.c $(FTL)/ft8/encode.c $(FTL)/ft8/ldpc.c $(FTL)/ft8/message.c $(FTL)/ft8/text.c   # FT8/FT4 decoding, the send's encoder too; no fx_seq.c (encode.c: the SNR estimate re-makes the tones); KISS FFT is FreeDV's copy (drivers/freedv), already linked
    INC_DIRS += -I$(PMR171_FW)/arena -I$(PMR171_FW)/sbflip -I$(PMR171_FW)/ft8 -I$(FTL) -I$(PMR171_FW)/wspr -I$(PMR171_FW)/olivia -I$(PMR171_FW)/rsmp
    # JS8 receive; its tables generated from the js8call submodule with JSC's 10 800 most common words (about 150 KB:
    # docs/reports/js8-rx.md); the full list stays with the phone or laptop
    JS8_TAB = $(PMR171_FW)/build/radio/js8_tables.c
    SRC += drivers/pmr171/pmr171_js8_glue.c drivers/pmr171/pmr171_js8_ui.c $(PMR171_FW)/js8/js8_modem.c $(PMR171_FW)/js8/js8_msg.c $(PMR171_FW)/js8/js8_station.c $(JS8_TAB)
    SRC += $(PMR171_FW)/js8/js8_run.c   # the send: unreferenced in the receive-only image, so dropped by --gc-sections
    INC_DIRS += -I$(PMR171_FW)/js8
$(JS8_TAB): $(PMR171_FW)/../tools/js8/gen_tables.py
	mkdir -p $(dir $@)
	python3 -I $< $(PMR171_FW)/third_party/js8call $@ --words 10800
    SRC += drivers/pmr171/pmr171_dec_glue.c $(PMR171_FW)/decrx/decrx.c $(PMR171_FW)/fsk/fsk.c $(PMR171_FW)/navtex/navtex.c $(PMR171_FW)/dsc/dsc.c $(PMR171_FW)/hell/hell.c $(PMR171_FW)/sstv/sstv.c $(PMR171_FW)/sstv/sstv_rx.c $(PMR171_FW)/wefax/wefax_rx.c $(PMR171_FW)/packet/afsk.c $(PMR171_FW)/packet/ax25.c   # NavTex, DSC, Feld Hell, APRS receive
    # CW, RTTY and PSK31 receive of our own (decoders-own); the TX encoders stay in rtty.c, psk.c and cw_gen.c
    SRC := $(filter-out drivers/audio/cw/cw_decoder.c,$(SRC)) drivers/pmr171/pmr171_textrx_glue.c $(PMR171_FW)/decrx/cwrx.c $(PMR171_FW)/decrx/rttyrx.c $(PMR171_FW)/decrx/pskrx.c
    INC_DIRS += -iquote $(PMR171_FW)/fsk   # our fsk.h ahead of FreeDV's (drivers/freedv/fsk.h, found there first by its own files)
    SRC += drivers/pmr171/pmr171_aprs_glue.c $(PMR171_FW)/packet/beacon.c $(PMR171_FW)/packet/aprs.c $(PMR171_FW)/aprsapp/aprsapp.c $(PMR171_FW)/aprsapp/aprsapp_rx.c   # APRS sending: beacons and link frames on FM; the APRS app's lists (receive)
    INC_DIRS += -I$(PMR171_FW)/decrx -I$(PMR171_FW)/fsk -I$(PMR171_FW)/navtex -I$(PMR171_FW)/dsc -I$(PMR171_FW)/hell -I$(PMR171_FW)/packet -I$(PMR171_FW)/sstv -I$(PMR171_FW)/wefax
    INC_DIRS += -I$(PMR171_FW)/menuwalk -I$(PMR171_FW)/oproto -I$(PMR171_FW)/rtsrule -I$(PMR171_FW)/opctl -I$(PMR171_FW)/chanstore -I$(PMR171_FW)/calib -I$(PMR171_FW)/memmap -I$(PMR171_FW)/chanui -I$(PMR171_FW)/chansets -I$(PMR171_FW)/scan
  endif
endif

# PMR-171 board (CONFIGFLAGS += -DPMR171_BOARD, H7 only): the firmware links at
# 0x08020000 behind the stock bootloader, in sectors 1-9, and keeps its config in
# sectors 10-13 (misc/v_eprom/uhsdr_flash.h). Check with tools/check-pmr171-layout.sh.
# It links the TX policy module (firmware/txpolicy: hardware bound, TX lock,
# region lock) from PMR171_FW, compiled in place as the CAT modules are, and the
# expander bus (firmware/softi2c, firmware/expander) and the calibration import
# (firmware/eepromcal) and the codec writes (firmware/codec) the same way.
ifneq (,$(findstring -DPMR171_BOARD,$(CONFIGFLAGS)))
  ifneq ($(BUILDFOR),H7)
    $(error PMR171_BOARD needs BUILDFOR=H7)
  endif
  PMR171_FW ?= ../../firmware
  SRC += drivers/pmr171/pmr171_txpolicy_glue.c \
	drivers/pmr171/pmr171_bk4819_glue.c \
	drivers/pmr171/pmr171_nor_glue.c \
	drivers/pmr171/pmr171_expander_glue.c \
	drivers/pmr171/pmr171_osc_glue.c \
	drivers/pmr171/pmr171_rfpath_glue.c \
	drivers/pmr171/pmr171_txrefuse_glue.c \
	$(PMR171_FW)/txrefuse/txrefuse.c \
	drivers/pmr171/pmr171_sai.c \
	drivers/pmr171/pmr171_keys_glue.c \
	drivers/pmr171/pmr171_pll_glue.c \
	drivers/pmr171/pmr171_eepromcal_glue.c \
	drivers/pmr171/pmr171_meters_glue.c \
	drivers/pmr171/pmr171_txprotect_glue.c \
	drivers/pmr171/pmr171_pttpin_glue.c \
	drivers/pmr171/pmr171_txswitch_glue.c \
	drivers/pmr171/pmr171_txcarrier_glue.c \
	drivers/pmr171/pmr171_fault.c \
	drivers/pmr171/pmr171_power_glue.c \
	$(PMR171_FW)/power/power_key.c \
	drivers/ui/lcd/ui_lcd_st7789.c \
	$(PMR171_FW)/txpolicy/txpolicy.c \
	$(PMR171_FW)/txpolicy/txpolicy_plans.c \
	$(PMR171_FW)/softi2c/softi2c.c \
	$(PMR171_FW)/expander/expander.c \
	$(PMR171_FW)/rfpath/rfpath.c \
	$(PMR171_FW)/si5351/si5351_plan.c \
	$(PMR171_FW)/keys/keys.c \
	$(PMR171_FW)/keys/keys_map.c \
	$(PMR171_FW)/spipll/spipll.c \
	$(PMR171_FW)/eepromcal/eepromcal.c \
	$(PMR171_FW)/rfpath/rfp_startup.c \
	$(PMR171_FW)/norflash/norflash.c \
	$(PMR171_FW)/rfpath/rfp_exp4.c \
	$(PMR171_FW)/rfpath/rfp_tune.c \
	$(PMR171_FW)/rfpath/rfp_board.c \
	$(PMR171_FW)/bk4819/bk4819.c \
	$(PMR171_FW)/usbid/usb_ident.c \
	$(PMR171_FW)/meters/meters.c \
	$(PMR171_FW)/txprotect/txprotect.c \
	$(PMR171_FW)/pttpin/pttpin.c \
	$(PMR171_FW)/txswitch/txswitch.c \
	$(PMR171_FW)/txcarrier/txcarrier.c \
	$(PMR171_FW)/swrsweep/swrsweep.c \
	drivers/pmr171/pmr171_swrsweep_glue.c \
	$(PMR171_FW)/tuner/tuner.c \
	drivers/pmr171/pmr171_tuner_glue.c \
	$(PMR171_FW)/codec/wm8731.c \
	$(PMR171_FW)/codec/codec_bus.c \
	$(PMR171_FW)/codec/spkvol.c
  INC_DIRS += -I$(ROOTLOC)/drivers/pmr171 -I$(PMR171_FW)/txpolicy \
	-I$(PMR171_FW)/softi2c -I$(PMR171_FW)/expander -I$(PMR171_FW)/rfpath \
	-I$(PMR171_FW)/si5351 -I$(PMR171_FW)/keys -I$(PMR171_FW)/spipll -I$(PMR171_FW)/eepromcal -I$(PMR171_FW)/norflash -I$(PMR171_FW)/bk4819 -I$(PMR171_FW)/txcarrier \
	-I$(PMR171_FW)/usbid -I$(PMR171_FW)/meters -I$(PMR171_FW)/codec -I$(PMR171_FW)/txprotect -I$(PMR171_FW)/txrefuse -I$(PMR171_FW)/swrsweep -I$(PMR171_FW)/uitime -I$(PMR171_FW)/filtsel -I$(PMR171_FW)/tuner -I$(PMR171_FW)/sat -I$(PMR171_FW)/pttpin -I$(PMR171_FW)/txswitch
$(FIRMWARE).elf : LDFLAGS = ${LDFLAGS_H7} -T$(LINKERLOC)/arm-gcc-link_h7_pmr171.ld
endif

# The serial update's writer (drivers/pmr171/fwprog, docs/serial-update.md §1): its own link for
# ITCM and DTCM, no libc, polled; fwprog_blob.S carries fwprog.bin in sectors 8-9.
# tools/check-pmr171-layout.sh checks fwprog.elf (copied beside the image by tools/build-uhsdr.sh).
FWPROG_DIR := drivers/pmr171/fwprog
FWPROG_FW ?= ../../firmware
FWPROG_SRC := $(FWPROG_DIR)/fwprog_main.c $(FWPROG_DIR)/fwprog_usb.c $(FWPROG_DIR)/fwprog_lcd.c \
	$(FWPROG_FW)/fwwriter/fwwriter.c $(FWPROG_FW)/fwwriter/fwprog.c $(FWPROG_FW)/oproto/oproto.c
FWPROG_CFLAGS := $(MACHFLAGS_H7) -std=gnu11 -Os -g -Wall -Wextra -ffreestanding -ffunction-sections -fdata-sections \
	-fno-tree-loop-distribute-patterns -fno-common -I$(FWPROG_DIR) -I$(FWPROG_FW)/fwwriter -I$(FWPROG_FW)/oproto \
	-Ibasesw/ovi40-h7/Drivers/CMSIS/Device/ST/STM32H7xx/Include -Ibasesw/ovi40-h7/Drivers/CMSIS/Include
$(FWPROG_DIR)/fwprog.elf: $(FWPROG_SRC) $(wildcard $(FWPROG_DIR)/*.h) $(FWPROG_DIR)/fwprog.ld $(FWPROG_FW)/fwwriter/fwwriter.h \
	$(FWPROG_FW)/fwwriter/fwprog.h $(FWPROG_FW)/fwwriter/fw_handoff.h $(FWPROG_FW)/oproto/oproto.h
	$(CC) $(FWPROG_CFLAGS) -nostdlib -Wl,--gc-sections -Wl,-T,$(FWPROG_DIR)/fwprog.ld -Wl,-Map,$(FWPROG_DIR)/fwprog.map $(FWPROG_SRC) -lgcc -o $@
$(FWPROG_DIR)/fwprog.bin: $(FWPROG_DIR)/fwprog.elf
	$(PREFIX)arm-none-eabi-objcopy -O binary $< $@
$(FWPROG_DIR)/fwprog_blob.o: $(FWPROG_DIR)/fwprog.bin
FWPROG_END := 1   # an assignment ends the rule above: the tab-indented lines below are not its recipe

# PMR-171 receive-only image (CONFIGFLAGS += -DPMR171_RX_ONLY): the full image with every
# TX request refused (drivers/pmr171/pmr171_txpolicy_glue.h). The build fails unless the
# refusal is linked (rule at the end of this file).
ifneq (,$(findstring -DPMR171_RX_ONLY,$(CONFIGFLAGS)))
  ifeq (,$(findstring -DPMR171_BOARD,$(CONFIGFLAGS)))
    $(error PMR171_RX_ONLY needs -DPMR171_BOARD)
  endif
  ifneq (,$(findstring -DPMR171_BOOT_TEST,$(CONFIGFLAGS)))
    $(error PMR171_RX_ONLY is the full image, not the boot test)
  endif
endif

# PMR-171 boot test (CONFIGFLAGS += -DPMR171_BOOT_TEST, needs -DPMR171_BOARD): a
# minimal image for the first device run (drivers/pmr171/pmr171_boot_test.c). It
# links only its own start-up, the ST7789V driver, the fonts and the HAL core, GPIO,
# RCC and PWR files: none of UHSDR's radio code. The heartbeat sits at 0x20000000.
# The build fails if mchfMain or RadioManagement_SwitchTxRx reaches the image
# (rule at the end of this file); tools/check-pmr171-pins.py checks its pins.
ifneq (,$(findstring -DPMR171_BOOT_TEST,$(CONFIGFLAGS)))
  ifeq (,$(findstring -DPMR171_BOARD,$(CONFIGFLAGS)))
    $(error PMR171_BOOT_TEST needs -DPMR171_BOARD)
  endif
  ifneq (,$(findstring -DPMR171_CAT,$(CONFIGFLAGS)))
    $(error PMR171_BOOT_TEST does not take -DPMR171_CAT)
  endif
  PMR171_BOOT_HAL := startup_stm32h743xx.S system_stm32h7xx.c stm32h7xx_hal.c \
	stm32h7xx_hal_cortex.c stm32h7xx_hal_gpio.c stm32h7xx_hal_rcc.c \
	stm32h7xx_hal_rcc_ex.c stm32h7xx_hal_pwr.c stm32h7xx_hal_pwr_ex.c
  HAL_SRC := $(filter $(addprefix %/,$(PMR171_BOOT_HAL)),$(HAL_SRC))
  DSPLIB_SRC :=
  SRC := drivers/pmr171/pmr171_boot_test.c \
	drivers/ui/lcd/ui_lcd_st7789.c \
	drivers/ui/lcd/ui_lcd_hy28_fonts.c
  INC_DIRS += -I$(ROOTLOC)/drivers/pmr171
$(FIRMWARE).elf : LDFLAGS = ${LDFLAGS_H7} -T$(LINKERLOC)/arm-gcc-link_h7_pmr171_boot.ld
endif

ifdef VERBOSE
	VPRE:=
else
	VPRE:=@
endif

CC      = $(VPRE)$(PREFIX)arm-none-eabi-gcc
CXX     = $(VPRE)$(PREFIX)arm-none-eabi-g++
OC      = $(VPRE)$(PREFIX)arm-none-eabi-objcopy
SZ      = $(VPRE)$(PREFIX)arm-none-eabi-size
HEX2DFU = $(VPRE)python3 $(ROOTLOC)/support/hex2dfu/hex2dfu.py

POSTCOMPILE = @mv -f $*.Td $*.d && touch $@
DEPFLAGS = -MT $@ -MMD -MP -MF $*.Td


ECHO = @echo

ifdef SystemRoot  # WINxx
    RM = del /Q
    FixPath = $(subst /,\,$1)
else
    RM = rm -f
    FixPath = $1
endif

# how to compile individual object files
ALL_SRC:=$(SRC) $(DSPLIB_SRC) $(HAL_SRC) $(BL_SRC) $(BL_HAL_SRC)

OBJS := $(patsubst %.S,%.o,$(patsubst %.c,%.o,$(SRC:.cpp=.o)))
DSPLIB_OBJS := $(patsubst %.S,%.o,$(patsubst %.c,%.o,$(DSPLIB_SRC:.cpp=.o)))
HAL_OBJS := $(patsubst %.S,%.o,$(patsubst %.c,%.o,$(HAL_SRC:.cpp=.o)))
BL_OBJS := $(patsubst %.S,%.o,$(patsubst %.cpp,%.o,$(BL_SRC:.c=.o)))
BL_HAL_OBJS := $(patsubst %.S,%.o,$(patsubst %.cpp,%.o,$(BL_HAL_SRC:.c=.o)))

ALL_OBJS := $(patsubst %.S,%.o,$(patsubst %.c,%.o,$(ALL_SRC:.cpp=.o)))

# this repository's firmware/ sources (PMR171_FW): objects and dependency files
# in build-fw/, never next to the sources; clean-firmware removes the folder
ifneq ($(PMR171_FW),)
OBJS := $(patsubst $(PMR171_FW)/%.o,build-fw/%.o,$(OBJS))
ALL_OBJS := $(patsubst $(PMR171_FW)/%.o,build-fw/%.o,$(ALL_OBJS))
build-fw/%.o: $(PMR171_FW)/%.c
	$(ECHO) "  [CC] $@"
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(EXTRA_CFLAGS) -MT $@ -MMD -MP -MF $(@:.o=.d) -std=gnu11 -c ${INC_DIRS} $< -o $@
-include $(patsubst $(PMR171_FW)/%.c,build-fw/%.d,$(filter $(PMR171_FW)/%.c,$(SRC)))
# st-pack: the settings table's text (labels, helps, choice names: const char *, each at its own length) goes to
# flash sectors 8-9 with the table. A string literal can't carry a section attribute and LTO hides an object's
# sections, so settings.c is built without LTO and its string sections renamed into .bank2_ro (the linker's
# *(.bank2_ro*)). Only main-loop code reads them, as it reads st_table (tools/check-pmr171-layout.sh check 5).
build-fw/settings/settings.o: $(PMR171_FW)/settings/settings.c
	$(ECHO) "  [CC] $@ (no LTO, strings to .bank2_ro)"
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(EXTRA_CFLAGS) -fno-lto -MT $@ -MMD -MP -MF $(@:.o=.d) -std=gnu11 -c ${INC_DIRS} $< -o $@
	$(OC) --rename-section .rodata.str1.1=.bank2_ro.st_str1 --rename-section .rodata.str1.4=.bank2_ro.st_str4 $@
# room: the app screens' text and tables to flash sectors 8-9, the same way: these files draw and edit screens
# from the main loop only (layout check 5), so each is built without LTO and every .rodata* section renamed
# into .bank2_ro (unused ones are still dropped by --gc-sections).
ROOM_B2 := uiapps/uiapps keyscreen/keyscreen chanui/chanui chansets/chansets fmapp/fmapp musicapp/musicapp aprsapp/aprsapp uikeys/uikeys btmod/btmod
$(patsubst %,build-fw/%.o,$(ROOM_B2)): build-fw/%.o: $(PMR171_FW)/%.c
	$(ECHO) "  [CC] $@ (no LTO, read-only data to .bank2_ro)"
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(EXTRA_CFLAGS) -fno-lto -MT $@ -MMD -MP -MF $(@:.o=.d) -std=gnu11 -c ${INC_DIRS} $< -o $@
	$(OC) $$($(PREFIX)arm-none-eabi-objdump -h $@ | awk '$$2 ~ /^\.rodata/ { printf " --rename-section %s=.bank2_ro.ui%s", $$2, $$2 }') $@
endif

ifneq ($(FTL_SRC),)
FTL_OBJS := $(patsubst $(FTL)/%.c,build-ftl/%.o,$(FTL_SRC))
OBJS += $(FTL_OBJS)
ALL_OBJS += $(FTL_OBJS)
build-ftl/%.o: $(FTL)/%.c
	$(ECHO) "  [CC] $@"
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -w -MT $@ -MMD -MP -MF $(@:.o=.d) -std=gnu11 -c ${INC_DIRS} $< -o $@
# room: ft8_lib's tables (the LDPC generator and check lists, Costas, Gray) in flash sectors 8-9: constants.c
# holds only const data, read by the FT8 decode and the send's encoder in the main loop (layout check 5). The
# submodule stays clean, so no section attribute: built without LTO (which hides an object's sections) and
# each .rodata* section renamed into .bank2_ro (the linker's *(.bank2_ro*)); unused ones are still dropped.
build-ftl/ft8/constants.o: $(FTL)/ft8/constants.c
	$(ECHO) "  [CC] $@ (no LTO, tables to .bank2_ro)"
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -w -fno-lto -MT $@ -MMD -MP -MF $(@:.o=.d) -std=gnu11 -c ${INC_DIRS} $< -o $@
	$(OC) $$($(PREFIX)arm-none-eabi-objdump -h $@ | awk '$$2 ~ /^\.rodata/ { printf " --rename-section %s=.bank2_ro.ftl%s", $$2, $$2 }') $@
-include $(FTL_OBJS:.o=.d)
endif


$(DSPLIB_OBJS): EXTRA_CFLAGS:= -Wno-strict-aliasing
basesw/%/usbh_mtp.o: CFLAGS += -Wno-implicit-fallthrough
basesw/%/usbh_msc.o: CFLAGS += -Wno-implicit-fallthrough
drivers/usb/%/usbh_hid.o: CFLAGS += -Wno-implicit-fallthrough
basesw/%stm32h7xx_hal_spi.o: CFLAGS += -Wno-strict-aliasing
basesw/%stm32f4xx_ll_usb.o: CFLAGS += -Wno-attributes
basesw/%stm32f7xx_ll_usb.o: CFLAGS += -Wno-attributes
basesw/%stm32h7xx_ll_usb.o: CFLAGS += -Wno-attributes

.S.o:
	$(ECHO) "  [CC] $@"
	@mkdir -p $(subst $(ROOTLOC)/,,$(shell dirname $<))
	$(CC) $(CFLAGS) $(EXTRA_CFLAGS) $(DEPFLAGS) -std=gnu11 -c ${INC_DIRS} $< -o $@
	$(POSTCOMPILE)

.c.o:
	$(ECHO) "  [CC] $@"
	@mkdir -p $(subst $(ROOTLOC)/,,$(shell dirname $<))
	$(CC) $(CFLAGS) $(EXTRA_CFLAGS) $(DEPFLAGS) -std=gnu11 -c ${INC_DIRS} $< -o $@
	$(POSTCOMPILE)

.cxx.o:
	$(ECHO) "  [CXX] $@"
	@mkdir -p $(subst $(ROOTLOC)/,,$(shell dirname $<))
	$(CXX) $(CFLAGS) $(CXXFLAGS) $(DEPFLAGS) -std=gnu++11 -c ${INC_DIRS} $< -o $@
	$(POSTCOMPILE)

.cpp.o:
	$(ECHO) "  [CXX] $@"
	@mkdir -p $(subst $(ROOTLOC)/,,$(shell dirname $<))
	$(CXX) $(CFLAGS) $(CXXFLAGS) $(DEPFLAGS) -std=gnu++11 -c ${INC_DIRS} $< -o $@
	$(POSTCOMPILE)

%.bin: %.elf
	$(ECHO) "  [OBJC] $@"
	$(SZ) $<
	$(OC) -v -O binary $< $@

%.hex: %.elf
	$(ECHO) "  [BIN] $@"
	$(SZ) $<
	$(OC) -v -O ihex $< $@

%.dfu: %.hex
	$(ECHO) "  [H2D] $@"
	$(SZ) $<
	$(HEX2DFU) $< $@

%.d: ;

.PRECIOUS: %.d

include $(wildcard $(patsubst %,%.d,$(basename $(ALL_SRC))))

# ---------------------------------------------------------
#  BUILT-IN HELP
#

define THISMAKEFILENAME
$(word 2,$Workfile: Makefile $ )
endef

# default (first) make goal
.PHONY: help
help:  
	# shows all make goals of this file (the text you are reading)
	@grep --after-context=1 --extended-regexp '^[[:alnum:]_-]+:[[:blank:]]{2,}' $(THISMAKEFILENAME)

# ---------------------------------------------------------

.PHONY: all clean docs docs-clean help


all:  firmware $(TRX_ID).handbook
	# compile the firmware ARM-executables .bin / .elf and .dfu, generate .map 

firmware:  $(FIRMWARE) 
	# compile the firmware ARM-executables .bin / .elf and .dfu, generate .map 
	@echo "using \c"
	$(CC) --version | grep gcc

bootloader:  $(BOOTLOADER)
	# compile the bootloader ARM-executables .bin / .elf and .dfu, generate .map 
	@echo "using \c"
	$(CC) --version | grep gcc

$(FIRMWARE): $(FIRMWARE).elf $(FIRMWARE).dfu $(FIRMWARE).bin

$(BOOTLOADER):  $(BOOTLOADER).bin $(BOOTLOADER).dfu
	# compile the bootloader ARM-executables .bin / .elf and .dfu for mcHF SDR TRx, generate .map and .dmp

# compilation
$(FIRMWARE).elf:  $(HAL_OBJS) $(DSPLIB_OBJS) $(OBJS)
	$(ECHO) "  [LD] $@"
	@$(file > ./firmware_obj_list.lst,$^)
	$(CXX) $(LDFLAGS) -Xlinker --gc-sections -Llibs -Wl,-Map,$(FIRMWARE).map -o$@ @./firmware_obj_list.lst $(LIBS)
	$(RM) $(call FixPath,firmware_obj_list.lst)

# compilation
$(BOOTLOADER).elf:  $(BL_HAL_OBJS) $(BL_OBJS)
	$(ECHO) "  [LD] $@"
	@$(file > ./bootloader_obj_list.lst,$^)
	$(CXX) $(LDFLAGS) -Xlinker --gc-sections -Llibs -Wl,-Map,$(BOOTLOADER).map -o$@ @./bootloader_obj_list.lst $(LIBS)
	$(RM) $(call FixPath,bootloader_obj_list.lst)

$(TRX_ID).handbook:
	@$(ROOTLOC)/support/ui/menu/mk-menu-handbook auto

$(TRX_ID).version:
	# the build artifacts SHOULD identify as
	@printf "Version %s.%s.%s%s\n" $(UHSDR_VER_MAJOR) $(UHSDR_VER_MINOR) $(UHSDR_VER_RELEASE) $(UHSDR_VER_TAINT)

# cleaning rule
clean-firmware:  
	# remove the firmware executables, map, dmp and all object files (.o) (except libs object files)
	$(RM) $(call FixPath,$(OBJS))	
	$(RM) -r build-fw
	$(RM) $(call FixPath,$(FIRMWARE).elf)
	$(RM) $(call FixPath,$(FIRMWARE).dfu)
	$(RM) $(call FixPath,$(FIRMWARE).bin)
	$(RM) $(call FixPath,$(FIRMWARE).map)

clean-bootloader:  
	# remove the bootloader executables, map, dmp and all object files (.o) (except libs object files)
	$(RM) $(call FixPath,$(BL_OBJS))
	$(RM) $(call FixPath,$(BL_HAL_OBJS))
	$(RM) $(call FixPath,$(BOOTLOADER).elf)
	$(RM) $(call FixPath,$(BOOTLOADER).dfu)
	$(RM) $(call FixPath,$(BOOTLOADER).bin)
	$(RM) $(call FixPath,$(BOOTLOADER).map)

clean-libs:  
	# remove libs object files (.o)
	$(RM) $(call FixPath,$(DSPLIB_OBJS))
	$(RM) $(call FixPath,$(HAL_OBJS))

clean:  clean-firmware clean-bootloader clean-libs
	# remove the executables, map, dmp and all object files (.o)
	$(RM) $(call FixPath,*~)

docs:  
	# generate source docs as per "Doxyfile"
	doxygen Doxyfile

docs-clean:  
	# remove docs
	# as defined in file "Doxyfile" OUTPUT_DIRECTORY
	$(RM) --recursive --verbose $(call FixPath,$(ROOTLOC)/../docs)

gcc-version:  
	# the build will be done using
	$(CC) --version | grep gcc

handbook-test:  
	# extract UI Menu Descriptor data from source code and generate graph + table for handbook in different directory for test purposes
	@$(ROOTLOC)/support/ui/menu/mk-menu-handbook test

handbook-ui-menu:  
	# extract UI Menu Descriptor data from source code and generate graph + table for handbook
	@$(ROOTLOC)/support/ui/menu/mk-menu-handbook

handbook-ui-menu-clean:  
	# remove generated UI Menu files
	$(RM) $(ROOTLOC)/support/ui/menu/uhsdr-logo.png
	$(RM) $(ROOTLOC)/support/ui/menu/ui_menu_structure.py*
	$(RM) $(ROOTLOC)/support/ui/menu/ui_menu_structure_graph.gv
	$(RM) $(ROOTLOC)/support/ui/menu/ui_menu_structure_graph.svg
	$(RM) $(ROOTLOC)/support/ui/menu/ui_menu_structure_graph.png
	$(RM) $(ROOTLOC)/support/ui/menu/ui_menu_structure_mdtable.md
	$(RM) $(ROOTLOC)/support/ui/menu/menu-handbook-build.timestamp

handy:  
	# rm all .o (but not executables, .map and .dmp)
	$(RM) $(call FixPath,$(ALL_OBJS))
	$(RM) $(call FixPath,*~)

release:  
	# generate quick operating guide
	/@inkscape --export-png=$(ROOTLOC)/useful_manuals/mcHF-quick-manual.png $(ROOTLOC)/useful_manuals/mcHF-quick-manual.svg
	@inkscape --export-pdf=$(ROOTLOC)/useful_manuals/mcHF-quick-manual.pdf $(ROOTLOC)/useful_manuals/mcHF-quick-manual.svg

# EOFILE

# PMR171_BOOT_TEST: TX compiled out. Fails the build if the image holds the UHSDR
# main or the TX/RX switch (see the PMR171_BOOT_TEST block above).
ifneq (,$(findstring -DPMR171_BOOT_TEST,$(CONFIGFLAGS)))
firmware: pmr171-boot-txcheck
.PHONY: pmr171-boot-txcheck
pmr171-boot-txcheck: $(FIRMWARE).elf
	$(VPRE)if $(PREFIX)arm-none-eabi-nm $< | grep -qwE 'mchfMain|RadioManagement_SwitchTxRx'; then \
	  echo "error: PMR171_BOOT_TEST image references mchfMain or RadioManagement_SwitchTxRx"; exit 1; fi
	$(ECHO) "  [OK] $< has no mchfMain, no RadioManagement_SwitchTxRx"
endif

# PMR171_RX_ONLY: fails the build if the image does not hold the TX refusal.
ifneq (,$(findstring -DPMR171_RX_ONLY,$(CONFIGFLAGS)))
firmware: pmr171-rx-check
.PHONY: pmr171-rx-check
pmr171-rx-check: $(FIRMWARE).elf
	$(VPRE)if ! $(PREFIX)arm-none-eabi-nm $< | grep -qw Pmr171TxPolicy_RxOnlyRefuse; then \
	  echo "error: PMR171_RX_ONLY image has no Pmr171TxPolicy_RxOnlyRefuse"; exit 1; fi
	$(ECHO) "  [OK] $< refuses TX (Pmr171TxPolicy_RxOnlyRefuse)"
endif
