/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the Bluetooth module on USART1 (PB6 TX, PB7 RX), run by
 * firmware/btmod.  -DPMR171_BOARD with -DPMR171_CAT.  The receive interrupt only
 * fills a ring; the probe, the set-up, the stream split, the mic PTT and MUSIC
 * run from the main loop (CatDriver_HandleProtocol).
 */
#ifndef PMR171_BT_GLUE_H
#define PMR171_BT_GLUE_H

#include <stdint.h>

/* Config ids 492-494 (ui_configuration.c), each 0-15. */
#define PMR171_BT_VOL_DEFAULT    5u   /* EEPROM_PMR171_BT_VOL: the module's volume   */
#define PMR171_BT_MIC_DEFAULT    5u   /* EEPROM_PMR171_BT_MIC: its mic level (B only) */
#define PMR171_BT_MUSIC_DEFAULT  15u  /* EEPROM_PMR171_BT_MUSIC_VOL: while MUSIC is open */
#define PMR171_BT_LEVEL_MAX      15u
extern uint8_t pmr171_bt_vol, pmr171_bt_mic, pmr171_bt_music_vol;

/* Main loop: the state machine, the received bytes, the settings. */
void    Pmr171Bt_Poll(void);
/* enum bt_family: 0 probing, 1 family A, 2 family B, 3 moved to 115200 (set up
 * at the next boot), 4 not detected.  Read-only. */
uint8_t Pmr171Bt_Family(void);
/* MUSIC open (1) or closed (0); 0 done, -1 refused. */
/* MUSIC through the one-route owner (Pmr171Audio_Music): 0 open or closed, 1 waiting
 * for FM's close, -1 refused. The raw three are for that owner only. */
int     Pmr171Bt_Music(int open);
int     Pmr171Bt_MusicOn(void);
uint8_t Pmr171Bt_Link(void);    /* the module reported a connection (MUSIC's screen) */
int     Pmr171Bt_MusicOpen(void);
int     Pmr171Bt_MusicClose(void);
/* Queues len bytes for USART1; 0 when the port is off or full, never waits. */
int     Pmr171Bt_Send(const uint8_t *buf, uint32_t len);
uint32_t Pmr171Bt_TxFree(void);   /* bytes the transmit ring takes now; 0 before the port is up */
int     Pmr171Bt_PttActive(void);
/* The mic PTT's accept prompt (btmod.h, link-fixes A): drawn by the oproto glue's panel,
 * answered with RIGHT or LEFT.  MicDrop: our Bluetooth port closed by its 5 s silence rule. */
int     Pmr171Bt_MicAsking(void);
void    Pmr171Bt_MicShown(uint32_t now);
int     Pmr171Bt_MicAnswer(int allow, uint32_t press_ms, int hold, uint32_t now);
void    Pmr171Bt_MicDrop(void);
/* firmware/cat's A5 parser on CAT_IF_BT (pmr171_cat_glue.c): 1 while in a frame. */
int     Pmr171Cat_BtFeed(uint8_t b);

#endif /* PMR171_BT_GLUE_H */
