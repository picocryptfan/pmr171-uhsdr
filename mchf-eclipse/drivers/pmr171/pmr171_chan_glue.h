/* PMR-171: channels in flash sectors 12-13 (firmware/chanstore), the
 * channel_manager's backend on the board. Main loop only. */
#ifndef PMR171_CHAN_GLUE_H
#define PMR171_CHAN_GLUE_H

/* No includes: ui_menu.c has its own bool, which <stdbool.h> would change. */
struct chan_backend;

/* Opens the store; on a blank store with a stock block in sector 14, imports it once. */
void Pmr171Chan_Init(void);
const struct chan_backend *Pmr171Chan_Backend(void);
/* Main loop: writes a save that waited for an erase, once one is allowed. */
void Pmr171Chan_Poll(void);
/* Power-off path: writes what waits and runs a waiting erase. */
void Pmr171Chan_PowerOff(void);
/* The menu's import, asked first: replaces every channel with sector 14's. 1 done, 0 not. */
int Pmr171Chan_ImportStock(void);
int Pmr171Chan_IsChs2(void);       /* store-v3-2: 1 the store is CHS2 (HELLO_ACK bit 30) */
int Pmr171Chan_Closed(void);       /* 1: three store faults at boot, not opened (STORE CLOSED, TX OFF) */
void Pmr171Chan_Restart(void);   /* store-v2-fix-4: the restart after Reset store (NVIC_SystemReset) */
int Pmr171Chan_ResetStore(void);   /* closed only: sectors 12-13 erased for a migration at the restart; 1 done */

/* A note for the screen once (a save refused, the store read only or closed), else NULL. */
const char *Pmr171Chan_Note(void);

/* Records the last import skipped: frequency or mode out of range. */
uint16_t Pmr171Chan_ImportSkipped(void);
/* 1 when this boot found no store of ours (the first start, with or without an import). */
int Pmr171Chan_FirstStart(void);
/* pmr171_chansets_glue.c: after chan_init, on the first start, the region's channel sets
 * into the free slots of their blocks. */
void Pmr171Chan_FirstSets(void);
/* The menu's "Load Channel Sets", asked first: the region's sets replace their blocks. 1 done, 0 not. */
int Pmr171Chan_LoadSets(void);
/* store-v2: the combined store's settings and key slots, for uhsdr_flash.c */
int Pmr171Store_Open(void);                                  /* 0 the store is up (migrated) */
int Pmr171Store_SetGet(uint16_t id, uint16_t *value);        /* 1 found */
int Pmr171Store_SetPut(uint16_t id, uint16_t value);         /* 0 ok */
int Pmr171Store_SetPutN(const uint16_t *ids, const uint16_t *values, uint32_t n);   /* 0 ok; up to 6 a word */
int Pmr171Store_KeyGet(uint8_t slot, uint8_t rec[48]);       /* 1 present, 0 empty, -1 none */
int Pmr171Store_KeyPut(uint8_t slot, const uint8_t rec[48]); /* rec NULL or rec[0] 0 clears; 0 ok */
uint32_t Pmr171Store_SetRoom(void);                          /* 0: no store or read only */

#endif
