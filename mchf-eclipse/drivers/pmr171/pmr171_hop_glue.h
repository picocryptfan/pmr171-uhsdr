/* PMR-171 hopping (hop-glue): the Hop rows, receive hopping on the 1 ms tick,
 * PTT refused while Hop is on (no TX hops yet), HOP_STATE and the status bar's mark. */
#ifndef PMR171_HOP_GLUE_H
#define PMR171_HOP_GLUE_H
#include <stdint.h>
#include <stddef.h>

/* The rows (config ids 624-636); start and end 0: the dial, and start + 19 steps. */
extern uint8_t  pmr171_hop_on, pmr171_hop_set, pmr171_hop_rate, pmr171_hop_pattern, pmr171_hop_time;
extern uint32_t pmr171_hop_start, pmr171_hop_end;
extern uint16_t pmr171_hop_step, pmr171_hop_mem_first, pmr171_hop_mem_last, pmr171_hop_hold;

#define PMR171_HOP_TX_REASON "Hop: no TX yet"

/* Each retune's DWT cycles and the edges' lateness, for diag over SWD (receive only). */
typedef struct {
    uint32_t retunes, cyc_min, cyc_max;
    uint64_t cyc_sum;           /* mean = cyc_sum / retunes */
    uint32_t late_max_us;       /* the latest retune after its dwell edge */
    uint32_t deferred;          /* edges put off a tick: the PLL was busy in the main loop */
    uint32_t ptt_refused;
} pmr171_hop_diag_t;
extern volatile pmr171_hop_diag_t pmr171_hop_diag;

/* The hop's mute over a retune, its own flag: the audio driver ORs it with ts.audio_dac_muting_flag. */
extern volatile uint8_t pmr171_hop_mute;
#define PMR171_HOP_MUTE (pmr171_hop_mute != 0)

void        Pmr171Hop_Changed(void);     /* a Hop row (or the Crypt key) changed: check the set, start or stop */
int         Pmr171Hop_Running(void);     /* 1 while Hop runs (the LO and band path on its cells) */
int         Pmr171Hop_DialTune(void);    /* UHSDR's RX frequency change: 1 while Hop runs (the LO and band filters stay on
                                          * the cell; the dial-to-LO offset is taken again), else 0 */
const char *Pmr171Hop_Note(void);        /* why the last set was refused, else NULL */
void        Pmr171Hop_Tick1ms(void);     /* SysTick: pends the retune interrupt (CEC_IRQn, priority 15); nothing while Hop is off */
void        Pmr171Hop_Poll(int fresh);   /* main loop (the crypt tick): HOP_STATE on change, fresh = on request */
int         Pmr171Hop_TxRefuse(void);    /* 1 while Hop is on: the key-up is refused (counted) */
void        Pmr171Hop_Words(char *mark, size_t nm, char *amber, size_t na);
void        Pmr171Hop_FrameRx(const uint8_t *f, uint16_t n);   /* a decoded frame: a sync burst on the rendezvous channel */
/* The HFSS app (uiapps.h ua_hop_t): what its screen shows; never the key, only its id. */
struct ua_hop;
void        Pmr171Hop_Screen(struct ua_hop *h);
/* The HFSS app's keys (UA_HOP_ON: Hop on or off, UA_HOP_SET: the other hop set): the row changes as UHSDR's menu
 * item changes it, then Pmr171Hop_Changed (the set's TX range check, the key, the start). Returns why a start was
 * refused (Hop stays off), else NULL. */
const char *Pmr171Hop_Ui(int what);
/* CAT 0x49 (the stock's FHSS on or off): asks Hop on (1) or off (0); Pmr171Hop_Poll applies it from the main loop,
 * as the HFSS app's key does. On is dropped while keyed (the dispatcher refuses it in TX too). */
void        Pmr171Hop_Cat(uint8_t on);
#endif
