/* PMR-171: JS8 receive (firmware/js8) on the FT8 glue's audio tap, mode arena and
 * clock, decoded in slices from the main loop, and the JS8 send (firmware/js8/js8_run)
 * on the FT8 glue's TX audio and PTT hold: each key-up through the TX check. */
#ifndef PMR171_JS8_GLUE_H
#define PMR171_JS8_GLUE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
struct arena;
struct js8_rx;
struct js8_station;
#define JS8_MODE_FIRST 3u   /* pmr171_ft8_mode 3-6: JS8 Normal, Fast, Turbo, Slow */
bool Pmr171Js8_Open(struct arena *a, uint8_t mode, uint32_t rate);   /* rate: the tap's, a whole multiple of 12 kHz */
void Pmr171Js8_Close(void);
bool Pmr171Js8_IsOpen(void);
void Pmr171Js8_Feed(const float *x, uint32_t n, int64_t t_ms);       /* the tap's samples, the first at local t_ms */
void Pmr171Js8_Run(uint32_t now, int64_t off, bool tx);              /* each main-loop pass: one decode slice at most */
const struct js8_rx *Pmr171Js8_Decodes(int *n, uint32_t *gen);      /* the last slot's frames (NULL, 0 none) */
const struct js8_station *Pmr171Js8_Station(uint32_t *msgs);        /* activity, heartbeats, inbox; msgs joined */
int Pmr171Js8_Line(int i, char *out, size_t n);                    /* frame i of the list as text, 0; -1 none */
uint32_t Pmr171Js8_SliceMax(void);                                   /* the longest slice, DWT cycles */
/* JS8_CTL: mode 0 turns JS8 off (FT8 and FT4 stay as they are), 1-4 Normal, Fast, Turbo, Slow (setting 523 3-6);
 * offset_ms moves JS8's slot clock, held until the radio restarts */
void Pmr171Js8_SetCtl(uint8_t mode, int16_t offset_ms);
void Pmr171Js8_Ctl(uint8_t *mode, int16_t *offset_ms);
/* JS8_TABLE rows of table (0 activity, 1 heartbeats, 2 inbox) from row *at into rows: OPROTO_FT8_LAST when the last is in */
uint8_t Pmr171Js8_TablePart(uint8_t table, int *at, uint8_t *rows, size_t cap, uint8_t *n, uint16_t *len);
/* the screen's TX mark: true while a message sends (run enum js8r_run, frame n of m from 1, the text on the air,
 * auto an automatic reply); false when idle and always on a receive-only image */
bool Pmr171Js8_TxView(uint8_t *run, uint8_t *frame, uint8_t *frames, const char **text, bool *autoreply);
#ifndef PMR171_RX_ONLY
struct oproto_msg;
int  Pmr171Js8_Send(int port, uint8_t action, uint16_t value, const uint8_t *t, uint16_t n);   /* JS8_SEND: 0 or a code */
int  Pmr171Js8_TxMsg(struct oproto_msg *m);                          /* JS8_TX now */
void Pmr171Js8_SendTick(uint32_t now, int64_t off);                  /* each main-loop pass, JS8 open or not */
bool Pmr171Js8_Keyed(void);                                          /* a frame keyed: the PTT handler holds TX on */
uint8_t  Pmr171Js8_TxAudio(void);                                    /* the audio interrupt: 0 not sending, 1 silence, 2 samples */
uint32_t Pmr171Js8_TxFill(float *out, uint32_t n);                   /* the frame's samples; fewer than n at its end */
#endif
#endif
