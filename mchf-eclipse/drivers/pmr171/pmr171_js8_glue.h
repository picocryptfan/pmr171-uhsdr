/* PMR-171: JS8 receive (firmware/js8) on the FT8 glue's audio tap, mode arena and
 * clock, decoded in slices from the main loop. Receive only: nothing here keys. */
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
#endif
