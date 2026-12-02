/* PMR-171: WSPR receive (firmware/wspr), id 523's mode 7, through the FT8 glue's tap and clock. */
#ifndef PMR171_WSPR_GLUE_H
#define PMR171_WSPR_GLUE_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
struct arena;
struct wspr_hit;
#define PMR171_WSPR_MAGIC 0x52505357u   /* "WSPR" in memory, little-endian */
/* The decode's timing, for an SWD read by symbol (11 words). The ms come from DWT cycles at SystemCoreClock. */
struct pmr171_wspr_time {
    uint32_t magic;                     /* PMR171_WSPR_MAGIC once WSPR has been on */
    uint32_t slots;                     /* decodes finished since boot */
    uint32_t last_ms, worst_ms;         /* the decode's cycles, all its slices: the last and the worst */
    uint32_t wall_ms, wall_worst_ms;    /* first slice to last, ticks: what the next even minute sees */
    uint32_t slice_us, slice_worst_us;  /* the longest slice: the last decode's, the worst */
    uint32_t hits, cand;                /* the last decode's hits and candidates tried */
    uint32_t bytes;                     /* the receiver's arena bytes */
};
extern volatile struct pmr171_wspr_time pmr171_wspr_time;
bool Pmr171Wspr_Open(struct arena *a, uint32_t rate);  /* rate: the tap's, a whole multiple of 12 kHz */
void Pmr171Wspr_Close(void);
bool Pmr171Wspr_IsOpen(void);
void Pmr171Wspr_Feed(const float *x, uint32_t n, int64_t utc_ms);  /* the tap's samples, the first at UTC ms of day */
void Pmr171Wspr_Run(bool tx);                          /* each main-loop pass: one decode slice at most, none while TX */
const struct wspr_hit *Pmr171Wspr_Decodes(int *n, uint32_t *gen);  /* the last slot's, by frequency; gen counts them */
void Pmr171Wspr_StatusText(char *out, size_t cap);      /* "decode 3.2 s", "decoding", "listening" */
#endif
