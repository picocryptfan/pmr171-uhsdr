/* Satellite tracking (coverage rows 55 and 56): the app's TLE sets, held in RAM, and the
 * Doppler loop that retunes receive and the split TX frequency. PMR-171 only. */
#ifndef PMR171_SAT_GLUE_H
#define PMR171_SAT_GLUE_H
#include <stdint.h>

struct oproto_msg;

/* SAT_SET: 0, or the core's reason (sat_err negated) and nothing changed */
uint8_t     Pmr171Sat_Set(uint8_t slot, const uint8_t *name, uint8_t name_len, const uint8_t *l1, const uint8_t *l2);
void        Pmr171Sat_Clear(uint8_t slot);       /* a slot, or OPROTO_SAT_ALL */
/* SAT_CTL: action 0 stops, 1 tracks slot; pos 1 keeps the app's position for when there is no fix */
void        Pmr171Sat_Ctl(uint8_t action, uint8_t slot, uint32_t down_hz, uint32_t up_hz,
                          uint8_t pos, int32_t lat_e7, int32_t lon_e7, int32_t alt_dm);
void        Pmr171Sat_List(struct oproto_msg *a);   /* SAT_LIST of every slot */
void        Pmr171Sat_State(struct oproto_msg *a);  /* SAT_STATE now */
/* main loop: every 250 ms while tracking; a refusal's words for the strip, else NULL */
const char *Pmr171Sat_Tick(uint32_t ms);
uint8_t     Pmr171Sat_On(void);
void        Pmr171Sat_Menu(uint8_t on);              /* SAT TRACK: off stops, on resumes the last satellite */
uint8_t     Pmr171Sat_Count(void);                   /* SAT LIST: the stored sets */
void        Pmr171Sat_RowText(uint8_t row, char *buf, uint8_t n);   /* the row'th set and its next pass */
void        Pmr171Sat_Pick(uint8_t row);             /* track the row'th set, as SAT_CTL does */

#endif
