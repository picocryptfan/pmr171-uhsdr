/* Host test of pmr171_flash_guard.h: cc -I. pmr171_flash_guard_test.c && ./a.out */
#include <stdbool.h>
#include <stdio.h>
#include "pmr171_flash_guard.h"

static int fails, checks;
static void expect(int got, bool want, const char *what, uint32_t a, uint32_t b)
{
    checks++;
    if ((got != 0) != want) { fails++; printf("FAIL %s 0x%08x 0x%x: got %d\n", what, a, b, got); }
}

int main(void)
{
    static const struct { uint32_t addr, len; bool ok; } w[] = {
        { 0x08000000, 32, false },          /* sector 0: bootloader */
        { 0x0801FFE0, 32, false },
        { 0x0801FFE0, 64, false },          /* crosses into nothing allowed */
        { 0x08020000, 32, false },          /* sector 1: the app */
        { 0x0813FFE0, 32, false },          /* sector 9 */
        { 0x0813FFE0, 64, false },          /* straddles 9 and 10 */
        { 0x08140000, 32, false },          /* sector 10: the old settings page, read only */
        { 0x08160000, 0x20000, false },     /* sector 11, whole */
        { 0x08140000, 0x80000, false },     /* sectors 10-13, whole */
        { 0x0817FFE0, 64, false },          /* straddles 11 and 12 */
        { 0x08180000, 32, true },           /* sector 12 */
        { 0x081A0000, 0x20000, true },      /* sector 13, whole */
        { 0x08180000, 0x40000, true },      /* sectors 12-13, whole */
        { 0x081BFFE0, 32, true },           /* last word of 13 */
        { 0x081BFFE0, 64, false },          /* straddles 13 and 14 */
        { 0x08180000, 0x40020, false },     /* runs into 14 */
        { 0x081C0000, 32, false },          /* sector 14: calibration */
        { 0x081FFFE0, 32, false },          /* sector 15 */
        { 0x08140000, 0, false },           /* empty */
        { 0xFFFFFFE0, 32, false },          /* wraps */
        { 0x08150000, 0xFFFFFFFF, false },  /* length overflow */
    };
    for (unsigned i = 0; i < sizeof w / sizeof w[0]; i++)
        expect(pmr171_flash_writable(w[i].addr, w[i].len), w[i].ok, "write", w[i].addr, w[i].len);
    for (uint32_t s = 0; s < 40; s++)
        expect(pmr171_flash_sector_writable(s), s >= 12 && s <= 13, "sector", s, 0);
    expect(pmr171_flash_sector_writable(0xFFFFFFFF), false, "sector", 0xFFFFFFFF, 0);
    expect(pmr171_flash_sector_writable(0x8000), false, "sector", 0x8000, 0); /* wraps to sector 0 if unchecked */
    printf("flash guard: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
