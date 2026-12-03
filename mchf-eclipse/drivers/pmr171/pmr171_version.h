/* The firmware's name on the start-up screen, in the menu's Firmware row and in HELLO_ACK: the release name
 * tools/release-version.sh writes into pmr171_release.h, or, in a build with no release set ("dev"), "dev-"
 * and the fork's commit from the Makefile (plain "dev" when the build had no git at hand). */
#ifndef PMR171_VERSION_H
#define PMR171_VERSION_H
#ifdef PMR171_BOARD
#include <string.h>
#include "pmr171_release.h"
#ifndef PMR171_FORK_COMMIT
#define PMR171_FORK_COMMIT ""
#endif
static inline const char *Pmr171_FirmwareName(void)
{
    if (strcmp(PMR171_RELEASE_NAME, "dev") != 0 || !PMR171_FORK_COMMIT[0]) { return PMR171_RELEASE_NAME; }
    return "dev-" PMR171_FORK_COMMIT;
}
#endif
#endif
