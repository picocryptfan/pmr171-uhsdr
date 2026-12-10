/* Written by tools/release-version.sh: the release name the radio and the HELLO reply show. */
#ifndef PMR171_RELEASE_H
#define PMR171_RELEASE_H
#ifdef PMR171_BOARD
#define PMR171_RELEASE_NAME "1.0-beta1-test.10"
#define PMR171_FIRMWARE_TITLE "OpenPMR"   /* the boot screen's title: the firmware's name */
#define PMR171_PROJECT_URL "github.com/picocryptfan/openpmr"   /* the boot screen's link */
#define PMR171_TX_LOCK_DEFAULT 1   /* TX Lock's default when the store holds none: 1 in a tester build (the owner, 4 Dec 2026), else 0 */
#endif
#endif
