/*
 * Host test of heure.c (davinci heure1): SNTP answer checks and clock offset, saved-offset parsing, boot-arg parsing.
 * Build: cc -O1 -Wall -Wextra -Werror -DHEURE_TEST -o /tmp/test-heure test-heure.c heure.c -lm
 * Prints HEURE_TEST_OK at the end (the CI greps it).
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "heure.h"

uint64_t link_ms(void) { return 0; }

static void put64(uint8_t *p, uint64_t v)
{
	for (int i = 0; i < 8; i++)
		p[i] = (uint8_t)(v >> (56 - 8 * i));
}

static uint64_t ntp(double unix_s)
{
	double s = unix_s + 2208988800.0;
	return (uint64_t)floor(s) << 32 | (uint64_t)((s - floor(s)) * 4294967296.0);
}

int main(void)
{
	/* our clock 1970 + 1 h (a boot without sweetrtcoff); the server says 2026-11-28 20:00:00 UTC */
	double us = 3600.0, real = 1795896000.0;
	uint64_t t1 = ntp(us), t4 = ntp(us + 0.040);			/* 40 ms round trip */
	uint8_t a[48];
	memset(a, 0, sizeof(a));
	a[0] = 0x24;							/* LI 0, v4, mode 4 */
	a[1] = 1;							/* stratum 1 */
	put64(a + 24, t1);
	put64(a + 32, ntp(real + 0.015));				/* T2 */
	put64(a + 40, ntp(real + 0.016));				/* T3 */
	double th = 0, de = 0;
	int st = 0;
	assert(heure_ntp_answer(a, sizeof(a), t1, t1, t4, &th, &de, &st) == 0);
	assert(st == 1);
	assert(fabs(th - (real - us - 0.0045)) < 0.002);		/* ((T2-t1)+(T3-t4))/2 */
	assert(fabs(de - 0.039) < 0.002);
	printf("HEURE test: offset %+.3f s, round trip %.0f ms\n", th - (real - us), de * 1000.0);
	/* refused: not our answer, client mode, unsynchronised, stratum 0 (kiss of death), short, 1999 */
	assert(heure_ntp_answer(a, sizeof(a), t1 + 1, t1, t4, &th, &de, &st) == -3);
	assert(heure_ntp_answer(a, 40, t1, t1, t4, &th, &de, &st) == -1);
	a[0] = 0x23;
	assert(heure_ntp_answer(a, sizeof(a), t1, t1, t4, &th, &de, &st) == -2);
	a[0] = 0xE4;
	assert(heure_ntp_answer(a, sizeof(a), t1, t1, t4, &th, &de, &st) == -2);
	a[0] = 0x24;
	a[1] = 0;
	assert(heure_ntp_answer(a, sizeof(a), t1, t1, t4, &th, &de, &st) == -2);
	a[1] = 2;
	put64(a + 40, ntp(946684800.0));
	assert(heure_ntp_answer(a, sizeof(a), t1, t1, t4, &th, &de, &st) == -5);
	/* the saved file */
	double o = 0;
	assert(heure_parse_saved("rtcoff 1795800893.250\nset 2026-11-28 20:00:00 UTC = 21:00:00 CET\nby time.apple.com\n", &o) == 0);
	assert(o == 1795800893.25);
	assert(heure_parse_saved("rtcoff 12\n", &o) == -1);
	assert(heure_parse_saved("rtcoff x\n", &o) == -1);
	assert(heure_parse_saved("", &o) == -1);
	/* boot-args */
	assert(heure_bootarg_off("debug=0xc sweetrtcoff=1795800893 davincidim=2") == 1795800893.0);
	assert(heure_bootarg_off("debug=0xc xsweetrtcoff=5 davincidim=2") == 0.0);
	assert(heure_bootarg_off("debug=0xc") == 0.0);
	/* the clock moved at the next boot: saved - sweetrtcoff of that boot */
	assert(1795800893.25 - heure_bootarg_off("a=1") == 1795800893.25);
	assert(fabs(1795800893.25 - heure_bootarg_off("sweetrtcoff=1795800893")) < 0.3);
	printf("HEURE_TEST_OK\n");
	return 0;
}
