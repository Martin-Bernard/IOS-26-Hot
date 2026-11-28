/*
 * heure: the phone's clock from the network, kept across boots (davinci heure1).
 *
 * The PM8150/PM6150 RTC is read-only for the apps processor (Android: qcom,qpnp-rtc-write = 0, it keeps an offset in
 * a file); XNU's calendar at boot = RTC + boot-arg sweetrtcoff (0 when absent: 1970). iOS's timed never asks a time
 * server on this port (bridge counters: NTP 0/0 in every boot of 28/11), so the clock was never set by the network.
 * wland does it:
 *   - at start: RTC offset saved on disk (HEURE_FILE) -> settimeofday(now + saved - sweetrtcoff of this boot);
 *   - once the network answers: SNTP (time.apple.com, then other servers, literal addresses last) -> settimeofday,
 *     then the RTC offset (= real time - RTC) saved to HEURE_FILE for the next boots; again every 6 h.
 * Lines "HEURE: ..." (no personal data). Off: boot-arg davinciheure=0 (nothing set, nothing asked).
 */
#ifndef HEURE_H
#define HEURE_H
#include <stddef.h>
#include <stdint.h>

/* at wland start (auto): saved offset applied, NTP thread started */
void heure_start(void);
/* from the link's idle hook (main thread): hands a fresh NTP time to gnss.c (UTC injection into the GNSS engine) */
void heure_poll(void);

/* pure helpers (host test) */
/* an SNTP answer: 0 = valid, then theta = clock offset (s, server - us), delta = round trip (s); t1/t4 = our send and
 * receive times as NTP 64-bit timestamps; `sent` = the transmit timestamp we put in the request (echoed as origin) */
int heure_ntp_answer(const uint8_t *p, size_t n, uint64_t sent, uint64_t t1, uint64_t t4, double *theta,
		     double *delta, int *stratum);
/* the saved file's text -> offset (0 = valid) */
int heure_parse_saved(const char *text, double *rtcoff);
/* boot-args -> sweetrtcoff (0 when absent) */
double heure_bootarg_off(const char *args);

#endif
