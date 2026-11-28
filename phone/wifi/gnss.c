/*
 * gnss.c - wland's client of the modem's GNSS engine (QMI LOC, service 0x10), davinci gps1.
 *
 * On SM7150 the GNSS engine lives in the MPSS that wland already boots for the Wi-Fi, and answers QMI LOC over
 * QRTR. Same conversation as gpsd's Qualcomm driver (github.com/andersson/gpsd driver_pds.c: Register Events 0x21
 * with a u64 mask in TLV 1, Start 0x22 with session id 1 in TLV 1, NMEA indication 0x26 whose TLV 1 is the
 * sentence) and as `qmicli --loc-*` (libqmi data/qmi-service-loc.json for ids and TLVs, qmi-enums-loc.h):
 *   0x21 Register Events     TLV 1 u64 mask                                 -> response
 *   0x3B Get Engine Lock                                                    -> response + indication (TLV 0x10 u32)
 *   0x3A Set Engine Lock     TLV 1 u32 1 = none (only if the engine is locked)
 *   0x4A Set Operation Mode  TLV 1 u32 4 = standalone (no SUPL server: no mobile data on this phone)
 *   0x3F Get NMEA Types                                                     -> indication (TLV 0x10 u32 mask)
 *   0x22 Start               TLV 1 u8 session 1, 0x10 u32 1 periodic, 0x12 u32 1 intermediate reports, 0x13 u32 1000 ms
 * then the indications 0x24 position report, 0x25 satellites (GNSS SV info), 0x26 NMEA, 0x2B engine state,
 * 0x2C fix session state. Each request waits 5 s at most; only Start is retried (every 30 s, 6 times).
 *
 * Lines: "GPS: ..." in wland.log; wland.c mirrors them on the console (wlandcons, own budget). Milestones once, then
 * a summary every 30 s for 10 min and every 2 min after.
 * PRIVACY: never a precise position anywhere (console, wland.log): latitude/longitude are printed rounded to 0.1
 * degree (a town), altitude to 10 m, and the raw GGA/RMC sentences are never printed. The full fix stays in memory
 * (gnss_last_fix) for a later feeder to iOS.
 * Off: file /var/local/gnss.off or boot-arg davincigps=0 (then nothing is sent to the LOC service).
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#ifdef __APPLE__
#include <sys/sysctl.h>
#endif
#include "gnss.h"
#include "link.h"
#include "qmi.h"

#define LOC_REG_EVENTS		0x21
#define LOC_START		0x22
#define LOC_POSITION_IND	0x24
#define LOC_SV_INFO_IND		0x25
#define LOC_NMEA_IND		0x26
#define LOC_ENGINE_STATE_IND	0x2B
#define LOC_FIX_SESSION_IND	0x2C
#define LOC_SET_ENGINE_LOCK	0x3A
#define LOC_GET_ENGINE_LOCK	0x3B
#define LOC_GET_NMEA_TYPES	0x3F
#define LOC_SET_OP_MODE		0x4A

#define EV_POSITION	(1ull << 0)
#define EV_SV_INFO	(1ull << 1)
#define EV_NMEA		(1ull << 2)
#define EV_ENGINE	(1ull << 7)
#define EV_SESSION	(1ull << 8)

#ifndef GNSS_OFF_FILE
#define GNSS_OFF_FILE	"/var/local/gnss.off"
#endif

struct gnss_fix gnss_last_fix;

static int off = -1;			/* -1: not read yet */
static int found;
static uint32_t loc_node, loc_port, loc_instance;
static uint64_t t_found;

enum { S_REG, S_GETLOCK, S_SETLOCK, S_OPMODE, S_NMEA, S_START, S_RUN, S_GAVEUP };
static const struct { uint16_t id; int ind; const char *what; } steps[] = {
	[S_REG] = { LOC_REG_EVENTS, 0, "register events (position, satellites, NMEA, engine, session)" },
	[S_GETLOCK] = { LOC_GET_ENGINE_LOCK, 1, "get engine lock" },
	[S_SETLOCK] = { LOC_SET_ENGINE_LOCK, 1, "unlock the engine (lock none)" },
	[S_OPMODE] = { LOC_SET_OP_MODE, 1, "set operation mode standalone" },
	[S_NMEA] = { LOC_GET_NMEA_TYPES, 1, "get NMEA types" },
	[S_START] = { LOC_START, 0, "start session 1 (periodic 1 s, intermediate reports)" },
};
static int step = S_REG, phase;		/* phase 0: to send, 1: waiting for the response, 2: for the indication */
static uint16_t txn_next = 1, cur_txn;
static uint64_t deadline, next_start;
static int start_tries, lock_type = -1, ind_early;

/* what the engine said */
static unsigned sv_inds, sv_listed, sv_heard, sv_by_sys[5];	/* GPS, GLO, GAL, BDS, other */
static char sv_best[48];
static uint64_t t_first_sv, t_first_nmea, t_first_fix, t_last_fix, t_session;
static unsigned nm_total, nm_gga, nm_rmc, nm_gsv, nm_gsa, nm_other;
static int gga_q = -1, gga_sats = -1, gsa_fix = -1;
static float gga_hdop = -1;
static char rmc_status = '-';
static int utc_said;
static struct { unsigned in_view, acc, heard; } gsv[6];	/* GP GL GA GB/BD GQ other */
static unsigned pos_reports, pos_by_status[9];
static int fix_now, last_bad_status = -1, engine_state = -1;
static uint16_t other_ids[8];
static unsigned other_count;

/* services announced by the modem (diagnosis) */
static uint32_t svc_list[64];
static unsigned svc_count;
static int svc_said, none_said;

static void say(const char *fmt, ...)
{
	char l[200];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(l, sizeof(l), fmt, ap);
	va_end(ap);
	printf("[%6llu] GPS: %s\n", (unsigned long long)link_ms(), l);
}

static double secs_since(uint64_t t)
{
	return (double)(link_ms() - t) / 1000.0;
}

static const char *status_name(uint32_t s)
{
	static const char *const n[] = { "success", "in progress", "general failure", "timeout", "user ended",
					 "bad parameter", "phone offline", "engine locked" };
	return s < 8 ? n[s] : "?";
}

static const char *ind_status_name(uint32_t s)
{
	static const char *const n[] = { "ok", "general failure", "unsupported", "invalid parameter", "engine busy",
					 "phone offline", "timeout" };
	return s < 7 ? n[s] : "?";
}

/* a position, rounded to 0.1 degree: never more precise than a town */
static void coarse(char *o, size_t n, double lat, double lon)
{
	snprintf(o, n, "~%.1f%c %.1f%c", fabs(lat), lat >= 0 ? 'N' : 'S', fabs(lon), lon >= 0 ? 'E' : 'W');
}

static void read_off(void)
{
	off = access(GNSS_OFF_FILE, F_OK) == 0;
#ifdef __APPLE__
	char args[1024] = "";
	size_t n = sizeof(args) - 1;
	if (!sysctlbyname("kern.bootargs", args, &n, NULL, 0) && strstr(args, "davincigps=0"))
		off = 2;
#endif
}

static void send_step(void)
{
	struct qmi_buf q;
	ind_early = 0;
	cur_txn = txn_next++;
	if (!txn_next)
		txn_next = 1;
	qmi_start(&q, QMI_REQUEST, cur_txn, steps[step].id);
	switch (step) {
	case S_REG:
		qmi_tlv_u64(&q, 1, EV_POSITION | EV_SV_INFO | EV_NMEA | EV_ENGINE | EV_SESSION);
		break;
	case S_SETLOCK:
		qmi_tlv_u32(&q, 1, 1);
		break;
	case S_OPMODE:
		qmi_tlv_u32(&q, 1, 4);
		break;
	case S_START:
		qmi_tlv_u8(&q, 1, 1);
		qmi_tlv_u32(&q, 0x10, 1);
		qmi_tlv_u32(&q, 0x12, 1);
		qmi_tlv_u32(&q, 0x13, 1000);
		break;
	default:
		break;
	}
	size_t len = qmi_finish(&q);
	int r = len ? qrtr_send(QRTR_TYPE_DATA, GNSS_PORT, loc_node, loc_port, q.b, (uint32_t)len) : -1;
	printf("[%6llu] gnss: > msg %#x txn %u (%zu bytes) to %u:%x -> %d\n", (unsigned long long)link_ms(),
	       steps[step].id, cur_txn, len, loc_node, loc_port, r);
	phase = 1;
	deadline = link_ms() + 5000;
	if (r) {
		say("%s: send failed (%d)", steps[step].what, r);
		deadline = link_ms();		/* the timeout path moves on */
	}
}

static void next_step(void)
{
	phase = 0;
	if (step == S_GETLOCK)
		step = lock_type > 1 ? S_SETLOCK : S_OPMODE;
	else
		step++;
}

static void start_failed(const char *why)
{
	start_tries++;
	phase = 0;
	if (start_tries >= 6) {
		say("start session 1 failed %d times (%s): giving up until the LOC service comes back", start_tries, why);
		step = S_GAVEUP;
		return;
	}
	next_start = link_ms() + 30000;
	say("start session 1 failed (%s), try %d: again in 30 s", why, start_tries);
}

static void session_started(void)
{
	step = S_RUN;
	phase = 0;
	t_session = link_ms();
	say("start session 1 -> ok, %.1f s after the LOC service: listening (satellites, NMEA, fix)", secs_since(t_found));
}

void gnss_on_server(uint32_t cmd, uint32_t service, uint32_t instance, uint32_t node, uint32_t port)
{
	if (node == QRTR_NODE_APPS)
		return;
	if (cmd == QRTR_TYPE_NEW_SERVER) {
		unsigned i;
		for (i = 0; i < svc_count && svc_list[i] != service; i++)
			;
		if (i == svc_count && svc_count < sizeof(svc_list) / sizeof(svc_list[0]))
			svc_list[svc_count++] = service;
	}
	if (service != GNSS_SERVICE)
		return;
	if (cmd == QRTR_TYPE_NEW_SERVER && !found) {
		found = 1;
		loc_node = node;
		loc_port = port;
		loc_instance = instance;
		t_found = link_ms();
		step = S_REG;
		phase = 0;
		start_tries = 0;
		lock_type = -1;
		next_start = 0;
		say("LOC service (QMI 0x10, version %u, instance %u) at %u:%x, %.1f s after the modem link",
		    instance & 0xff, instance >> 8, node, port, (double)t_found / 1000.0);
	} else if (cmd == QRTR_TYPE_DEL_SERVER && found && node == loc_node && port == loc_port) {
		found = 0;
		fix_now = 0;
		say("LOC service gone (modem restart?): waiting for it again");
	}
}

static void on_response(const struct qmi_msg *m)
{
	if (step >= S_RUN || phase != 1 || m->txn != cur_txn || m->id != steps[step].id) {
		printf("gnss: response msg %#x txn %u not awaited (step %d phase %d)\n", m->id, m->txn, step, phase);
		return;
	}
	uint16_t l = 0, res = 0xffff, err = 0xffff;
	const uint8_t *r = qmi_get(m, 2, &l);
	if (r && l >= 4) {
		memcpy(&res, r, 2);
		memcpy(&err, r + 2, 2);
	}
	if (res != 0) {
		say("%s -> QMI error %#x (result %u)", steps[step].what, err, res);
		if (step == S_START)
			start_failed("QMI error");
		else
			next_step();
		return;
	}
	if (steps[step].ind && ind_early) {	/* its indication came before the response */
		next_step();
		return;
	}
	if (steps[step].ind) {
		phase = 2;
		deadline = link_ms() + 5000;
		return;
	}
	if (step == S_START) {
		session_started();
		return;
	}
	say("%s -> ok", steps[step].what);
	next_step();
}

/* the answer of a request that comes as an indication (status in TLV 1) */
static void on_step_ind(const struct qmi_msg *m)
{
	uint32_t st = 0xffffffffu, v = 0;
	qmi_get_u32(m, 1, &st);
	int have = qmi_get_u32(m, 0x10, &v) == 0;
	if (m->id == LOC_GET_ENGINE_LOCK) {
		static const char *const ln[] = { "?", "none", "MI (mobile-initiated sessions locked)",
						  "MT (network-initiated sessions locked)", "all" };
		if (have)
			lock_type = (int)v;
		say("engine lock: %s (%s)", have ? ln[v < 5 ? v : 0] : "not said", ind_status_name(st));
	} else if (m->id == LOC_GET_NMEA_TYPES) {
		static const char *const nn[] = { "GGA", "RMC", "GSV", "GSA", "VTG", "PQXFI", "PSTIS", "GLGSV", "GNGSA",
						  "GNGNS", "GARMC", "GAGSV", "GAGSA", "GAVTG", "GAGGA" };
		char names[100] = "";
		size_t o = 0;
		for (unsigned b = 0; have && b < sizeof(nn) / sizeof(nn[0]) && o < sizeof(names) - 8; b++)
			if (v & (1u << b))
				o += (size_t)snprintf(names + o, sizeof(names) - o, "%s%s", o ? " " : "", nn[b]);
		if (have)
			say("modem NMEA types %#x (%s%s) (%s)", v, names, v >> 15 ? " +more" : "", ind_status_name(st));
		else
			say("modem NMEA types not said (%s)", ind_status_name(st));
	} else {
		say("%s -> %s", step < S_RUN && steps[step].id == m->id ? steps[step].what : "request", ind_status_name(st));
	}
	if (step < S_RUN && m->id == steps[step].id) {
		if (phase == 2)
			next_step();
		else if (phase == 1)
			ind_early = 1;
	}
}

static int sys_index(uint32_t sys)
{
	switch (sys) {
	case 1: return 0;		/* GPS */
	case 5: return 1;		/* GLONASS */
	case 2: return 2;		/* Galileo */
	case 4: case 6: return 3;	/* COMPASS / BeiDou */
	default: return 4;		/* SBAS, QZSS, NavIC, ... */
	}
}

static void on_sv_info(const struct qmi_msg *m)
{
	static const char letter[] = { 'G', 'R', 'E', 'C', 'S' };
	uint16_t l = 0;
	const uint8_t *p = qmi_get(m, 0x10, &l);
	sv_inds++;
	unsigned n = p && l >= 1 ? p[0] : 0;
	if (n && 1u + n * 28u > l)
		n = (l - 1u) / 28u;
	struct { int sys; unsigned id; float snr; } best[4];
	memset(best, 0, sizeof(best));
	unsigned heard = 0, by[5] = { 0 };
	for (unsigned i = 0; i < n; i++) {
		const uint8_t *e = p + 1 + i * 28;	/* valid u32, system u32, id u16, health u8, status u32, nav u8, elev f, az f, snr f */
		uint32_t valid, sys;
		uint16_t id;
		float snr;
		memcpy(&valid, e, 4);
		memcpy(&sys, e + 4, 4);
		memcpy(&id, e + 8, 2);
		memcpy(&snr, e + 24, 4);
		if (!(valid & (1u << 7)) || !(snr > 0.f) || snr > 99.f)
			continue;
		heard++;
		int s = sys_index(sys);
		by[s]++;
		for (int k = 0; k < 4; k++)
			if (snr > best[k].snr) {
				memmove(best + k + 1, best + k, sizeof(best[0]) * (size_t)(3 - k));
				best[k].sys = s;
				best[k].id = id;
				best[k].snr = snr;
				break;
			}
	}
	sv_listed = n;
	sv_heard = heard;
	memcpy(sv_by_sys, by, sizeof(by));
	size_t o = 0;
	sv_best[0] = 0;
	for (int k = 0; k < 4 && best[k].snr > 0.f && o < sizeof(sv_best) - 12; k++)
		o += (size_t)snprintf(sv_best + o, sizeof(sv_best) - o, "%s%c%u:%.0f", k ? " " : "", letter[best[k].sys],
				      best[k].id, best[k].snr);
	if (heard && !t_first_sv) {
		t_first_sv = link_ms();
		say("FIRST SATELLITES heard %.0f s after the session start: %u of %u listed, best %s dB-Hz", secs_since(t_session),
		    heard, n, sv_best);
	}
}

/* ddmm.mmmm + hemisphere -> degrees (memory only) */
static double nmea_deg(const char *v, const char *h)
{
	double x = atof(v);
	double d = floor(x / 100.0);
	d += (x - d * 100.0) / 60.0;
	return h[0] == 'S' || h[0] == 'W' ? -d : d;
}

static void on_sentence(const char *s)
{
	char b[120];
	size_t n = strcspn(s, "*\r\n");
	if (n >= sizeof(b) || n < 6)
		return;
	memcpy(b, s, n);
	b[n] = 0;
	char *f[32];
	int nf = 0;
	for (char *p = b; nf < 32;) {
		f[nf++] = p;
		char *c = strchr(p, ',');
		if (!c)
			break;
		*c = 0;
		p = c + 1;
	}
	if (strlen(f[0]) < 6)
		return;
	const char *type = f[0] + 3, *talk = f[0] + 1;
	nm_total++;
	if (!t_first_nmea) {
		t_first_nmea = link_ms();
		say("first NMEA %.0f s after the session start: %.5s", secs_since(t_session), f[0] + 1);
	}
	if (!strcmp(type, "GGA") && nf >= 10) {
		nm_gga++;
		gga_q = atoi(f[6]);
		gga_sats = atoi(f[7]);
		gga_hdop = f[8][0] ? (float)atof(f[8]) : -1.f;
		if (gga_q > 0 && f[2][0] && f[4][0] && !gnss_last_fix.valid) {
			/* NMEA fix before any position report: keep it in memory, print it rounded once */
			static int said;
			if (!said) {
				char c[48];
				said = 1;
				coarse(c, sizeof(c), nmea_deg(f[2], f[3]), nmea_deg(f[4], f[5]));
				say("GGA fix quality %d, %d satellites, %s (rounded to 0.1 deg)", gga_q, gga_sats, c);
			}
		}
	} else if (!strcmp(type, "RMC") && nf >= 10) {
		nm_rmc++;
		rmc_status = f[2][0] ? f[2][0] : '-';
		if (!utc_said && strlen(f[1]) >= 6 && strlen(f[9]) == 6) {
			const char *t = f[1], *d = f[9];
			time_t now = time(NULL);
			struct tm g;
			char ph[32] = "?";
			if (gmtime_r(&now, &g))
				strftime(ph, sizeof(ph), "%Y-%m-%d %H:%M:%S", &g);
			utc_said = 1;
			say("UTC in the modem's RMC (status %c%s): 20%.2s-%.2s-%.2s %.2s:%.2s:%.2s; phone clock %s UTC", rmc_status,
			    rmc_status == 'A' ? ", from a fix" : ": not from a fix", d + 4, d + 2, d, t, t + 2, t + 4, ph);
		}
	} else if (!strcmp(type, "GSV") && nf >= 4) {
		nm_gsv++;
		int k = !strncmp(talk, "GP", 2) ? 0 : !strncmp(talk, "GL", 2) ? 1 : !strncmp(talk, "GA", 2) ? 2 :
			(!strncmp(talk, "GB", 2) || !strncmp(talk, "BD", 2)) ? 3 : !strncmp(talk, "GQ", 2) ? 4 : 5;
		int total = atoi(f[1]), num = atoi(f[2]);
		gsv[k].in_view = (unsigned)atoi(f[3]);
		if (num == 1)
			gsv[k].acc = 0;
		for (int i = 4; i + 3 < nf; i += 4)
			if (f[i + 3][0] && atoi(f[i + 3]) > 0)
				gsv[k].acc++;
		if (num == total)
			gsv[k].heard = gsv[k].acc;
	} else if (!strcmp(type, "GSA") && nf >= 3) {
		nm_gsa++;
		gsa_fix = atoi(f[2]);
	} else {
		nm_other++;
	}
}

static void on_nmea(const struct qmi_msg *m)
{
	uint16_t l = 0;
	const uint8_t *p = qmi_get(m, 1, &l);
	if (!p)
		return;
	char s[512];
	size_t n = l < sizeof(s) - 1 ? l : sizeof(s) - 1;
	memcpy(s, p, n);
	s[n] = 0;
	for (char *q = strchr(s, '$'); q; q = strchr(q + 1, '$'))
		on_sentence(q);
}

static void on_position(const struct qmi_msg *m)
{
	uint32_t st = 0xff;
	qmi_get_u32(m, 1, &st);
	pos_reports++;
	pos_by_status[st < 8 ? st : 8]++;
	uint16_t l1 = 0, l2 = 0, l = 0;
	const uint8_t *plat = qmi_get(m, 0x10, &l1), *plon = qmi_get(m, 0x11, &l2), *p;
	if (st != 0 || !plat || !plon || l1 < 8 || l2 < 8) {
		if (st >= 2 && (int)st != last_bad_status) {
			last_bad_status = (int)st;
			say("position report: session status %u (%s)", st, status_name(st));
		}
		return;
	}
	struct gnss_fix x;
	memset(&x, 0, sizeof(x));
	memcpy(&x.lat, plat, 8);
	memcpy(&x.lon, plon, 8);
	x.hunc_m = -1.f;
	x.alt_m = NAN;
	if ((p = qmi_get(m, 0x12, &l)) && l >= 4)
		memcpy(&x.hunc_m, p, 4);
	if (((p = qmi_get(m, 0x1B, &l)) && l >= 4) || ((p = qmi_get(m, 0x1A, &l)) && l >= 4))
		memcpy(&x.alt_m, p, 4);
	if ((p = qmi_get(m, 0x18, &l)) && l >= 4)
		memcpy(&x.speed_mps, p, 4);
	if ((p = qmi_get(m, 0x20, &l)) && l >= 4)
		memcpy(&x.heading_deg, p, 4);
	if ((p = qmi_get(m, 0x25, &l)) && l >= 8)
		memcpy(&x.utc_ms, p, 8);
	if ((p = qmi_get(m, 0x2C, &l)) && l >= 1)
		x.sats_used = p[0];
	if (!(x.lat >= -90.0 && x.lat <= 90.0 && x.lon >= -180.0 && x.lon <= 180.0))
		return;
	x.valid = 1;
	x.at_ms = link_ms();
	gnss_last_fix = x;
	t_last_fix = x.at_ms;
	last_bad_status = -1;
	if (!fix_now || !t_first_fix) {
		char c[48], u[40] = "";
		coarse(c, sizeof(c), x.lat, x.lon);
		if (x.utc_ms) {
			time_t t = (time_t)(x.utc_ms / 1000);
			struct tm g;
			if (gmtime_r(&t, &g))
				strftime(u, sizeof(u), ", UTC %Y-%m-%d %H:%M:%S", &g);
		}
		say("%s %.0f s after the session start: %s (rounded to 0.1 deg) +-%.0f m, alt %.0f m, %u satellites used%s",
		    t_first_fix ? "FIX again" : "FIRST FIX", secs_since(t_session), c, (double)x.hunc_m,
		    isnan(x.alt_m) ? -1.0 : round((double)x.alt_m / 10.0) * 10.0, x.sats_used, u);
		if (!t_first_fix)
			t_first_fix = x.at_ms;
	}
	fix_now = 1;
}

static void on_other_ind(const struct qmi_msg *m)
{
	uint32_t v = 0;
	if (m->id == LOC_ENGINE_STATE_IND) {
		if (!qmi_get_u32(m, 1, &v) && (int)v != engine_state) {
			engine_state = (int)v;
			say("engine %s", v == 1 ? "ON" : v == 2 ? "off" : "state ?");
		}
		return;
	}
	if (m->id == LOC_FIX_SESSION_IND) {
		uint8_t sid = 0;
		qmi_get_u32(m, 1, &v);
		qmi_get_u8(m, 0x10, &sid);
		say("fix session %u %s", sid, v == 1 ? "started" : v == 2 ? "finished" : "state ?");
		return;
	}
	unsigned i;
	for (i = 0; i < other_count && other_ids[i] != m->id; i++)
		;
	if (i == other_count && other_count < sizeof(other_ids) / sizeof(other_ids[0])) {
		other_ids[other_count++] = m->id;
		say("indication %#x (%u bytes) not handled", m->id, m->len);
		qmi_dump(m);
	}
}

void gnss_handle(const struct qrtr_hdr *h, const uint8_t *d, uint32_t n)
{
	struct qmi_msg m;
	if (qmi_parse(d, n, &m))
		return;
	if (!found || h->src_node != loc_node || h->src_port != loc_port) {
		printf("gnss: %u bytes from %u:%x (not the LOC service)\n", n, h->src_node, h->src_port);
		return;
	}
	if (m.type == QMI_RESPONSE) {
		on_response(&m);
		return;
	}
	if (m.type != QMI_INDICATION)
		return;
	switch (m.id) {
	case LOC_NMEA_IND:
		on_nmea(&m);
		break;
	case LOC_SV_INFO_IND:
		on_sv_info(&m);
		break;
	case LOC_POSITION_IND:
		on_position(&m);
		break;
	case LOC_GET_ENGINE_LOCK:
	case LOC_SET_ENGINE_LOCK:
	case LOC_SET_OP_MODE:
	case LOC_GET_NMEA_TYPES:
		on_step_ind(&m);
		break;
	default:
		on_other_ind(&m);
		break;
	}
}

static void summary(uint64_t now)
{
	unsigned el = (unsigned)((now - t_session) / 1000);
	unsigned inview = 0, gheard = 0;
	for (int k = 0; k < 6; k++) {
		inview += gsv[k].in_view;
		gheard += gsv[k].heard;
	}
	say("+%u s sky: %u heard of %u listed (GPS %u GLO %u GAL %u BDS %u other %u)%s%s; GSV %u in view, %u heard",
	    el, sv_heard, sv_listed, sv_by_sys[0], sv_by_sys[1], sv_by_sys[2], sv_by_sys[3], sv_by_sys[4],
	    sv_best[0] ? ", best " : "", sv_best, inview, gheard);
	char fx[64] = "no fix";
	if (fix_now && gnss_last_fix.valid) {
		char c[40];
		coarse(c, sizeof(c), gnss_last_fix.lat, gnss_last_fix.lon);
		snprintf(fx, sizeof(fx), "FIX %s +-%.0f m %u used", c, (double)gnss_last_fix.hunc_m, gnss_last_fix.sats_used);
	}
	say("+%u s NMEA %u (GSV %u), GGA q%d %d sats hdop %.1f, RMC %c, GSA %d; reports %u (%u ok); %s", el, nm_total,
	    nm_gsv, gga_q, gga_sats, (double)gga_hdop, rmc_status, gsa_fix, pos_reports, pos_by_status[0], fx);
}

void gnss_poll(void)
{
	uint64_t now = link_ms();
	if (off < 0) {
		read_off();
		if (off)
			say("off (%s): the LOC service is left alone", off == 2 ? "boot-arg davincigps=0" : GNSS_OFF_FILE);
	}
	if (!svc_said && now >= 60000) {
		char l[140];
		size_t o = 0;
		svc_said = 1;
		for (unsigned i = 0; i < svc_count && o < sizeof(l) - 8; i++)
			o += (size_t)snprintf(l + o, sizeof(l) - o, "%s%#x", i ? " " : "", svc_list[i]);
		say("modem QMI services at +60 s (%u): %s", svc_count, svc_count ? l : "none");
	}
	if (!found) {
		if (!none_said && now >= 120000) {
			none_said = 1;
			say("no LOC service (QMI 0x10) from the modem 120 s after the link: no GNSS session");
		}
		return;
	}
	if (off)
		return;
	if (step < S_RUN) {
		if (phase == 0) {
			if (step == S_START && next_start && now < next_start)
				return;
			send_step();
		} else if (now >= deadline) {
			say("%s: no %s in 5 s", steps[step].what, phase == 1 ? "answer" : "indication");
			if (step == S_START)
				start_failed("no answer");
			else
				next_step();
		}
		return;
	}
	if (step != S_RUN)
		return;
	if (fix_now && now - t_last_fix > 10000) {
		fix_now = 0;
		say("fix lost (no position for 10 s)");
	}
	static uint64_t next_sum;
	if (!next_sum)
		next_sum = t_session + 30000;
	if (now >= next_sum) {
		summary(now);
		next_sum = now + (now - t_session < 600000 ? 30000 : 120000);
	}
}
