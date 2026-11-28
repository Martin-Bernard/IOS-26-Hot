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
 *
 * gps2 (faster, and the position for iOS):
 *   0x3E Set NMEA Types      TLV 1 u32 GGA|RMC|GSV|GSA|VTG (+ what the modem had): gps1 saw only $PQWP3 sentences
 *   0x38 Inject UTC Time     TLV 1 u64 ms since 1970, TLV 2 u32 uncertainty ms (location_service_v02.h
 *                            qmiLocInjectUtcTimeReqMsgT_v02): the time of an NTP server's answer seen by the bridge
 *                            (bridge.c), as soon as there is one, and again when the engine asks (indication 0x28)
 *   0x39 Inject Position     0x10 lat, 0x11 lon (double), 0x12 horizontal uncertainty (float m), 0x13 confidence u8,
 *                            0x14 reliability u32, 0x1B UTC ms u64, 0x1D source u32 (qmiLocInjectPositionReqMsgT_v02,
 *                            optional TLVs from 0x10 in declaration order): ONLY a position read from the network at
 *                            this boot (IP geolocation, one plain HTTP request to ip-api.com once NTP answered), in
 *                            memory only, never printed, never written; 50 km uncertainty. Off: davincigpsnet=0 or
 *                            /var/local/gnss-net.off. The request reveals the phone's public IP address to ip-api.com.
 *   events 0x10 (time request) and 0x40 (position request) added to the registration mask (0x1D7).
 *   gnss-ios: /private/var/local/bin/gnss-ios (cust), started by wland once the session runs, gets every fix at full
 *   precision on the Unix datagram socket /private/var/run/gnss-ios.sock and hands it to locationd
 *   (com.apple.locationd.simulation); its output lines are relayed here as "GPS: -> locationd ..." (it never prints a
 *   coordinate). Off: davincigpsios=0. Restarted 30 s after an exit, 5 times at most.
 * gps3 (davinci heure1/gps3):
 *   UTC time: wland now asks a time server itself (heure.c, SNTP): iOS's timed never did on this port (NTP 0/0), so
 *   the gps2 injections (time, network position) never happened; heure_poll() hands its time to gnss_ntp_time().
 *   0x35 Inject Predicted Orbits Data (XTRA): TLV 1 total size u32, 2 total parts u16, 3 part number u16 (from 1),
 *                            4 part data (u16 length + bytes, at most 1024), 0x10 format u32 0 = XTRA (libqmi
 *                            qmi-service-loc.json); indication 0x35: TLV 1 status, 0x10 part number. One part at a
 *                            time, each waits for its indication (LocApiV02 does the same). 0xA7 Inject Xtra Data (same
 *                            TLVs, no format) if the modem does not know 0x35. Sources: 0x36 Get Predicted Orbits Data
 *                            Source (indication: 0x10 max file + max part u32 u32, 0x11 server list u8 count + u8-length
 *                            strings) first, then the defaults of davinci's own xtra-daemon (vendor /bin/xtra-daemon:
 *                            path1.xtracloud.net/xtra3Mgrbeji.bin, then xtra3grcej.bin), then
 *                            xtrapath1.izatcloud.net/xtra3grc.bin; all fetched by ONE plain HTTP GET each (the servers
 *                            answer on port 80 too; the file is signed inside and the engine checks it), the next URL
 *                            when the engine refuses a file. Once the UTC time is injected. Off: davincigpsxtra=0 or
 *                            /var/local/gnss-xtra.off. Event 0x20 (the engine asks for XTRA, indication 0x29) added.
 *   Network position to iOS: the IP geolocation (once injected into the engine) also goes to gnss-ios as a "NET" line
 *   (approximate, 10 km accuracy) while no GNSS fix was sent, again every 5 min: an app sees a position indoors.
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netdb.h>
#include <pthread.h>
#include <signal.h>
#include <spawn.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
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
#define LOC_INJECT_TIME_REQ_IND	0x28
#define LOC_INJECT_POS_REQ_IND	0x2A
#define LOC_INJECT_UTC_TIME	0x38
#define LOC_INJECT_POSITION	0x39
#define LOC_SET_NMEA_TYPES	0x3E
#define LOC_XTRA_REQ_IND	0x29
#define LOC_INJECT_XTRA		0x35
#define LOC_INJECT_XTRA_NEW	0xA7
#define LOC_GET_XTRA_SOURCE	0x36

#define EV_POSITION	(1ull << 0)
#define EV_SV_INFO	(1ull << 1)
#define EV_NMEA		(1ull << 2)
#define EV_TIME_REQ	(1ull << 4)
#define EV_XTRA_REQ	(1ull << 5)
#define EV_POS_REQ	(1ull << 6)
#define EV_ENGINE	(1ull << 7)
#define EV_SESSION	(1ull << 8)

#ifndef GNSS_OFF_FILE
#define GNSS_OFF_FILE	"/var/local/gnss.off"
#endif
#ifndef GNSS_NET_OFF_FILE
#define GNSS_NET_OFF_FILE	"/var/local/gnss-net.off"
#endif
#ifndef GNSS_XTRA_OFF_FILE
#define GNSS_XTRA_OFF_FILE	"/var/local/gnss-xtra.off"
#endif
#ifndef GNSS_IOS_BIN
#define GNSS_IOS_BIN	"/private/var/local/bin/gnss-ios"
#endif
#ifndef GNSS_IOS_SOCK
#define GNSS_IOS_SOCK	"/private/var/run/gnss-ios.sock"
#endif
#define NMEA_WANT	0x1Fu		/* GGA RMC GSV GSA VTG */
#define NETPOS_HOST	"ip-api.com"
#define NETPOS_UNC_M	50000.f
#define NETPOS_IOS_M	10000.0		/* accuracy given to iOS for the IP position (a town, roughly) */
#define XTRA_PART	1024u
#define XTRA_MAX	(256u * 1024u)
#define XTRA_NURL	6

extern char **environ;

struct gnss_fix gnss_last_fix;

static int off = -1;			/* -1: not read yet */
static int found;
static uint32_t loc_node, loc_port, loc_instance;
static uint64_t t_found;

enum { S_REG, S_GETLOCK, S_SETLOCK, S_OPMODE, S_NMEA, S_SETNMEA, S_START, S_RUN, S_GAVEUP };
static const struct { uint16_t id; int ind; const char *what; } steps[] = {
	[S_REG] = { LOC_REG_EVENTS, 0, "register events (position, satellites, NMEA, engine, session, time/XTRA/position requests)" },
	[S_GETLOCK] = { LOC_GET_ENGINE_LOCK, 1, "get engine lock" },
	[S_SETLOCK] = { LOC_SET_ENGINE_LOCK, 1, "unlock the engine (lock none)" },
	[S_OPMODE] = { LOC_SET_OP_MODE, 1, "set operation mode standalone" },
	[S_NMEA] = { LOC_GET_NMEA_TYPES, 1, "get NMEA types" },
	[S_SETNMEA] = { LOC_SET_NMEA_TYPES, 1, "set NMEA types (GGA RMC GSV GSA VTG)" },
	[S_START] = { LOC_START, 0, "start session 1 (periodic 1 s, intermediate reports)" },
};
static uint32_t nmea_types_have;	/* what Get NMEA Types said (0: not said) */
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
static char nm_other_types[48];		/* the first few other sentence types seen (e.g. PQWP3) */

/* gps2: side requests (time, position injections), one at a time, outside the step machine */
static uint16_t side_id, side_txn;
static uint64_t side_deadline;
static uint64_t ntp_utc, ntp_at;
static int ntp_have, time_pending, time_injects, time_req_said, pos_req_said;
static int net_off = -1, ios_off;
/* network position: written by the fetch thread, read under the mutex; never printed */
static pthread_mutex_t np_mu = PTHREAD_MUTEX_INITIALIZER;
static int np_state;			/* 0 not asked, 1 fetching, 2 got it, 3 failed, 4 injected */
static double np_lat, np_lon;
static char np_why[96];
static int np_pending;
/* gps3: XTRA predicted orbits; the buffer is written by the fetch thread, read under the mutex */
static pthread_mutex_t xt_mu = PTHREAD_MUTEX_INITIALIZER;
static int xt_state;			/* 0 not asked, 1 fetching, 2 got it, 3 failed, 4 injecting, 5 done, 6 said */
static uint8_t *xt_data;
static size_t xt_len;
static char xt_src[96], xt_why[120];
static unsigned xt_part, xt_parts, xt_noind;	/* xt_part = parts acknowledged */
static uint16_t xt_msg = LOC_INJECT_XTRA;
static char xt_urls[XTRA_NURL][160];		/* http://host/path */
static unsigned xt_nurl, xt_url, xt_psize = XTRA_PART;
static uint32_t xt_maxfile;
static int xt_off, xt_req_said, xt_switched;
static uint64_t xt_t0;
/* gps3: the network position handed to iOS (gnss-ios "NET" line) */
static int np_ios_due, np_ios_fail_said;
static unsigned np_ios_sent;
static uint64_t np_ios_next;
/* gnss-ios (the feeder of locationd) */
static int ios_fd = -1, ios_out = -1, ios_spawns, ios_absent_said;
static pid_t ios_pid = -1;
static uint64_t ios_next;
static unsigned ios_sent, ios_dropped;
static char ios_lb[256];
static size_t ios_ll;

/* services announced by the modem (diagnosis) */
static uint32_t svc_list[64];
static unsigned svc_count;
static int svc_said, none_said;

static void say(const char *fmt, ...)
{
	char l[320];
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
	if (!sysctlbyname("kern.bootargs", args, &n, NULL, 0)) {
		if (strstr(args, "davincigps=0"))
			off = 2;
		if (strstr(args, "davincigpsnet=0"))
			net_off = 2;
		if (strstr(args, "davincigpsios=0"))
			ios_off = 1;
		if (strstr(args, "davincigpsxtra=0"))
			xt_off = 2;
	}
#endif
	if (net_off < 0)
		net_off = access(GNSS_NET_OFF_FILE, F_OK) == 0;
	if (!xt_off)
		xt_off = access(GNSS_XTRA_OFF_FILE, F_OK) == 0;
}

static const char *side_name(uint16_t id)
{
	return id == LOC_INJECT_UTC_TIME ? "inject UTC time" : id == LOC_INJECT_POSITION ? "inject the network position" :
	       id == LOC_GET_XTRA_SOURCE ? "XTRA: the modem's source list" : "XTRA: inject part";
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
		qmi_tlv_u64(&q, 1, EV_POSITION | EV_SV_INFO | EV_NMEA | EV_TIME_REQ | EV_XTRA_REQ | EV_POS_REQ | EV_ENGINE |
				      EV_SESSION);
		break;
	case S_SETNMEA:
		qmi_tlv_u32(&q, 1, nmea_types_have | NMEA_WANT);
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

static void on_side_response(const struct qmi_msg *m)
{
	uint16_t l = 0, res = 0xffff, err = 0xffff;
	const uint8_t *r = qmi_get(m, 2, &l);
	if (r && l >= 4) {
		memcpy(&res, r, 2);
		memcpy(&err, r + 2, 2);
	}
	if (res != 0) {
		if (m->id == LOC_GET_XTRA_SOURCE) {
			say("XTRA: the modem's source list -> QMI error %#x: default servers", err);
			side_id = 0;
			xt_state = 8;
			return;
		}
		if (m->id == LOC_INJECT_XTRA || m->id == LOC_INJECT_XTRA_NEW) {
			side_id = 0;
			if (m->id == LOC_INJECT_XTRA && !xt_part && !xt_switched) {	/* unknown message: the newer one */
				xt_switched = 1;
				xt_msg = LOC_INJECT_XTRA_NEW;
				say("XTRA: part 1 -> QMI error %#x with msg 0x35: trying Inject Xtra Data (0xA7)", err);
				return;
			}
			pthread_mutex_lock(&xt_mu);
			snprintf(xt_why, sizeof(xt_why), "part %u of %u -> QMI error %#x (msg %#x)", xt_part + 1, xt_parts, err,
				 m->id);
			xt_state = 3;
			pthread_mutex_unlock(&xt_mu);
			return;
		}
		say("%s -> QMI error %#x (result %u)", side_name(m->id), err, res);
		side_id = 0;
		return;
	}
	side_deadline = link_ms() + 5000;	/* now its indication */
	side_txn = 0;
}

static void on_response(const struct qmi_msg *m)
{
	if (side_id && m->id == side_id && m->txn == side_txn) {
		on_side_response(m);
		return;
	}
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
			nmea_types_have = v;
		if (have)
			say("modem NMEA types %#x (%s%s) (%s)", v, names, v >> 15 ? " +more" : "", ind_status_name(st));
		else
			say("modem NMEA types not said (%s)", ind_status_name(st));
	} else if (m->id == LOC_SET_NMEA_TYPES) {
		say("set NMEA types %#x -> %s", nmea_types_have | NMEA_WANT, ind_status_name(st));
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

static void ios_feed(const struct gnss_fix *x);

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
		size_t ol = strlen(nm_other_types);
		char t[8];
		snprintf(t, sizeof(t), "%.5s", talk);
		if (!strstr(nm_other_types, t) && ol + strlen(t) + 2 < sizeof(nm_other_types))
			snprintf(nm_other_types + ol, sizeof(nm_other_types) - ol, "%s%s", ol ? " " : "", t);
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
	ios_feed(&x);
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
	if (m->id == LOC_INJECT_UTC_TIME || m->id == LOC_INJECT_POSITION) {
		qmi_get_u32(m, 1, &v);
		if (m->id == LOC_INJECT_UTC_TIME) {
			if (!v)
				time_injects++;
			if (time_injects <= 1 || v)
				say("UTC time injected (from the NTP answer, +-1000 ms) -> %s", ind_status_name(v));
		} else {
			say("network position injected (IP geolocation at this boot, +-%.0f km, never printed) -> %s",
			    (double)NETPOS_UNC_M / 1000.0, ind_status_name(v));
			np_ios_due = 1;		/* and to iOS (approximate) while no GNSS fix */
		}
		if (side_id == m->id)
			side_id = 0;
		return;
	}
	if (m->id == LOC_INJECT_XTRA || m->id == LOC_INJECT_XTRA_NEW) {
		uint8_t pn[2] = { 0, 0 };
		uint16_t l = 0;
		const uint8_t *pp = qmi_get(m, 0x10, &l);
		if (pp && l >= 2)
			memcpy(pn, pp, 2);
		qmi_get_u32(m, 1, &v);
		if (side_id == m->id)
			side_id = 0;
		if (xt_state != 4)
			return;
		if (v != 0) {
			pthread_mutex_lock(&xt_mu);
			snprintf(xt_why, sizeof(xt_why), "part %u of %u -> %s (indication, part said %u)", xt_part + 1, xt_parts,
				 ind_status_name(v), (unsigned)(pn[0] | pn[1] << 8));
			xt_state = 3;
			pthread_mutex_unlock(&xt_mu);
			return;
		}
		xt_part++;
		return;
	}
	if (m->id == LOC_GET_XTRA_SOURCE) {
		uint16_t l = 0;
		const uint8_t *z = qmi_get(m, 0x10, &l);
		uint32_t mf = 0, mp = 0;
		if (z && l >= 8) {
			memcpy(&mf, z, 4);
			memcpy(&mp, z + 4, 4);
			xt_maxfile = mf;
			if (mp >= 64 && mp < XTRA_PART)
				xt_psize = mp;
		}
		unsigned got = 0;
		const uint8_t *sl = qmi_get(m, 0x11, &l);
		if (sl && l >= 1) {
			unsigned cnt = sl[0], o = 1;
			for (unsigned i = 0; i < cnt && o < l; i++) {
				unsigned ln = sl[o++];
				if (o + ln > l)
					break;
				char u[160];
				snprintf(u, sizeof(u), "%.*s", (int)(ln < sizeof(u) - 1 ? ln : sizeof(u) - 1), (const char *)sl + o);
				o += ln;
				printf("gnss: XTRA source %u from the modem: %s\n", i + 1, u);
				const char *h = !strncmp(u, "https://", 8) ? u + 8 : !strncmp(u, "http://", 7) ? u + 7 : NULL;
				if (h && strchr(h, '/') && xt_nurl < XTRA_NURL - 3) {
					snprintf(xt_urls[xt_nurl++], sizeof(xt_urls[0]), "http://%s", h);
					got++;
				}
			}
		}
		qmi_get_u32(m, 1, &v);
		say("XTRA: the modem's source list -> %s: max file %u, part %u, %u server(s)%s%s", ind_status_name(v), mf, mp, got,
		    got ? ", first " : "", got ? xt_urls[0] : "");
		if (side_id == m->id)
			side_id = 0;
		if (xt_state == 7)
			xt_state = 8;
		return;
	}
	if (m->id == LOC_XTRA_REQ_IND) {
		if (!xt_req_said) {
			xt_req_said = 1;
			say("the engine asks for XTRA data (%s)", xt_state == 5 ? "injected already" : xt_state == 4 ? "injecting" :
			    xt_state == 1 || xt_state == 2 ? "fetching" : "none yet");
		}
		return;
	}
	if (m->id == LOC_INJECT_TIME_REQ_IND) {
		if (!time_req_said) {
			time_req_said = 1;
			say("the engine asks for the UTC time (%s)", ntp_have ? "injecting the NTP time" : "no NTP answer yet");
		}
		if (ntp_have)
			time_pending = 1;
		return;
	}
	if (m->id == LOC_INJECT_POS_REQ_IND) {
		if (!pos_req_said) {
			pos_req_said = 1;
			say("the engine asks for a position (%s)", np_state >= 2 && np_state != 3 ? "injecting the network position" :
			    "no network position yet");
		}
		pthread_mutex_lock(&np_mu);
		if (np_state == 4)
			np_pending = 1;
		pthread_mutex_unlock(&np_mu);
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
	case LOC_SET_NMEA_TYPES:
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
	say("+%u s NMEA %u (GGA %u RMC %u GSV %u GSA %u other %u%s%s), GGA q%d %d sats hdop %.1f, RMC %c, GSA %d; reports %u (%u ok); "
	    "%s; time %s; iOS %u sent %u dropped, net %u; XTRA %s", el, nm_total, nm_gga, nm_rmc, nm_gsv, nm_gsa, nm_other,
	    nm_other_types[0] ? ": " : "", nm_other_types, gga_q, gga_sats, (double)gga_hdop, rmc_status, gsa_fix, pos_reports,
	    pos_by_status[0], fx, time_injects ? "injected" : ntp_have ? "known" : "none", ios_sent, ios_dropped, np_ios_sent,
	    xt_state == 5 ? "injected" : xt_state == 4 ? "injecting" : xt_state == 1 || xt_state == 2 || xt_state >= 7 ?
	    "fetching" : xt_state == 3 || xt_state == 6 ? "failed" : "no");
}

/* ---- gps2: UTC time and network position injections ---- */

void gnss_ntp_time(uint64_t utc_ms)
{
	if (utc_ms < 1700000000000ull || utc_ms > 4102444800000ull)	/* 2023 .. 2100 */
		return;
	ntp_utc = utc_ms;
	ntp_at = link_ms();
	if (!ntp_have) {
		ntp_have = 1;
		time_pending = 1;
		time_t t = (time_t)(utc_ms / 1000);
		struct tm g;
		char u[32] = "?";
		if (gmtime_r(&t, &g))
			strftime(u, sizeof(u), "%Y-%m-%d %H:%M:%S", &g);
		say("UTC time from an NTP answer: %s UTC (%s)", u, found ? "to inject" : "kept until the LOC service");
	}
}

static uint64_t utc_now(void)
{
	return ntp_utc + (link_ms() - ntp_at);
}

static void side_send(uint16_t id)
{
	struct qmi_buf q;
	side_txn = txn_next++;
	if (!txn_next)
		txn_next = 1;
	qmi_start(&q, QMI_REQUEST, side_txn, id);
	if (id == LOC_INJECT_UTC_TIME) {
		qmi_tlv_u64(&q, 1, utc_now());
		qmi_tlv_u32(&q, 2, 1000);
	} else if (id == LOC_GET_XTRA_SOURCE) {
		/* no TLV */
	} else if (id == LOC_INJECT_XTRA || id == LOC_INJECT_XTRA_NEW) {
		size_t at = (size_t)xt_part * xt_psize, n = xt_len - at < xt_psize ? xt_len - at : xt_psize;
		uint8_t pd[2 + XTRA_PART];
		pd[0] = (uint8_t)n;
		pd[1] = (uint8_t)(n >> 8);
		memcpy(pd + 2, xt_data + at, n);
		uint8_t tp[2] = { (uint8_t)xt_parts, (uint8_t)(xt_parts >> 8) };
		uint8_t pn[2] = { (uint8_t)(xt_part + 1), (uint8_t)((xt_part + 1) >> 8) };
		qmi_tlv_u32(&q, 1, (uint32_t)xt_len);
		qmi_tlv(&q, 2, tp, 2);
		qmi_tlv(&q, 3, pn, 2);
		qmi_tlv(&q, 4, pd, (uint16_t)(n + 2));
		if (id == LOC_INJECT_XTRA)
			qmi_tlv_u32(&q, 0x10, 0);	/* format: XTRA */
	} else {
		double lat, lon;
		pthread_mutex_lock(&np_mu);
		lat = np_lat;
		lon = np_lon;
		pthread_mutex_unlock(&np_mu);
		float unc = NETPOS_UNC_M;
		uint64_t ts = utc_now();
		qmi_tlv(&q, 0x10, &lat, 8);
		qmi_tlv(&q, 0x11, &lon, 8);
		qmi_tlv(&q, 0x12, &unc, 4);
		qmi_tlv_u8(&q, 0x13, 68);		/* confidence % of the uncertainty circle */
		qmi_tlv_u32(&q, 0x14, 2);		/* reliability LOW */
		qmi_tlv_u64(&q, 0x1B, ts);
		qmi_tlv_u32(&q, 0x1D, 6);		/* source: other (IP geolocation) */
	}
	size_t len = qmi_finish(&q);
	int r = len ? qrtr_send(QRTR_TYPE_DATA, GNSS_PORT, loc_node, loc_port, q.b, (uint32_t)len) : -1;
	printf("[%6llu] gnss: > msg %#x txn %u (%zu bytes) -> %d\n", (unsigned long long)link_ms(), id, side_txn, len, r);
	side_id = id;
	side_deadline = link_ms() + 5000;
	if (r) {
		say("%s: send failed (%d)", side_name(id), r);
		side_id = 0;
	}
}

static void np_done(int ok, double lat, double lon, const char *why)
{
	pthread_mutex_lock(&np_mu);
	if (ok && lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0 && (lat != 0.0 || lon != 0.0)) {
		np_lat = lat;
		np_lon = lon;
		np_state = 2;
	} else {
		np_state = 3;
		snprintf(np_why, sizeof(np_why), "%s", ok ? "position out of range" : why);
	}
	pthread_mutex_unlock(&np_mu);
}

#ifdef GNSS_NETPOS_TEST
void gnss_test_netpos(int ok, double lat, double lon)
{
	np_done(ok, lat, lon, "test: failed");
}
#else
/* one plain HTTP request (no TLS: the phone's clock is wrong until the NTP time is set), in its own thread so the
 * modem services and the Wi-Fi bridge never wait for the network */
static void *np_thread(void *arg)
{
	(void)arg;
	struct addrinfo hints, *ai = NULL;
	memset(&hints, 0, sizeof(hints));
	hints.ai_family = AF_INET;
	hints.ai_socktype = SOCK_STREAM;
	int e = getaddrinfo(NETPOS_HOST, "80", &hints, &ai);
	if (e || !ai) {
		char w[96];
		snprintf(w, sizeof(w), "DNS %s: %s", NETPOS_HOST, gai_strerror(e));
		np_done(0, 0, 0, w);
		return NULL;
	}
	int fd = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
	if (fd < 0) {
		freeaddrinfo(ai);
		np_done(0, 0, 0, "socket");
		return NULL;
	}
	struct timeval tv = { 10, 0 };
	setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
#ifdef SO_NOSIGPIPE
	int one = 1;
	setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
	if (connect(fd, ai->ai_addr, ai->ai_addrlen)) {
		char w[96];
		snprintf(w, sizeof(w), "connect %s: %s", NETPOS_HOST, strerror(errno));
		close(fd);
		freeaddrinfo(ai);
		np_done(0, 0, 0, w);
		return NULL;
	}
	freeaddrinfo(ai);
	static const char rq[] = "GET /json/?fields=status,lat,lon HTTP/1.0\r\nHost: " NETPOS_HOST
				 "\r\nUser-Agent: wland\r\nAccept: application/json\r\nConnection: close\r\n\r\n";
	char b[2048];
	size_t got = 0;
	if (send(fd, rq, sizeof(rq) - 1, 0) != (ssize_t)(sizeof(rq) - 1)) {
		close(fd);
		np_done(0, 0, 0, "send");
		return NULL;
	}
	for (;;) {
		ssize_t r = recv(fd, b + got, sizeof(b) - 1 - got, 0);
		if (r <= 0)
			break;
		got += (size_t)r;
		if (got >= sizeof(b) - 1)
			break;
	}
	close(fd);
	b[got] = 0;
	const char *body = strstr(b, "\r\n\r\n"), *pl = body ? strstr(body, "\"lat\":") : NULL,
		   *po = body ? strstr(body, "\"lon\":") : NULL;
	if (!body || !strstr(body, "\"success\"") || !pl || !po) {
		char w[96];
		snprintf(w, sizeof(w), "no position in the answer (%zu bytes, %.12s)", got, got ? b : "");
		np_done(0, 0, 0, w);
		return NULL;
	}
	np_done(1, strtod(pl + 6, NULL), strtod(po + 6, NULL), "");
	return NULL;
}
#endif

static void netpos_poll(void)
{
	pthread_mutex_lock(&np_mu);
	int st = np_state;
	pthread_mutex_unlock(&np_mu);
	if (st == 0 && ntp_have && !net_off) {
		pthread_mutex_lock(&np_mu);
		np_state = 1;
		pthread_mutex_unlock(&np_mu);
		say("network position: asking %s (once, plain HTTP; davincigpsnet=0 to stop)", NETPOS_HOST);
#ifndef GNSS_NETPOS_TEST
		pthread_t th;
		pthread_attr_t a;
		pthread_attr_init(&a);
		pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
		if (pthread_create(&th, &a, np_thread, NULL))
			np_done(0, 0, 0, "thread");
		pthread_attr_destroy(&a);
#endif
		return;
	}
	if (st == 3) {
		pthread_mutex_lock(&np_mu);
		np_state = 5;		/* said */
		pthread_mutex_unlock(&np_mu);
		say("network position: none (%s): the engine searches without it", np_why);
		return;
	}
	if ((st == 2 || (st == 4 && np_pending)) && !side_id) {
		pthread_mutex_lock(&np_mu);
		np_state = 4;
		np_pending = 0;
		pthread_mutex_unlock(&np_mu);
		side_send(LOC_INJECT_POSITION);
	}
}

/* ---- gps3: XTRA predicted orbits ---- */

static void xt_done(const uint8_t *d, size_t n, const char *src, const char *why)
{
	pthread_mutex_lock(&xt_mu);
	if (d && n >= 1000 && n <= XTRA_MAX) {
		xt_data = malloc(n);
		if (xt_data) {
			memcpy(xt_data, d, n);
			xt_len = n;
			snprintf(xt_src, sizeof(xt_src), "%s", src);
			xt_state = 2;
		} else {
			snprintf(xt_why, sizeof(xt_why), "out of memory");
			xt_state = 3;
		}
	} else {
		if (d)
			snprintf(xt_why, sizeof(xt_why), "%s: %zu bytes, not an XTRA file", src, n);
		else
			snprintf(xt_why, sizeof(xt_why), "%s", why);
		xt_state = 3;
	}
	pthread_mutex_unlock(&xt_mu);
}

#ifdef GNSS_NETPOS_TEST
void gnss_test_xtra(const uint8_t *d, size_t n)
{
	xt_done(d, n, "test", "test: failed");
}
#else
/* one plain HTTP/1.0 GET; 0 = body in *out (malloc'd), else why */
static int http_get(const char *host, const char *path, uint8_t **out, size_t *outn, char *why, size_t whyn)
{
	struct addrinfo hints, *ai = NULL;
	memset(&hints, 0, sizeof(hints));
	hints.ai_family = AF_INET;
	hints.ai_socktype = SOCK_STREAM;
	int e = getaddrinfo(host, "80", &hints, &ai);
	if (e || !ai) {
		snprintf(why, whyn, "DNS %s: %s", host, gai_strerror(e));
		return -1;
	}
	int fd = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
	if (fd < 0) {
		freeaddrinfo(ai);
		snprintf(why, whyn, "socket");
		return -1;
	}
	struct timeval tv = { 15, 0 };
	setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
#ifdef SO_NOSIGPIPE
	int one = 1;
	setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
	if (connect(fd, ai->ai_addr, ai->ai_addrlen)) {
		snprintf(why, whyn, "connect %s: %s", host, strerror(errno));
		close(fd);
		freeaddrinfo(ai);
		return -1;
	}
	freeaddrinfo(ai);
	char rq[256];
	int rn = snprintf(rq, sizeof(rq), "GET %s HTTP/1.0\r\nHost: %s\r\nUser-Agent: wland\r\nAccept: */*\r\nConnection: close\r\n\r\n",
			  path, host);
	if (send(fd, rq, (size_t)rn, 0) != rn) {
		close(fd);
		snprintf(why, whyn, "send %s", host);
		return -1;
	}
	size_t cap = XTRA_MAX + 4096, got = 0;
	uint8_t *b = malloc(cap + 1);
	if (!b) {
		close(fd);
		snprintf(why, whyn, "out of memory");
		return -1;
	}
	for (;;) {
		ssize_t r = recv(fd, b + got, cap - got, 0);
		if (r <= 0)
			break;
		got += (size_t)r;
		if (got >= cap)
			break;
	}
	close(fd);
	b[got] = 0;
	uint8_t *body = NULL;
	for (size_t i = 0; i + 3 < got; i++)
		if (b[i] == '\r' && b[i + 1] == '\n' && b[i + 2] == '\r' && b[i + 3] == '\n') {
			body = b + i + 4;
			break;
		}
	int status = 0;
	if (got > 12 && !memcmp(b, "HTTP/1.", 7))
		status = atoi((char *)b + 9);
	if (!body || status != 200) {
		snprintf(why, whyn, "%s%s: HTTP %d (%zu bytes)", host, path, status, got);
		free(b);
		return -1;
	}
	size_t bn = got - (size_t)(body - b);
	const char *cl = strstr((char *)b, "Content-Length: ");
	if (cl && (char *)body > cl && (size_t)strtoul(cl + 16, NULL, 10) != bn) {
		snprintf(why, whyn, "%s%s: %zu of %lu bytes", host, path, bn, strtoul(cl + 16, NULL, 10));
		free(b);
		return -1;
	}
	memmove(b, body, bn);
	*out = b;
	*outn = bn;
	return 0;
}

static void *xt_thread(void *arg)
{
	const char *url = arg;			/* http://host/path, set before the thread starts, unchanged while it runs */
	char host[96], why[120] = "";
	const char *h = url + 7, *sl = strchr(h, '/');
	snprintf(host, sizeof(host), "%.*s", (int)(sl - h), h);
	uint8_t *d = NULL;
	size_t n = 0;
	if (!http_get(host, sl, &d, &n, why, sizeof(why))) {
		xt_done(d, n, url, "");
		free(d);
		return NULL;
	}
	xt_done(NULL, 0, url, why);
	return NULL;
}
#endif

static void xt_defaults(void)
{
	/* davinci's xtra-daemon (vendor /bin/xtra-daemon strings), then the older izatcloud name */
	static const char *const d[] = { "http://path1.xtracloud.net/xtra3Mgrbeji.bin", "http://path1.xtracloud.net/xtra3grcej.bin",
					 "http://xtrapath1.izatcloud.net/xtra3grc.bin" };
	for (unsigned i = 0; i < sizeof(d) / sizeof(d[0]) && xt_nurl < XTRA_NURL; i++) {
		unsigned k;
		for (k = 0; k < xt_nurl && strcmp(xt_urls[k], d[i]); k++)
			;
		if (k == xt_nurl)
			snprintf(xt_urls[xt_nurl++], sizeof(xt_urls[0]), "%s", d[i]);
	}
}

static void xtra_poll(uint64_t now)
{
	pthread_mutex_lock(&xt_mu);
	int st = xt_state;
	pthread_mutex_unlock(&xt_mu);
	if (st == 0) {
		if (xt_off || net_off || !ntp_have || time_pending || side_id == LOC_INJECT_UTC_TIME)
			return;
		xt_state = 7;			/* the modem's own source list first */
		xt_t0 = now;
		side_send(LOC_GET_XTRA_SOURCE);
		if (!side_id)
			xt_state = 8;
		return;
	}
	if (st == 8) {				/* fetch xt_urls[xt_url] */
		if (!xt_url)
			xt_defaults();
		xt_state = 1;
		xt_part = 0;
		xt_noind = 0;
		say("XTRA: fetching %s (%u of %u; predicted orbits, plain HTTP; davincigpsxtra=0 to stop)", xt_urls[xt_url],
		    xt_url + 1, xt_nurl);
#ifndef GNSS_NETPOS_TEST
		pthread_t th;
		pthread_attr_t a;
		pthread_attr_init(&a);
		pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
		if (pthread_create(&th, &a, xt_thread, xt_urls[xt_url]))
			xt_done(NULL, 0, xt_urls[xt_url], "thread");
		pthread_attr_destroy(&a);
#endif
		return;
	}
	if (st == 3) {
		free(xt_data);
		xt_data = NULL;
		if (xt_url + 1 < xt_nurl) {
			say("XTRA: %s refused (%s): next server", xt_urls[xt_url], xt_why);
			xt_url++;
			xt_state = 8;
			return;
		}
		xt_state = 6;
		say("XTRA: none (%s): the engine searches without predicted orbits", xt_why);
		return;
	}
	if (st == 2) {
		if (xt_maxfile && xt_len > xt_maxfile) {
			pthread_mutex_lock(&xt_mu);
			snprintf(xt_why, sizeof(xt_why), "%zu bytes > the modem's max %u", xt_len, xt_maxfile);
			xt_state = 3;
			pthread_mutex_unlock(&xt_mu);
			return;
		}
		xt_parts = (unsigned)((xt_len + xt_psize - 1) / xt_psize);
		xt_part = 0;
		xt_state = 4;
		say("XTRA: %zu bytes from %s in %.1f s: injecting in %u parts of %u", xt_len, xt_src, (double)(now - xt_t0) / 1000.0,
		    xt_parts, xt_psize);
		return;
	}
	if (st == 4 && !side_id) {
		if (xt_part >= xt_parts) {
			xt_state = 5;
			say("XTRA: %zu bytes injected in %u parts (msg %#x) -> ok%s, %.1f s after the start (%s)", xt_len, xt_parts,
			    xt_msg, xt_noind ? " (some parts without indication)" : "", (double)(now - xt_t0) / 1000.0, xt_src);
			free(xt_data);
			xt_data = NULL;
			return;
		}
		side_send(xt_msg);
	}
}

/* gps3: the IP position to iOS while no GNSS fix was sent (gnss-ios "NET" line, full precision, never printed) */
static int ios_feed_net(void)
{
	double lat, lon;
	pthread_mutex_lock(&np_mu);
	lat = np_lat;
	lon = np_lon;
	pthread_mutex_unlock(&np_mu);
	if (ios_fd < 0) {
		ios_fd = socket(AF_UNIX, SOCK_DGRAM, 0);
		if (ios_fd < 0)
			return -1;
		(void)fcntl(ios_fd, F_SETFL, O_NONBLOCK);
	}
	struct sockaddr_un a;
	memset(&a, 0, sizeof(a));
	a.sun_family = AF_UNIX;
	snprintf(a.sun_path, sizeof(a.sun_path), "%s", GNSS_IOS_SOCK);
	char l[200];
	int n = snprintf(l, sizeof(l), "NET %.8f %.8f -99999.0 %.1f -1.00 -1.0 0\n", lat, lon, NETPOS_IOS_M);
	return n > 0 && sendto(ios_fd, l, (size_t)n, 0, (struct sockaddr *)&a, sizeof(a)) == n ? 0 : -1;
}

static void net_to_ios(uint64_t now)
{
	if (!np_ios_due || ios_off || ios_sent || now < np_ios_next)
		return;
	if (ios_feed_net() == 0) {
		np_ios_sent++;
		if (np_ios_sent == 1)
			say("-> locationd: network position handed to iOS (IP geolocation, approximate +-%.0f km, never printed); "
			    "again every 5 min until a GNSS fix", NETPOS_IOS_M / 1000.0);
		np_ios_next = now + 300000;
	} else {
		if (!np_ios_fail_said) {
			np_ios_fail_said = 1;
			say("-> locationd: network position not handed yet (gnss-ios socket not ready): again every 10 s");
		}
		np_ios_next = now + 10000;
	}
}

/* ---- gps2: gnss-ios, the feeder of locationd ---- */

static void ios_feed(const struct gnss_fix *x)
{
	if (ios_off)
		return;
	if (ios_fd < 0) {
		ios_fd = socket(AF_UNIX, SOCK_DGRAM, 0);
		if (ios_fd < 0)
			return;
		(void)fcntl(ios_fd, F_SETFL, O_NONBLOCK);
	}
	struct sockaddr_un a;
	memset(&a, 0, sizeof(a));
	a.sun_family = AF_UNIX;
	snprintf(a.sun_path, sizeof(a.sun_path), "%s", GNSS_IOS_SOCK);
	char l[200];	/* full precision, for locationd only: never printed */
	int n = snprintf(l, sizeof(l), "FIX %.8f %.8f %.1f %.1f %.2f %.1f %u\n", x->lat, x->lon,
			 isnan(x->alt_m) ? -99999.0 : (double)x->alt_m, (double)x->hunc_m, (double)x->speed_mps,
			 (double)x->heading_deg, x->sats_used);
	if (n > 0 && sendto(ios_fd, l, (size_t)n, 0, (struct sockaddr *)&a, sizeof(a)) == n)
		ios_sent++;
	else
		ios_dropped++;
}

static void ios_spawn(void)
{
	if (access(GNSS_IOS_BIN, X_OK)) {
		if (!ios_absent_said) {
			ios_absent_said = 1;
			say("-> locationd: gnss-ios absent (%s): no position for iOS", GNSS_IOS_BIN);
		}
		ios_spawns = 99;
		return;
	}
	int p[2];
	if (pipe(p)) {
		ios_next = link_ms() + 30000;
		return;
	}
	char *argv[] = { "gnss-ios", GNSS_IOS_SOCK, NULL };
	posix_spawn_file_actions_t fa;
	posix_spawnattr_t at;
	posix_spawn_file_actions_init(&fa);
	posix_spawnattr_init(&at);
#ifdef POSIX_SPAWN_CLOEXEC_DEFAULT
	posix_spawnattr_setflags(&at, POSIX_SPAWN_CLOEXEC_DEFAULT);	/* only 0, 1, 2 reach the child */
#endif
	posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
	posix_spawn_file_actions_adddup2(&fa, p[1], 1);
	posix_spawn_file_actions_adddup2(&fa, p[1], 2);
	int e = posix_spawn(&ios_pid, GNSS_IOS_BIN, &fa, &at, argv, environ);
	posix_spawn_file_actions_destroy(&fa);
	posix_spawnattr_destroy(&at);
	close(p[1]);
	ios_spawns++;
	if (e) {
		close(p[0]);
		ios_pid = -1;
		ios_next = link_ms() + 30000;
		say("-> locationd: gnss-ios not started: %s", strerror(e));
		return;
	}
	(void)fcntl(p[0], F_SETFL, O_NONBLOCK);
	(void)fcntl(p[0], F_SETFD, FD_CLOEXEC);
	ios_out = p[0];
	ios_ll = 0;
	say("-> locationd: gnss-ios started (pid %d, try %d)", (int)ios_pid, ios_spawns);
}

static void ios_poll(uint64_t now)
{
	if (ios_out >= 0) {
		char b[512];
		ssize_t r;
		while ((r = read(ios_out, b, sizeof(b))) > 0) {
			for (ssize_t i = 0; i < r; i++) {
				if (b[i] == '\n' || ios_ll >= sizeof(ios_lb) - 1) {
					ios_lb[ios_ll] = 0;
					if (ios_ll)
						say("-> locationd %s", ios_lb);
					ios_ll = 0;
				} else if (b[i] != '\r') {
					ios_lb[ios_ll++] = b[i];
				}
			}
		}
		if (r == 0) {		/* the child closed its output: it ended */
			close(ios_out);
			ios_out = -1;
			int stt = 0;
			pid_t w = ios_pid > 0 ? waitpid(ios_pid, &stt, WNOHANG) : -1;
			say("-> locationd: gnss-ios ended (%s %d)%s", w == ios_pid && WIFSIGNALED(stt) ? "signal" : "status",
			    w == ios_pid ? (WIFSIGNALED(stt) ? WTERMSIG(stt) : WEXITSTATUS(stt)) : -1,
			    ios_spawns < 5 ? ": again in 30 s" : ": not restarted");
			ios_pid = -1;
			ios_next = now + 30000;
		}
	} else if (ios_pid > 0) {
		int stt = 0;
		if (waitpid(ios_pid, &stt, WNOHANG) == ios_pid)
			ios_pid = -1;
	}
	if (ios_pid < 0 && ios_out < 0 && ios_spawns < 5 && now >= ios_next)
		ios_spawn();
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
	if (!ios_off)
		ios_poll(now);
	if (side_id && now >= side_deadline) {
		if (side_id == LOC_GET_XTRA_SOURCE) {
			say("XTRA: the modem's source list: no %s in 5 s: default servers", side_txn ? "answer" : "indication");
			if (xt_state == 7)
				xt_state = 8;
		} else if ((side_id == LOC_INJECT_XTRA || side_id == LOC_INJECT_XTRA_NEW) && !side_txn && xt_state == 4) {
			xt_noind++;		/* answered, no indication: go on with the next part */
			xt_part++;
		} else {
			say("%s: no %s in 5 s", side_name(side_id), side_txn ? "answer" : "indication");
			if ((side_id == LOC_INJECT_XTRA || side_id == LOC_INJECT_XTRA_NEW) && xt_state == 4) {
				pthread_mutex_lock(&xt_mu);
				snprintf(xt_why, sizeof(xt_why), "part %u of %u: no answer", xt_part + 1, xt_parts);
				xt_state = 3;
				pthread_mutex_unlock(&xt_mu);
			}
		}
		side_id = 0;
	}
	if (!side_id && time_pending && ntp_have) {
		time_pending = 0;
		side_send(LOC_INJECT_UTC_TIME);
	}
	if (!side_id)
		netpos_poll();
	if (!side_id || xt_state == 3 || xt_state == 8)
		xtra_poll(now);
	if (!ios_off)
		net_to_ios(now);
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
