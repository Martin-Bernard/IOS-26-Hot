/*
 * sensord - davinci (Xiaomi Mi 9T, SM7150) sensors daemon for IOS-26-Hot ("capteurs", 28/11/2026).
 *
 * The Mi 9T has no sensor on an AP bus: accelerometer, gyroscope, ambient light and proximity sit behind the ADSP's
 * sensors PD (Qualcomm SEE / SSC). Its QMI service "SNS client" (svc 0x190) is reached through adspd's QRTR relay
 * /var/run/hot-qrtr-adsp.sock (phone/adsp/adsp_relay.c; same 24-byte framing as wland's hot_qrtr.h).
 *   1. SNS: SUID lookups for "accel", "gyro", "ambient_light", "proximity" (sns_suid_req on the SUID sensor
 *      0xabab...ab), then one stream per sensor (sns_std_sensor_config 513 / on-change 514), events decoded from
 *      sns_client_event_msg (protobuf, hand-coded below: sns_client.proto, sns_std*.proto, sns_suid.proto,
 *      sns_proximity.proto of the public Qualcomm SEE API used by libssc / iio-sensor-proxy).
 *   2. iOS: one HIDVirtualEventService (HID.framework, entitlement com.apple.private.hid.client.event-dispatch) per
 *      sensor, with the usage pairs backboardd and CoreMotion match on iPhones: accelerometer 0xff00/3 built-in
 *      (BKOrientationManager initWithUsagePage:usage:builtIn:dataProvider:(0xff00, 3, YES, ...)), ambient light
 *      0xff00/4, proximity 0xff00/8, gyro 0xff00/9. Events: +[HIDEvent accelerometerEvent:x:y:z:options:] in g with
 *      the iOS gravity sign (portrait upright = (0,-1,0)), gyroEvent (rad/s), ambientLightSensorEvent (lux),
 *      proximityEvent (detection mask). Every setProperty from the event system (ReportInterval set by backboardd
 *      or locationd) is logged: that is the proof that a client in backboardd's HID event system opened the stream.
 * Log: stdout (adspd points it at /var/local/sensord.log) + /dev/console lines "SENSORS: ..." (non-blocking).
 * Test mode (only if /var/local/sensord.conf exists): open an app and/or replace gravity for a while (no hands).
 *
 * capteurs4 (29/11/2026):
 *   - ORIENTATION. On an iPhone the interface rotation does NOT come from the raw accelerometer stream: backboardd's
 *     BKOrientationManager gets a classified device orientation from CoreMotion (CMDeviceOrientationManager, computed
 *     on the always-on motion coprocessor) and publishes it as the Darwin notification
 *     "com.apple.backboardd.rawOrientation" (notify state = BSDeviceOrientation, -[BKOrientationManager
 *     _queue_postUpdatedRawAccelerometerDeviceOrientation:] in backboardd 23F84). Every BKSAccelerometer (SpringBoard's
 *     SBTraitsEmbeddedDisplayPipelineManager among them) is registered on that name (notify_register_dispatch in
 *     -[BKSAccelerometer _registerForOrientationNotifications]) and reads the state (-currentDeviceOrientation =
 *     notify_get_state) before calling -accelerometer:didChangeDeviceOrientation:. The davinci board has no such
 *     coprocessor, so nothing ever posts it (capteurs3: real data reached backboardd, Calculator stayed portrait).
 *     sensord classifies the gravity itself (dead band around flat and 45 degrees, 5 stable samples) and posts the
 *     state + notification on each change, repeated every 10 s (a SpringBoard gate opened later still gets it).
 *     Values = UIDeviceOrientation: 1 portrait, 2 upside down, 3 landscape left (home right, gravity -x),
 *     4 landscape right (home left, gravity +x). conf: orient=0 (off), orient_swap=1 (swap 3/4).
 *   - PROXIMITY: near/far decided from the raw ADC with the registry thresholds of sm6150_tcs3701.json
 *     (.prox.fac_cal near 700 / far 680, hysteresis), the driver's flag is logged next to it (capteurs3: one event
 *     "NEAR" with ADC 0 = nothing in front). conf: prox_near=, prox_far=. Raw fields of the first events logged.
 *   - PROXIMITY HID OFF by default: publishing 0xff00/8 made backboardd abort in capteurs3 (59.8 s, right after the
 *     service was ENUMERATED: "-[NSNull applyUIMode:]: unrecognized selector": the BKHIDUISensor factory returns no
 *     wrapper for this service, bs_map: puts NSNull, -_lock_applyUIMode:toWrappers: sends to it), which also killed
 *     the light service. iOS only arms proximity during calls (no SIM here): values are logged, hid_prox=1 publishes.
 *   - LIGHT HID published only once the ADSP has sent a first lux event (no data = no service = no risk).
 *   - ACCEL / GYRO HID: published again 10 s after a termination (backboardd restart), at most 3 times.
 */
#import <Foundation/Foundation.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <mach/mach_time.h>
#include <notify.h>
#include <objc/runtime.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

#define RELAY_SOCK      "/var/run/hot-qrtr-adsp.sock"
#define CONF_PATH       "/var/local/sensord.conf"
#define SNS_SVC         0x190u
#define T_DATA          1u
#define T_NEW_SERVER    4u
#define T_DEL_SERVER    5u

#define QMI_SNS_CLIENT_REQ          0x0020u
#define QMI_SNS_CLIENT_JUMBO_IND    0x0021u
#define QMI_SNS_CLIENT_REPORT_IND   0x0022u

#define MSGID_ATTR_REQ              1u
#define MSGID_ATTR_EVENT            128u
#define MSGID_FLUSH_EVENT           129u
#define MSGID_ERROR_EVENT           130u
#define MSGID_SUID_REQ              512u
#define MSGID_SUID_EVENT            768u
#define MSGID_SENSOR_CONFIG         513u
#define MSGID_ON_CHANGE_CONFIG      514u
#define MSGID_PHYS_CONFIG_EVENT     768u
#define MSGID_PROX_EVENT            1024u
#define MSGID_PROX_EVENT_RECURRENT  1028u
#define MSGID_SENSOR_EVENT          1025u

#define G_MS2                       9.80665
#define RAWORIENT_NAME              "com.apple.backboardd.rawOrientation"
#define ORIENTLOCK_NAME             "com.apple.backboardd.orientationlock"

struct relay_hdr { uint32_t type, node, port, service, instance, len; };

enum { S_ACCEL, S_GYRO, S_LIGHT, S_PROX, S_N };
static const char *s_type[S_N] = { "accel", "gyro", "ambient_light", "proximity" };
static const char *s_short[S_N] = { "accel", "gyro", "light", "prox" };

struct sensor {
	bool     have_suid, enabled, streaming_retry;
	uint64_t suid_lo, suid_hi;
	unsigned events, nsuid;
	double   v[4];
	unsigned nv;
	int      prox_near;            /* -1 unknown */
	int      prox_adc;
	double   enabled_at;
	char     name[48], vendor[48];
	unsigned hid_dispatched, hid_failed;
	uint64_t report_interval_us;
	bool     hid_enumerated;
	uint64_t service_id;
	unsigned hid_terminated, hid_republished;
	int      prox_flag;            /* driver's own near flag (-1 unknown) */
	bool     prox_have_adc;
	uint32_t last_msg_id;
};

static struct sensor sens[S_N];
static int relay_fd = -1;
static uint32_t sns_node, sns_port;
static bool sns_up;
static uint16_t txn = 1;
static uint8_t rxbuf[sizeof(struct relay_hdr) + 16384 + 64];
static size_t rx_len;
static unsigned qmi_resp, qmi_resp_err, qmi_ind, unknown_events, cons_lines;
static int cons_fd = -2;
static double t_boot;
static dispatch_queue_t q;
static dispatch_source_t src_rd, src_tm;

/* test mode (/var/local/sensord.conf) */
static double fake_at = -1, fake_for = 0, fake_g[3] = { -1, 0, 0 };
static double open_at = -1;
static char open_app[128];
static char hid_off[64];                 /* hid_off=light,prox : sensors read and logged but not given to iOS */
static bool fake_active, opened;

/* orientation bridge (capteurs4) */
static int orient_on = 1, orient_swap = 0;
static int orient_tok = -1;
static int orient_cur, orient_cand;
static unsigned orient_cand_n, orient_posts;
static double orient_last_post;

/* proximity thresholds (registry sm6150_tcs3701.json .prox.fac_cal) */
static double prox_near_thr = 700, prox_far_thr = 680;
static int hid_prox = 0;                 /* 0xff00/8 crashes backboardd (capteurs3): off unless hid_prox=1 */

static double
uptime_s(void)
{
	struct timeval now, bt;
	size_t l = sizeof(bt);
	int mib[2] = { CTL_KERN, KERN_BOOTTIME };

	gettimeofday(&now, NULL);
	if (t_boot == 0 && sysctl(mib, 2, &bt, &l, NULL, 0) == 0) {
		t_boot = (double)bt.tv_sec + bt.tv_usec / 1e6;
	}
	return (double)now.tv_sec + now.tv_usec / 1e6 - t_boot;
}

static void slog(int cons, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void
slog(int cons, const char *fmt, ...)
{
	char line[600];
	va_list ap;
	int n;

	n = snprintf(line, sizeof(line), "SENSORS: ");
	va_start(ap, fmt);
	n += vsnprintf(line + n, sizeof(line) - (size_t)n - 2, fmt, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 2) {
		n = (int)sizeof(line) - 2;
	}
	line[n++] = '\n';
	line[n] = 0;
	fprintf(stdout, "[%8.3f] %s", uptime_s(), line);
	fflush(stdout);
	if (cons_fd == -2) {
		cons_fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
	}
	if (cons_fd >= 0 && cons > 0 && (cons_lines < 250u || cons == 2)) {
		(void)write(cons_fd, line, (size_t)n);
		cons_lines++;
	}
}

/* ------------------------------------------------------------------ protobuf (proto2 wire format) */

struct pb { uint8_t *p; size_t n, cap; };

static void pb_byte(struct pb *b, uint8_t c) { if (b->n < b->cap) b->p[b->n] = c; b->n++; }
static void
pb_varint(struct pb *b, uint64_t v)
{
	do {
		uint8_t c = v & 0x7f;
		v >>= 7;
		pb_byte(b, (uint8_t)(c | (v ? 0x80 : 0)));
	} while (v);
}
static void pb_key(struct pb *b, unsigned f, unsigned wt) { pb_varint(b, ((uint64_t)f << 3) | wt); }
static void pb_fixed64(struct pb *b, unsigned f, uint64_t v) { pb_key(b, f, 1); for (int i = 0; i < 8; i++) pb_byte(b, (uint8_t)(v >> (8 * i))); }
static void pb_fixed32(struct pb *b, unsigned f, uint32_t v) { pb_key(b, f, 5); for (int i = 0; i < 4; i++) pb_byte(b, (uint8_t)(v >> (8 * i))); }
static void pb_float(struct pb *b, unsigned f, float x) { uint32_t v; memcpy(&v, &x, 4); pb_fixed32(b, f, v); }
static void pb_bytes(struct pb *b, unsigned f, const void *d, size_t n) { pb_key(b, f, 2); pb_varint(b, n); for (size_t i = 0; i < n; i++) pb_byte(b, ((const uint8_t *)d)[i]); }
static void pb_bool(struct pb *b, unsigned f, bool v) { pb_key(b, f, 0); pb_varint(b, v ? 1 : 0); }

struct pbr { const uint8_t *p, *e; };

static bool
pbr_varint(struct pbr *r, uint64_t *v)
{
	uint64_t x = 0;
	for (int s = 0; s < 64 && r->p < r->e; s += 7) {
		uint8_t c = *r->p++;
		x |= (uint64_t)(c & 0x7f) << s;
		if (!(c & 0x80)) { *v = x; return true; }
	}
	return false;
}

/* next field: returns false at end/error; for wt 2 sets d/dn; for 0 sets v; for 1/5 sets v (raw bits) */
static bool
pbr_next(struct pbr *r, unsigned *f, unsigned *wt, uint64_t *v, const uint8_t **d, size_t *dn)
{
	uint64_t k, n;
	if (r->p >= r->e || !pbr_varint(r, &k)) return false;
	*f = (unsigned)(k >> 3);
	*wt = (unsigned)(k & 7);
	switch (*wt) {
	case 0: return pbr_varint(r, v);
	case 1: if (r->e - r->p < 8) return false; *v = 0; for (int i = 0; i < 8; i++) *v |= (uint64_t)r->p[i] << (8 * i); r->p += 8; return true;
	case 5: if (r->e - r->p < 4) return false; *v = 0; for (int i = 0; i < 4; i++) *v |= (uint64_t)r->p[i] << (8 * i); r->p += 4; return true;
	case 2: if (!pbr_varint(r, &n) || (uint64_t)(r->e - r->p) < n) return false; *d = r->p; *dn = (size_t)n; r->p += n; return true;
	default: return false;
	}
}

static float u2f(uint32_t u) { float x; memcpy(&x, &u, 4); return x; }

/* ------------------------------------------------------------------ QRTR relay + QMI */

static int
relay_send(uint32_t node, uint32_t port, const void *data, uint32_t len)
{
	uint8_t buf[sizeof(struct relay_hdr) + 2048];
	struct relay_hdr h = { T_DATA, node, port, 0, 0, len };
	if (len > 2048) return -1;
	memcpy(buf, &h, sizeof(h));
	memcpy(buf + sizeof(h), data, len);
	return send(relay_fd, buf, sizeof(h) + len, 0) == (ssize_t)(sizeof(h) + len) ? 0 : -1;
}

/* SNS_CLIENT_REQ: TLV 0x01 payload (u16 length prefix); no jumbo reports (each report <= 1000 B, ind 0x22) */
static int
sns_send(const uint8_t *pl, size_t pn, const char *what)
{
	uint8_t m[1100];
	size_t o = 0, tl;
	uint16_t t = txn++;

	if (pn > 1000) return -1;
	m[o++] = 0x00;                                  /* request */
	m[o++] = t & 0xff; m[o++] = t >> 8;
	m[o++] = QMI_SNS_CLIENT_REQ & 0xff; m[o++] = QMI_SNS_CLIENT_REQ >> 8;
	o += 2;                                         /* TLV length, below */
	m[o++] = 0x01;
	tl = pn + 2;
	m[o++] = tl & 0xff; m[o++] = (uint8_t)(tl >> 8);
	m[o++] = pn & 0xff; m[o++] = (uint8_t)(pn >> 8);
	memcpy(m + o, pl, pn); o += pn;
	m[5] = (uint8_t)((o - 7) & 0xff); m[6] = (uint8_t)((o - 7) >> 8);
	int rc = relay_send(sns_node, sns_port, m, (uint32_t)o);
	slog(1, "qmi > SNS_CLIENT_REQ txn %u (%s, %zu B protobuf) -> %s", t, what, pn, rc == 0 ? "sent" : "SEND FAILED");
	return rc;
}

/* sns_client_request_msg { suid=1, msg_id=2 fixed32, susp_config=3 {APSS=1, WAKEUP=0}, request=4 {payload=2} } */
static int
sns_request(uint64_t lo, uint64_t hi, uint32_t msg_id, const uint8_t *req, size_t rn, const char *what)
{
	uint8_t a[64], c[16], r[600], m[900];
	struct pb sa = { a, 0, sizeof(a) }, sc = { c, 0, sizeof(c) }, sr = { r, 0, sizeof(r) }, sm = { m, 0, sizeof(m) };

	pb_fixed64(&sa, 1, lo);
	pb_fixed64(&sa, 2, hi);
	pb_key(&sc, 1, 0); pb_varint(&sc, 1);           /* SNS_STD_PROCESSOR_APSS */
	pb_key(&sc, 2, 0); pb_varint(&sc, 0);           /* SNS_CLIENT_DELIVERY_WAKEUP */
	if (rn > 0) pb_bytes(&sr, 2, req, rn);
	pb_bytes(&sm, 1, a, sa.n);
	pb_fixed32(&sm, 2, msg_id);
	pb_bytes(&sm, 3, c, sc.n);
	pb_bytes(&sm, 4, r, sr.n);
	if (sm.n > sm.cap) return -1;
	return sns_send(m, sm.n, what);
}

static void
sns_suid_lookup(int s)
{
	uint8_t q8[64];
	struct pb b = { q8, 0, sizeof(q8) };
	char w[64];

	pb_bytes(&b, 1, s_type[s], strlen(s_type[s]));
	pb_bool(&b, 2, true);                           /* register_updates */
	pb_bool(&b, 3, true);                           /* default_only */
	snprintf(w, sizeof(w), "SUID lookup '%s'", s_type[s]);
	(void)sns_request(0xababababababababULL, 0xababababababababULL, MSGID_SUID_REQ, q8, b.n, w);
}

static void
sns_enable(int s, bool streaming)
{
	uint8_t c[16];
	struct pb b = { c, 0, sizeof(c) };
	char w[80];
	double rate = (s == S_ACCEL) ? 25.0 : (s == S_GYRO) ? 25.0 : 5.0;

	if (streaming) {
		pb_float(&b, 1, (float)rate);
		snprintf(w, sizeof(w), "enable %s streaming %.0f Hz", s_short[s], rate);
		(void)sns_request(sens[s].suid_lo, sens[s].suid_hi, MSGID_SENSOR_CONFIG, c, b.n, w);
	} else {
		snprintf(w, sizeof(w), "enable %s on-change", s_short[s]);
		(void)sns_request(sens[s].suid_lo, sens[s].suid_hi, MSGID_ON_CHANGE_CONFIG, NULL, 0, w);
	}
	sens[s].enabled = true;
	sens[s].enabled_at = uptime_s();
}

static void
sns_attr_req(int s)
{
	char w[48];
	snprintf(w, sizeof(w), "attributes of %s", s_short[s]);
	(void)sns_request(sens[s].suid_lo, sens[s].suid_hi, MSGID_ATTR_REQ, NULL, 0, w);
}

static void hid_publish(int s);

static void
on_suid_event(const uint8_t *d, size_t n)
{
	struct pbr r = { d, d + n };
	unsigned f, wt;
	uint64_t v;
	const uint8_t *x = NULL;
	size_t xn = 0;
	char dt[48] = "";
	uint64_t lo = 0, hi = 0;
	unsigned nsuid = 0;

	while (pbr_next(&r, &f, &wt, &v, &x, &xn)) {
		if (f == 1 && wt == 2) {
			snprintf(dt, sizeof(dt), "%.*s", (int)xn, (const char *)x);
		} else if (f == 2 && wt == 2) {
			struct pbr rs = { x, x + xn };
			unsigned f2, w2;
			uint64_t v2;
			const uint8_t *x2;
			size_t n2;
			uint64_t l = 0, h = 0;
			while (pbr_next(&rs, &f2, &w2, &v2, &x2, &n2)) {
				if (f2 == 1) l = v2;
				if (f2 == 2) h = v2;
			}
			if (nsuid++ == 0) { lo = l; hi = h; }
		}
	}
	for (int s = 0; s < S_N; s++) {
		if (strcmp(dt, s_type[s]) != 0) continue;
		slog(2, "%s: SUID event, %u sensor(s)%s%016llx%016llx", s_type[s], nsuid,
		    nsuid ? ", default " : " (none yet: drivers still probing, or no such sensor)", (unsigned long long)hi, (unsigned long long)lo);
		if (nsuid == 0 || sens[s].have_suid) return;
		sens[s].have_suid = true;
		sens[s].suid_lo = lo;
		sens[s].suid_hi = hi;
		sens[s].nsuid = nsuid;
		sns_attr_req(s);
		sns_enable(s, s == S_ACCEL || s == S_GYRO);
		if (s != S_LIGHT) hid_publish(s);              /* light: at its first event (on_sensor_event) */
		return;
	}
	slog(1, "SUID event for unexpected data type '%s' (%u)", dt, nsuid);
}

static void
on_attr_event(int s, const uint8_t *d, size_t n)
{
	struct pbr r = { d, d + n };
	unsigned f, wt;
	uint64_t v;
	const uint8_t *x;
	size_t xn;

	while (pbr_next(&r, &f, &wt, &v, &x, &xn)) {      /* attributes = 1 (repeated) */
		if (f != 1 || wt != 2) continue;
		struct pbr ra = { x, x + xn };
		unsigned f2, w2;
		uint64_t v2, id = 999;
		const uint8_t *x2;
		size_t n2;
		char str[48] = "";
		while (pbr_next(&ra, &f2, &w2, &v2, &x2, &n2)) {
			if (f2 == 1 && w2 == 0) id = v2;
			if (f2 == 2 && w2 == 2) {                /* sns_std_attr_value { values = 1 { str = 2 } } */
				struct pbr rv = { x2, x2 + n2 };
				unsigned f3, w3;
				uint64_t v3;
				const uint8_t *x3;
				size_t n3;
				while (pbr_next(&rv, &f3, &w3, &v3, &x3, &n3)) {
					if (f3 == 1 && w3 == 2) {
						struct pbr rd = { x3, x3 + n3 };
						unsigned f4, w4;
						uint64_t v4;
						const uint8_t *x4;
						size_t n4;
						while (pbr_next(&rd, &f4, &w4, &v4, &x4, &n4)) {
							if (f4 == 2 && w4 == 2) snprintf(str, sizeof(str), "%.*s", (int)n4, (const char *)x4);
						}
					}
				}
			}
		}
		if (id == 0 && str[0]) snprintf(sens[s].name, sizeof(sens[s].name), "%s", str);
		if (id == 1 && str[0]) snprintf(sens[s].vendor, sizeof(sens[s].vendor), "%s", str);
	}
	slog(2, "%s: sensor '%s' vendor '%s'", s_short[s], sens[s].name, sens[s].vendor);
}

static void hid_sample(int s);
static void orient_update(void);

/* raw fields of an event payload, for the log ("f1=v f2=v ..."; floats shown as floats) */
static void
raw_fields(const uint8_t *d, size_t n, char *out, size_t on)
{
	struct pbr r = { d, d + n };
	unsigned f, wt;
	uint64_t v;
	const uint8_t *x;
	size_t xn, o = 0;

	out[0] = 0;
	while (o + 40 < on && pbr_next(&r, &f, &wt, &v, &x, &xn)) {
		if (wt == 0) o += (size_t)snprintf(out + o, on - o, " f%u=%llu", f, (unsigned long long)v);
		else if (wt == 5) o += (size_t)snprintf(out + o, on - o, " f%u=%g", f, (double)u2f((uint32_t)v));
		else if (wt == 2 && f == 1 && xn % 4 == 0 && xn <= 32) {
			o += (size_t)snprintf(out + o, on - o, " f1=[");
			for (size_t i = 0; i + 4 <= xn && o + 20 < on; i += 4) {
				uint32_t u = (uint32_t)x[i] | (uint32_t)x[i + 1] << 8 | (uint32_t)x[i + 2] << 16 | (uint32_t)x[i + 3] << 24;
				o += (size_t)snprintf(out + o, on - o, "%s%g", i ? "," : "", (double)u2f(u));
			}
			o += (size_t)snprintf(out + o, on - o, "]");
		} else if (wt == 2) o += (size_t)snprintf(out + o, on - o, " f%u=<%zu B>", f, xn);
		else o += (size_t)snprintf(out + o, on - o, " f%u=0x%llx", f, (unsigned long long)v);
	}
}

/* near/far from the raw ADC (registry thresholds, hysteresis); the driver's flag only when no ADC came */
static void
prox_decide(struct sensor *z)
{
	if (z->prox_have_adc) {
		if (z->prox_adc >= prox_near_thr) z->prox_near = 1;
		else if (z->prox_adc <= prox_far_thr) z->prox_near = 0;
		else if (z->prox_near < 0) z->prox_near = 0;
	} else {
		z->prox_near = z->prox_flag == 1 ? 1 : 0;
	}
}

static void
on_sensor_event(int s, uint32_t msg_id, const uint8_t *d, size_t n)
{
	struct pbr r = { d, d + n };
	unsigned f, wt;
	uint64_t v;
	const uint8_t *x;
	size_t xn;
	struct sensor *z = &sens[s];
	char raw[200] = "";

	if (s >= S_LIGHT && z->events < 12) raw_fields(d, n, raw, sizeof(raw));
	z->last_msg_id = msg_id;
	if (msg_id == MSGID_SENSOR_EVENT) {
		z->nv = 0;
		while (pbr_next(&r, &f, &wt, &v, &x, &xn)) {
			if (f == 1 && wt == 5 && z->nv < 4) {
				z->v[z->nv++] = u2f((uint32_t)v);
			} else if (f == 1 && wt == 2) {        /* packed */
				for (size_t i = 0; i + 4 <= xn && z->nv < 4; i += 4) {
					uint32_t u = (uint32_t)x[i] | (uint32_t)x[i + 1] << 8 | (uint32_t)x[i + 2] << 16 | (uint32_t)x[i + 3] << 24;
					z->v[z->nv++] = u2f(u);
				}
			}
		}
		if (s == S_PROX && z->nv > 0) {
			/* std event of a proximity sensor: data[0] = SNS_PROXIMITY_EVENT_TYPE (0 far, 1 near), data[1] = raw ADC */
			z->prox_flag = z->v[0] >= 0.5 ? 1 : 0;
			if (z->nv > 1) { z->prox_adc = (int)z->v[1]; z->prox_have_adc = true; }
			prox_decide(z);
		}
	} else if ((msg_id == MSGID_PROX_EVENT || msg_id == MSGID_PROX_EVENT_RECURRENT) && s == S_PROX) {
		while (pbr_next(&r, &f, &wt, &v, &x, &xn)) {
			if (f == 1 && wt == 0) z->prox_flag = (v == 1) ? 1 : 0;   /* SNS_PROXIMITY_EVENT_TYPE_NEAR = 1 */
			if (f == 2 && wt == 0) { z->prox_adc = (int)(int64_t)v; z->prox_have_adc = true; }
		}
		prox_decide(z);
	} else {
		return;
	}
	z->events++;
	if (s == S_LIGHT && z->events == 1) hid_publish(S_LIGHT);
	if (z->events == 1 || (s >= S_LIGHT)) {
		if (s == S_PROX) {
			slog(z->events <= 20 ? 2 : 0, "prox: event #%u (msg %u) %s (adc %d%s, driver flag %s, near >= %.0f far <= %.0f)%s%s", z->events, msg_id,
			    z->prox_near == 1 ? "NEAR" : z->prox_near == 0 ? "FAR" : "?", z->prox_adc, z->prox_have_adc ? "" : " not sent",
			    z->prox_flag == 1 ? "near" : z->prox_flag == 0 ? "far" : "?", prox_near_thr, prox_far_thr, raw[0] ? " raw" : "", raw);
		} else if (s == S_LIGHT) {
			slog(z->events <= 20 ? 2 : 0, "light: event #%u (msg %u) %.1f lux%s%s", z->events, msg_id, z->nv ? z->v[0] : -1.0,
			    raw[0] ? " raw" : "", raw);
		} else {
			slog(2, "%s: first event %.3f %.3f %.3f", s_short[s], z->v[0], z->v[1], z->v[2]);
		}
	}
	hid_sample(s);
	if (s == S_ACCEL) orient_update();
}

static void
on_client_event_msg(const uint8_t *d, size_t n)
{
	struct pbr r = { d, d + n };
	unsigned f, wt;
	uint64_t v, lo = 0, hi = 0;
	const uint8_t *x;
	size_t xn;

	while (pbr_next(&r, &f, &wt, &v, &x, &xn)) {
		if (f == 1 && wt == 2) {
			struct pbr rs = { x, x + xn };
			unsigned f2, w2;
			uint64_t v2;
			const uint8_t *x2;
			size_t n2;
			while (pbr_next(&rs, &f2, &w2, &v2, &x2, &n2)) {
				if (f2 == 1) lo = v2;
				if (f2 == 2) hi = v2;
			}
		} else if (f == 2 && wt == 2) {
			struct pbr re = { x, x + xn };
			unsigned f2, w2;
			uint64_t v2;
			const uint8_t *x2 = NULL;
			size_t n2 = 0, pn = 0;
			const uint8_t *pl = NULL;
			uint32_t mid = 0;
			while (pbr_next(&re, &f2, &w2, &v2, &x2, &n2)) {
				if (f2 == 1) mid = (uint32_t)v2;
				if (f2 == 3 && w2 == 2) { pl = x2; pn = n2; }
			}
			if (lo == 0xababababababababULL && hi == 0xababababababababULL) {
				if (mid == MSGID_SUID_EVENT && pl) on_suid_event(pl, pn);
				continue;
			}
			int s;
			for (s = 0; s < S_N; s++) {
				if (sens[s].have_suid && sens[s].suid_lo == lo && sens[s].suid_hi == hi) break;
			}
			if (s == S_N) { unknown_events++; continue; }
			if (mid == MSGID_ATTR_EVENT && pl) on_attr_event(s, pl, pn);
			else if (mid == MSGID_SENSOR_EVENT || mid == MSGID_PROX_EVENT || mid == MSGID_PROX_EVENT_RECURRENT) on_sensor_event(s, mid, pl ? pl : (const uint8_t *)"", pn);
			else if (mid == MSGID_PHYS_CONFIG_EVENT) slog(1, "%s: physical config event (%zu B)", s_short[s], pn);
			else if (mid == MSGID_ERROR_EVENT || mid == MSGID_FLUSH_EVENT) slog(2, "%s: msg %u (error/flush) %zu B", s_short[s], mid, pn);
			else slog(1, "%s: msg %u, %zu B", s_short[s], mid, pn);
		}
	}
}

static void
on_qmi(const uint8_t *m, size_t n)
{
	if (n < 7) return;
	uint8_t type = m[0];
	uint16_t t = (uint16_t)(m[1] | m[2] << 8), id = (uint16_t)(m[3] | m[4] << 8), len = (uint16_t)(m[5] | m[6] << 8);
	const uint8_t *p = m + 7, *e = m + 7 + (len < n - 7 ? len : n - 7);
	uint16_t res = 0, err = 0;
	uint64_t client_id = 0;

	if (type == 2) {
		while (p + 3 <= e) {
			uint8_t tt = p[0];
			uint16_t tl = (uint16_t)(p[1] | p[2] << 8);
			p += 3;
			if (p + tl > e) break;
			if (tt == 0x02 && tl >= 4) { res = (uint16_t)(p[0] | p[1] << 8); err = (uint16_t)(p[2] | p[3] << 8); }
			if (tt == 0x10 && tl >= 8) memcpy(&client_id, p, 8);
			p += tl;
		}
		qmi_resp++;
		if (res != 0) qmi_resp_err++;
		slog(qmi_resp <= 16 || res ? 1 : 0, "qmi < response txn %u msg 0x%x: result %u error %u client_id %llu",
		    t, id, res, err, (unsigned long long)client_id);
		return;
	}
	if (type == 4 && (id == QMI_SNS_CLIENT_REPORT_IND || id == QMI_SNS_CLIENT_JUMBO_IND)) {
		qmi_ind++;
		while (p + 3 <= e) {
			uint8_t tt = p[0];
			uint16_t tl = (uint16_t)(p[1] | p[2] << 8);
			p += 3;
			if (p + tl > e) break;
			if (tt == 0x02 && tl >= 2) {
				uint16_t pn = (uint16_t)(p[0] | p[1] << 8);
				if ((size_t)pn + 2 <= tl) on_client_event_msg(p + 2, pn);
			}
			p += tl;
		}
		return;
	}
	slog(1, "qmi < type %u msg 0x%x len %u (ignored)", type, id, len);
}

static void
relay_read(void)
{
	for (;;) {
		ssize_t r = recv(relay_fd, rxbuf + rx_len, sizeof(rxbuf) - rx_len, 0);
		if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
			slog(2, "relay closed (r=%zd errno %d): exiting, adspd restarts sensord", r, errno);
			exit(3);
		}
		if (r < 0) return;
		rx_len += (size_t)r;
		while (rx_len >= sizeof(struct relay_hdr)) {
			struct relay_hdr h;
			memcpy(&h, rxbuf, sizeof(h));
			if (h.len > 16384) { slog(2, "relay: bad len %u", h.len); exit(4); }
			if (rx_len < sizeof(h) + h.len) break;
			if (h.type == T_NEW_SERVER && h.service == SNS_SVC && !sns_up) {
				sns_node = h.node; sns_port = h.port; sns_up = true;
				slog(2, "SNS client service 0x190 (inst 0x%x) at ADSP %u:0x%x: SUID lookups", h.instance, h.node, h.port);
				for (int s = 0; s < S_N; s++) sns_suid_lookup(s);
			} else if (h.type == T_DEL_SERVER && h.service == SNS_SVC) {
				slog(2, "SNS client service gone (ADSP restart?): exiting");
				exit(5);
			} else if (h.type == T_DATA && sns_up && h.node == sns_node && h.port == sns_port) {
				on_qmi(rxbuf + sizeof(h), h.len);
			}
			memmove(rxbuf, rxbuf + sizeof(h) + h.len, rx_len - sizeof(h) - h.len);
			rx_len -= sizeof(h) + h.len;
		}
	}
}

/* ------------------------------------------------------------------ iOS HID (HID.framework, private) */

@protocol HIDVirtualEventServiceDelegate <NSObject>
- (BOOL)setProperty:(id)value forKey:(NSString *)key forService:(id)service;
- (id)propertyForKey:(NSString *)key forService:(id)service;
- (id)copyEventMatching:(NSDictionary *)matching forService:(id)service;
- (BOOL)setOutputEvent:(id)event forService:(id)service;
- (void)notification:(NSInteger)type withProperty:(NSDictionary *)property forService:(id)service;
@end

@protocol SensVirtualService <NSObject>
- (void)setCancelHandler:(void (^)(void))handler;
- (void)setDispatchQueue:(dispatch_queue_t)queue;
- (void)activate;
- (void)cancel;
- (BOOL)dispatchEvent:(id)event;
@property (readonly) uint64_t serviceID;
@property (weak) id delegate;
@end

@protocol SensHIDEventFactory <NSObject>
+ (id)accelerometerEvent:(uint64_t)timestamp x:(double)x y:(double)y z:(double)z options:(uint32_t)options;
+ (id)gyroEvent:(uint64_t)timestamp x:(double)x y:(double)y z:(double)z options:(uint32_t)options;
+ (id)ambientLightSensorEvent:(uint64_t)timestamp level:(uint32_t)level options:(uint32_t)options;
+ (id)proximityEvent:(uint64_t)timestamp detectionMask:(uint16_t)detectionMask options:(uint32_t)options;
@end

@protocol SensFBS <NSObject>
+ (id)serviceWithDefaultShellEndpoint;
+ (id)optionsWithDictionary:(NSDictionary *)dictionary;
- (void)openApplication:(NSString *)bundleID withOptions:(id)options completion:(void (^)(id process, NSError *error))completion;
@end

@protocol SensLSWorkspace <NSObject>
+ (id)defaultWorkspace;
- (BOOL)openApplicationWithBundleID:(NSString *)bundleID;
@end

@interface SensHIDDelegate : NSObject <HIDVirtualEventServiceDelegate>
@property (nonatomic) int kind;
@end

static Class c_virt, c_event;
static id<SensVirtualService> hid_svc[S_N];
static SensHIDDelegate *hid_del[S_N];
static const unsigned hid_usage[S_N] = { 3, 9, 4, 8 };
static uint64_t last_dispatch_ns[S_N];

static id hid_make_event(int s);
static void hid_terminated_later(int s);

@implementation SensHIDDelegate
- (BOOL)setProperty:(id)value forKey:(NSString *)key forService:(id)service
{
	int s = self.kind;
	if ([key isEqualToString:@"ReportInterval"] && [value respondsToSelector:@selector(unsignedLongLongValue)]) {
		sens[s].report_interval_us = [value unsignedLongLongValue];
	}
	slog(2, "hid %s: event system setProperty %s = %s (a client of backboardd's HID system opened/changed the stream)",
	    s_short[s], key.UTF8String, [[value description] UTF8String] ?: "nil");
	return YES;
}
- (id)propertyForKey:(NSString *)key forService:(id)service
{
	int s = self.kind;
	static NSArray *names;
	if (!names) names = @[ @"davinci accelerometer (sensord)", @"davinci gyroscope (sensord)", @"davinci ambient light (sensord)", @"davinci proximity (sensord)" ];
	if ([key isEqualToString:@"PrimaryUsagePage"]) return @(0xff00);
	if ([key isEqualToString:@"PrimaryUsage"]) return @(hid_usage[s]);
	if ([key isEqualToString:@"DeviceUsagePairs"]) return @[ @{ @"DeviceUsagePage": @(0xff00), @"DeviceUsage": @(hid_usage[s]) } ];
	if ([key isEqualToString:@"Built-In"]) return @YES;
	if ([key isEqualToString:@"Transport"]) return @"SPU";
	if ([key isEqualToString:@"Product"]) return names[s];
	if ([key isEqualToString:@"Manufacturer"]) return @"IOS-26-Hot davinci";
	if ([key isEqualToString:@"ReportInterval"]) return @(sens[s].report_interval_us);
	if ([key isEqualToString:@"IMULocationID"]) return @0;
	if ([key isEqualToString:@"LocationID"]) return @(0x5e450000u + (unsigned)s);
	return nil;
}
- (id)copyEventMatching:(NSDictionary *)matching forService:(id)service
{
	return hid_make_event(self.kind);
}
- (BOOL)setOutputEvent:(id)event forService:(id)service
{
	return NO;
}
- (void)notification:(NSInteger)type withProperty:(NSDictionary *)property forService:(id)service
{
	int s = self.kind;
	if (type == 10) sens[s].hid_enumerated = true;
	slog(2, "hid %s: notification %s (type %ld, service id 0x%llx)%s%s", s_short[s], type == 10 ? "ENUMERATED in the HID event system" :
	    type == 11 ? "TERMINATED" : "other", (long)type, (unsigned long long)[(id<SensVirtualService>)service serviceID],
	    property.count ? " property " : "", property.count ? [[[property description] stringByReplacingOccurrencesOfString:@"\n" withString:@" "] UTF8String] : "");
	if (type == 11 && service == (id)hid_svc[s]) {
		sens[s].hid_terminated++;
		hid_terminated_later(s);
	}
}
@end

static void
hid_init(void)
{
	const char *paths[] = { "/System/Library/PrivateFrameworks/HID.framework/HID", "/System/Library/Frameworks/HID.framework/HID", NULL };
	for (int i = 0; paths[i]; i++) {
		if (dlopen(paths[i], RTLD_NOW)) {
			slog(1, "hid: loaded %s", paths[i]);
			break;
		}
	}
	c_virt = NSClassFromString(@"HIDVirtualEventService");
	c_event = NSClassFromString(@"HIDEvent");
	slog(2, "hid: HIDVirtualEventService %s, HIDEvent %s, accel factory %s", c_virt ? "found" : "MISSING", c_event ? "found" : "MISSING",
	    (c_event && [c_event respondsToSelector:@selector(accelerometerEvent:x:y:z:options:)]) ? "ok" : "MISSING");
}

static void hid_publish_inner(int s);

/* what backboardd's HID event system lists with usage page 0xff00 (IOKit IOHIDEventSystemClient, resolved at run time) */
static void
hid_list_services(void)
{
	void *iok = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_NOW);
	void *(*mk)(CFAllocatorRef) = iok ? (void *(*)(CFAllocatorRef))dlsym(iok, "IOHIDEventSystemClientCreateSimpleClient") : NULL;
	CFArrayRef (*copy)(void *) = iok ? (CFArrayRef (*)(void *))dlsym(iok, "IOHIDEventSystemClientCopyServices") : NULL;
	CFTypeRef (*prop)(void *, CFStringRef) = iok ? (CFTypeRef (*)(void *, CFStringRef))dlsym(iok, "IOHIDServiceClientCopyProperty") : NULL;
	if (!mk || !copy || !prop) {
		slog(2, "hid: IOHIDEventSystemClient API not found (listing skipped)");
		return;
	}
	void *cl = mk(kCFAllocatorDefault);
	NSArray *svcs = cl ? CFBridgingRelease(copy(cl)) : nil;
	unsigned n = 0;
	NSMutableString *m = [NSMutableString string];
	for (id sv in svcs) {
		NSNumber *up = CFBridgingRelease(prop((__bridge void *)sv, CFSTR("PrimaryUsagePage")));
		NSNumber *u = CFBridgingRelease(prop((__bridge void *)sv, CFSTR("PrimaryUsage")));
		NSString *p = CFBridgingRelease(prop((__bridge void *)sv, CFSTR("Product")));
		if (up.unsignedIntValue == 0xff00 && (u.unsignedIntValue == 3 || u.unsignedIntValue == 4 || u.unsignedIntValue == 8 || u.unsignedIntValue == 9)) {
			n++;
			[m appendFormat:@" [0xff00/%u %@]", u.unsignedIntValue, p ?: @"?"];
		}
	}
	slog(2, "hid: the event system lists %lu services, %u sensor-type (0xff00/3,4,8,9):%s", (unsigned long)svcs.count, n, m.UTF8String);
	if (cl) CFRelease(cl);
}

static void
hid_publish(int s)
{
	@try {
		hid_publish_inner(s);
	} @catch (NSException *e) {
		slog(2, "hid %s: exception %s: %s", s_short[s], e.name.UTF8String, e.reason.UTF8String ?: "");
	}
	static bool listed;
	if (!listed && hid_svc[s]) {
		listed = true;
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 8 * NSEC_PER_SEC), q, ^{ hid_list_services(); });
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 90 * NSEC_PER_SEC), q, ^{ hid_list_services(); });
	}
}

static void
hid_publish_inner(int s)
{
	if (!c_virt || hid_svc[s]) return;
	if (hid_off[0] && strstr(hid_off, s_short[s])) {
		slog(2, "hid %s: not published (hid_off=%s in %s): values logged only", s_short[s], hid_off, CONF_PATH);
		return;
	}
	if (s == S_PROX && !hid_prox) {
		slog(2, "hid prox: not published (0xff00/8 made backboardd abort in capteurs3: -[NSNull applyUIMode:]); values logged only, "
		    "hid_prox=1 in %s publishes it", CONF_PATH);
		return;
	}
	id<SensVirtualService> v = [[c_virt alloc] init];
	if (!v) {
		slog(2, "hid %s: HIDVirtualEventService init returned nil (entitlement com.apple.private.hid.client.event-dispatch?)", s_short[s]);
		return;
	}
	SensHIDDelegate *d = [SensHIDDelegate new];
	d.kind = s;
	hid_del[s] = d;
	v.delegate = d;
	[v setDispatchQueue:q];
	[v setCancelHandler:^{ slog(2, "hid %s: service cancelled", s_short[s]); }];
	[v activate];
	hid_svc[s] = v;
	sens[s].service_id = v.serviceID;
	slog(2, "hid %s: virtual service 0xff00/%u built-in activated (service id 0x%llx)", s_short[s], hid_usage[s],
	    (unsigned long long)v.serviceID);
}

/* accel/gyro service terminated by the event system (backboardd restarted): published again 10 s later, at most 3 times */
static void
hid_terminated_later(int s)
{
	if (s > S_GYRO || sens[s].hid_republished >= 3) {
		slog(2, "hid %s: terminated %u time(s): not published again", s_short[s], sens[s].hid_terminated);
		return;
	}
	sens[s].hid_republished++;
	slog(2, "hid %s: terminated by the event system: published again in 10 s (#%u)", s_short[s], sens[s].hid_republished);
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 10 * NSEC_PER_SEC), q, ^{
		id<SensVirtualService> old = hid_svc[s];
		hid_svc[s] = nil;
		@try {
			[old cancel];
			hid_publish_inner(s);
		} @catch (NSException *e) {
			slog(2, "hid %s: exception while publishing again: %s", s_short[s], e.reason.UTF8String ?: "");
		}
		if (hid_svc[s]) hid_sample(s);
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), q, ^{ hid_list_services(); });
	});
}

static void
ios_gravity(double out[3])
{
	if (fake_active) {
		memcpy(out, fake_g, sizeof(fake_g));
		return;
	}
	/* SEE reports Android axes in m/s^2, reaction force (upright portrait: y = +9.81); iOS: gravity in g (0,-1,0) */
	for (int i = 0; i < 3; i++) out[i] = -sens[S_ACCEL].v[i] / G_MS2;
}

/* what an iPhone would call this pose (iOS gravity in g): flat, portrait, upside down, landscape */
static const char *
pose_name(const double g[3])
{
	if (fabs(g[0]) < 1e-6 && fabs(g[1]) < 1e-6 && fabs(g[2]) < 1e-6) return "no data";
	if (g[2] < -0.8) return "face up (flat)";
	if (g[2] > 0.8) return "face down";
	if (fabs(g[1]) >= fabs(g[0])) return g[1] < 0 ? "portrait" : "portrait upside down";
	return g[0] < 0 ? "landscape (gravity -x, turned 90)" : "landscape (gravity +x, turned 270)";
}


/* ------------------------------------------------------------------ orientation bridge (capteurs4) */

static const char *
orient_name(int o)
{
	switch (o) {
	case 1: return "portrait";
	case 2: return "portrait upside down";
	case 3: return "landscape left (home button right, gravity -x)";
	case 4: return "landscape right (home button left, gravity +x)";
	case 5: return "face up";
	case 6: return "face down";
	}
	return "unknown";
}

/* iOS gravity (g) -> UIDeviceOrientation 1..4, 0 = no data, -1 = flat or ambiguous (keep the previous one) */
static int
orient_classify(const double g[3])
{
	double nn = sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
	if (nn < 0.3) return 0;
	double gx = g[0] / nn, gy = g[1] / nn, gz = g[2] / nn;
	if (fabs(gz) > 0.80) return -1;                         /* within ~37 degrees of flat */
	if (fabs(gy) >= 1.4 * fabs(gx)) return gy < 0 ? 1 : 2;  /* more than ~55 degrees from landscape */
	if (fabs(gx) >= 1.4 * fabs(gy)) {
		int o = gx < 0 ? 3 : 4;
		return orient_swap ? 7 - o : o;
	}
	return -1;
}

static void
orient_post(int o, const char *why)
{
	uint32_t r1, r2;
	uint64_t back = 0;

	if (orient_tok < 0) {
		uint32_t rc = notify_register_check(RAWORIENT_NAME, &orient_tok);
		if (rc != NOTIFY_STATUS_OK) {
			slog(2, "orient: notify_register_check(%s) -> %u: bridge off", RAWORIENT_NAME, rc);
			orient_tok = -1;
			orient_on = 0;
			return;
		}
	}
	r1 = notify_set_state(orient_tok, (uint64_t)o);
	r2 = notify_post(RAWORIENT_NAME);
	(void)notify_get_state(orient_tok, &back);
	orient_posts++;
	orient_last_post = uptime_s();
	bool change = strcmp(why, "change") == 0;
	slog(change || orient_posts <= 12 ? 2 : (orient_posts % 30 == 0 ? 1 : 0),
	    "orient: %s -> device orientation %d = %s posted to %s (set_state %u, post %u, readback %llu, post #%u)",
	    why, o, orient_name(o), RAWORIENT_NAME, r1, r2, (unsigned long long)back, orient_posts);
}

static void
orient_update(void)
{
	double g[3];
	int c;

	if (!orient_on) return;
	ios_gravity(g);
	c = orient_classify(g);
	if (c <= 0 || c == orient_cur) {
		orient_cand = 0;
		orient_cand_n = 0;
		return;
	}
	if (c != orient_cand) {
		orient_cand = c;
		orient_cand_n = 0;
	}
	if (++orient_cand_n >= (fake_active ? 1u : 5u)) {
		slog(2, "orient: gravity %+.2f %+.2f %+.2f g%s = %s (was %s)", g[0], g[1], g[2], fake_active ? " FAKE" : "", orient_name(c),
		    orient_name(orient_cur));
		orient_cur = c;
		orient_cand = 0;
		orient_cand_n = 0;
		orient_post(c, "change");
	}
}

/* what iOS keeps about rotation lock / orientation: notify states and the preference keys that mention it */
static void
orient_report(const char *when)
{
	@autoreleasepool {
	int t1 = -1, t2 = -1;
	uint64_t s1 = 0, s2 = 0;
	NSMutableString *m = [NSMutableString string];

	if (notify_register_check(RAWORIENT_NAME, &t1) == NOTIFY_STATUS_OK) { (void)notify_get_state(t1, &s1); notify_cancel(t1); }
	if (notify_register_check(ORIENTLOCK_NAME, &t2) == NOTIFY_STATUS_OK) { (void)notify_get_state(t2, &s2); notify_cancel(t2); }
	NSArray *files = @[ @"/private/var/mobile/Library/Preferences/com.apple.springboard.plist",
	                    @"/private/var/mobile/Library/Preferences/com.apple.backboardd.plist",
	                    @"/private/var/mobile/Library/Preferences/com.apple.UIKit.plist" ];
	for (NSString *fp in files) {
		NSDictionary *d = [NSDictionary dictionaryWithContentsOfFile:fp];
		for (NSString *k in d) {
			if (![k isKindOfClass:[NSString class]]) continue;
			NSString *lk = k.lowercaseString;
			if ([lk containsString:@"orientation"] || [lk containsString:@"rotation"]) {
				[m appendFormat:@" %@:%@=%@", fp.lastPathComponent.stringByDeletingPathExtension, k, d[k]];
			}
		}
	}
	slog(2, "orient %s: notify %s = %llu, %s = %llu ; preference keys:%s", when, RAWORIENT_NAME, (unsigned long long)s1, ORIENTLOCK_NAME,
	    (unsigned long long)s2, m.length ? m.UTF8String : " none (rotation lock never set = off)");
	}
}

static id
hid_make_event(int s)
{
	uint64_t ts = mach_absolute_time();
	if (!c_event) return nil;
	switch (s) {
	case S_ACCEL: {
		double g[3];
		ios_gravity(g);
		return [(Class<SensHIDEventFactory>)c_event accelerometerEvent:ts x:g[0] y:g[1] z:g[2] options:0];
	}
	case S_GYRO:
		return [(Class<SensHIDEventFactory>)c_event gyroEvent:ts x:sens[S_GYRO].v[0] y:sens[S_GYRO].v[1] z:sens[S_GYRO].v[2] options:0];
	case S_LIGHT:
		return [(Class<SensHIDEventFactory>)c_event ambientLightSensorEvent:ts level:(uint32_t)fmax(0, sens[S_LIGHT].v[0]) options:0];
	case S_PROX:
		/* kIOHIDProximityDetectionLargeBodyContact (0x1) when near the ear / face; 0 = nothing */
		return [(Class<SensHIDEventFactory>)c_event proximityEvent:ts detectionMask:(uint16_t)(sens[S_PROX].prox_near == 1 ? 0x1 : 0) options:0];
	}
	return nil;
}

static void
hid_sample(int s)
{
	struct sensor *z = &sens[s];
	uint64_t now = mach_absolute_time();
	static mach_timebase_info_data_t tb;
	if (!hid_svc[s]) return;
	if (tb.denom == 0) mach_timebase_info(&tb);
	uint64_t now_ns = now * tb.numer / tb.denom;
	/* streams: at most every 40 ms while a client set ReportInterval, else once a second (the event system gates) */
	if (s <= S_GYRO) {
		uint64_t min_ns = z->report_interval_us ? 39000000ULL : 1000000000ULL;
		if (now_ns - last_dispatch_ns[s] < min_ns) return;
	}
	last_dispatch_ns[s] = now_ns;
	id ev = hid_make_event(s);
	BOOL ok = ev ? [hid_svc[s] dispatchEvent:ev] : NO;
	if (ok) z->hid_dispatched++; else z->hid_failed++;
	if (z->hid_dispatched + z->hid_failed == 1) {
		slog(2, "hid %s: first dispatchEvent -> %s", s_short[s], ok ? "YES" : "NO");
	}
}

/* ------------------------------------------------------------------ test mode: open an app, fake gravity */

static void
conf_load(void)
{
	FILE *f = fopen(CONF_PATH, "r");
	char l[256];
	if (!f) return;
	while (fgets(l, sizeof(l), f)) {
		if (l[0] == '#') continue;
		sscanf(l, "fake_gravity_at=%lf", &fake_at);
		sscanf(l, "fake_gravity_for=%lf", &fake_for);
		sscanf(l, "fake_gravity=%lf,%lf,%lf", &fake_g[0], &fake_g[1], &fake_g[2]);
		sscanf(l, "open_app_at=%lf", &open_at);
		if (sscanf(l, "open_app=%127s", open_app) == 1) {}
		if (sscanf(l, "hid_off=%63s", hid_off) == 1) {}
		sscanf(l, "orient=%d", &orient_on);
		sscanf(l, "orient_swap=%d", &orient_swap);
		sscanf(l, "prox_near=%lf", &prox_near_thr);
		sscanf(l, "prox_far=%lf", &prox_far_thr);
		sscanf(l, "hid_prox=%d", &hid_prox);
	}
	fclose(f);
	slog(2, "conf %s: open '%s' at %.0f s, gravity (%.2f,%.2f,%.2f) g from %.0f s for %.0f s, HID off for '%s', orient %d swap %d, "
	    "prox near >= %.0f far <= %.0f, hid_prox %d", CONF_PATH, open_app, open_at, fake_g[0], fake_g[1], fake_g[2], fake_at, fake_for, hid_off,
	    orient_on, orient_swap, prox_near_thr, prox_far_thr, hid_prox);
}

static void
open_application_fallback(NSString *b)
{
	void *sbs = dlopen("/System/Library/PrivateFrameworks/SpringBoardServices.framework/SpringBoardServices", RTLD_NOW);
	int (*launch)(CFStringRef, Boolean) = sbs ? (int (*)(CFStringRef, Boolean))dlsym(sbs, "SBSLaunchApplicationWithIdentifier") : NULL;
	if (launch) {
		int rc = launch((__bridge CFStringRef)b, false);
		slog(2, "test: SBSLaunchApplicationWithIdentifier(%s) -> %d", b.UTF8String, rc);
		if (rc == 0) return;
	}
	dlopen("/System/Library/Frameworks/MobileCoreServices.framework/MobileCoreServices", RTLD_NOW);
	Class W = NSClassFromString(@"LSApplicationWorkspace");
	if (W && [W respondsToSelector:@selector(defaultWorkspace)]) {
		id<SensLSWorkspace> ws = [(Class<SensLSWorkspace>)W defaultWorkspace];
		BOOL ok = [ws respondsToSelector:@selector(openApplicationWithBundleID:)] ? [ws openApplicationWithBundleID:b] : NO;
		slog(2, "test: LSApplicationWorkspace openApplicationWithBundleID(%s) -> %s", b.UTF8String, ok ? "YES" : "NO");
	} else {
		slog(2, "test: no LSApplicationWorkspace either: %s not opened", b.UTF8String);
	}
}

static void
open_application(const char *bid)
{
	NSString *b = [NSString stringWithUTF8String:bid];
	void *fbs = dlopen("/System/Library/PrivateFrameworks/FrontBoardServices.framework/FrontBoardServices", RTLD_NOW);
	Class S = NSClassFromString(@"FBSOpenApplicationService");
	Class O = NSClassFromString(@"FBSOpenApplicationOptions");
	slog(2, "test: open %s (FrontBoardServices %s, FBSOpenApplicationService %s)", bid, fbs ? "loaded" : "absent", S ? "found" : "MISSING");
	if (S) {
		id<SensFBS> svc = [S respondsToSelector:@selector(serviceWithDefaultShellEndpoint)] ? [(Class<SensFBS>)S serviceWithDefaultShellEndpoint] : [S new];
		id opts = nil;
		if (O && [O respondsToSelector:@selector(optionsWithDictionary:)]) {
			opts = [(Class<SensFBS>)O optionsWithDictionary:@{ @"__UnlockDevice": @YES, @"__ActivateSuspended": @NO }];
		}
		if (svc && [svc respondsToSelector:@selector(openApplication:withOptions:completion:)]) {
			[svc openApplication:b withOptions:opts completion:^(id proc, NSError *err) {
				slog(2, "test: FBSOpenApplicationService %s -> %s", b.UTF8String, err ? [[err description] UTF8String] : "OPENED");
				if (err) dispatch_async(q, ^{ open_application_fallback(b); });
			}];
			return;
		}
	}
	open_application_fallback(b);
}

static void
tick(void)
{
	double t = uptime_s();
	static double last_report;

	if (open_at >= 0 && !opened && open_app[0] && t >= open_at) {
		opened = true;
		open_application(open_app);
	}
	if (fake_at >= 0 && t >= fake_at && t < fake_at + fake_for && !fake_active) {
		fake_active = true;
		last_dispatch_ns[S_ACCEL] = 0;
		slog(2, "test: gravity replaced by (%.2f,%.2f,%.2f) g for %.0f s (as if the phone were turned)", fake_g[0], fake_g[1], fake_g[2], fake_for);
	} else if (fake_active && t >= fake_at + fake_for) {
		fake_active = false;
		slog(2, "test: real gravity again");
	}
	if (fake_active && hid_svc[S_ACCEL]) {
		hid_sample(S_ACCEL);                            /* keep streaming the fake pose even without SNS events */
	}
	if (fake_active) orient_update();
	if (orient_on && orient_cur > 0 && t - orient_last_post >= 10) {
		orient_post(orient_cur, "repeat");               /* a BKSAccelerometer enabled after the change still gets it */
	}
	static bool rep30, rep_open, rep600;
	if (!rep30 && t >= 30) { rep30 = true; orient_report("30 s"); }
	if (!rep_open && open_at >= 0 && t >= open_at + 3) { rep_open = true; orient_report("after the app opened"); }
	if (!rep600 && t >= 600) { rep600 = true; orient_report("600 s"); }
	/* on-change sensors silent 15 s after enable: retry once as a 5 Hz stream */
	for (int s = S_LIGHT; s <= S_PROX; s++) {
		if (sens[s].enabled && !sens[s].streaming_retry && sens[s].events == 0 && t - sens[s].enabled_at > 15) {
			sens[s].streaming_retry = true;
			slog(2, "%s: no event 15 s after on-change enable: retrying as a 5 Hz stream", s_short[s]);
			sns_enable(s, true);
		}
	}
	if (t - last_report >= 10) {
		last_report = t;
		double g[3];
		ios_gravity(g);
		slog(t < 600 ? 2 : 1,
		    "accel %+.2f %+.2f %+.2f m/s2 (iOS g %+.2f %+.2f %+.2f%s = %s, %u ev, hid %u/%u, RI %llu us) gyro %+.3f %+.3f %+.3f rad/s (%u ev) "
		    "light %.1f lux (%u ev) prox %s adc %d (%u ev) qmi resp %u/%u err, ind %u, unk ev %u ; orient %d %s (%u posts)",
		    sens[S_ACCEL].v[0], sens[S_ACCEL].v[1], sens[S_ACCEL].v[2], g[0], g[1], g[2], fake_active ? " FAKE" : "", pose_name(g),
		    sens[S_ACCEL].events, sens[S_ACCEL].hid_dispatched, sens[S_ACCEL].hid_failed,
		    (unsigned long long)sens[S_ACCEL].report_interval_us,
		    sens[S_GYRO].v[0], sens[S_GYRO].v[1], sens[S_GYRO].v[2], sens[S_GYRO].events,
		    sens[S_LIGHT].v[0], sens[S_LIGHT].events,
		    sens[S_PROX].prox_near == 1 ? "NEAR" : sens[S_PROX].prox_near == 0 ? "FAR" : "?", sens[S_PROX].prox_adc, sens[S_PROX].events,
		    qmi_resp, qmi_resp_err, qmi_ind, unknown_events, orient_cur, orient_on ? "on" : "off", orient_posts);
	}
}

int
main(int argc, char **argv)
{
	@autoreleasepool {
		struct sockaddr_un a;

		setvbuf(stdout, NULL, _IOLBF, 0);
		for (int s = 0; s < S_N; s++) { sens[s].prox_near = -1; sens[s].prox_flag = -1; }
		slog(2, "sensord start (pid %d, capteurs4): SNS over %s -> HID 0xff00/3 accel, /9 gyro, /4 light, /8 prox ; orientation -> %s",
		    getpid(), RELAY_SOCK, RAWORIENT_NAME);
		q = dispatch_queue_create("sensord", DISPATCH_QUEUE_SERIAL);
		conf_load();
		hid_init();
		for (int i = 0;; i++) {
			relay_fd = socket(AF_UNIX, SOCK_STREAM, 0);
			memset(&a, 0, sizeof(a));
			a.sun_family = AF_UNIX;
			strlcpy(a.sun_path, RELAY_SOCK, sizeof(a.sun_path));
			if (relay_fd >= 0 && connect(relay_fd, (struct sockaddr *)&a, sizeof(a)) == 0) break;
			if (relay_fd >= 0) close(relay_fd);
			if (i == 120) { slog(2, "no %s after 120 s: exiting", RELAY_SOCK); return 2; }
			sleep(1);
		}
		fcntl(relay_fd, F_SETFL, fcntl(relay_fd, F_GETFL) | O_NONBLOCK);
		slog(2, "connected to %s", RELAY_SOCK);
		src_rd = dispatch_source_create(DISPATCH_SOURCE_TYPE_READ, (uintptr_t)relay_fd, 0, q);
		dispatch_source_set_event_handler(src_rd, ^{ relay_read(); });
		dispatch_resume(src_rd);
		src_tm = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, q);
		dispatch_source_set_timer(src_tm, dispatch_time(DISPATCH_TIME_NOW, 0), 100 * NSEC_PER_MSEC, 20 * NSEC_PER_MSEC);
		dispatch_source_set_event_handler(src_tm, ^{ tick(); });
		dispatch_resume(src_tm);
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 20 * NSEC_PER_SEC), q, ^{
			if (!sns_up) slog(2, "no SNS service 0x190 announced by the relay after 20 s (ADSP sensors PD down?)");
		});
	}
	dispatch_main();
	(void)argc; (void)argv;
	return 0;
}
