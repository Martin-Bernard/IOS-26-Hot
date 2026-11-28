/*
 * heure.c - davinci heure1: the phone's clock from the network (SNTP), kept across boots by an RTC offset on disk.
 * See heure.h. Lines "[ms] HEURE: ..." on stdout (wland.log; the console mirror lets them pass with the GPS budget).
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netdb.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#ifdef __APPLE__
#include <sys/sysctl.h>
#endif
#include "heure.h"
#include "gnss.h"
#include "link.h"

#ifndef HEURE_FILE
#define HEURE_FILE	"/private/var/local/heure.off"
#endif
#define NTP_UNIX	2208988800ull		/* 1900 -> 1970 */
#define RESYNC_S	(6 * 3600)

#ifndef HEURE_TEST
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static uint64_t fresh_utc_ms;			/* for gnss.c, handed over on the main thread */
static int fresh;
static double boot_off;				/* sweetrtcoff of this boot */
static double applied;				/* seconds wland added to the clock since boot */
static double saved = -1;			/* what HEURE_FILE holds (-1: nothing) */
#endif

__attribute__((unused, format(printf, 1, 2))) static void say(const char *fmt, ...)
{
	char l[300];
	int o = snprintf(l, sizeof(l), "[%6llu] HEURE: ", (unsigned long long)link_ms());
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(l + o, sizeof(l) - (size_t)o - 1, fmt, ap);
	va_end(ap);
	size_t n = strlen(l);
	l[n++] = '\n';
	fwrite(l, 1, n, stdout);		/* one write: lines from two threads stay whole */
	fflush(stdout);
}

/* "2026-11-28 20:05:01 UTC = 21:05:01 CET" (the local part proves the time zone) */
__attribute__((unused)) static void stamp(char *o, size_t n)
{
	struct timeval tv;
	gettimeofday(&tv, NULL);
	time_t t = tv.tv_sec;
	struct tm g, lt;
	char a[32] = "?", b[40] = "?";
	if (gmtime_r(&t, &g))
		strftime(a, sizeof(a), "%Y-%m-%d %H:%M:%S", &g);
	if (localtime_r(&t, &lt))
		strftime(b, sizeof(b), "%H:%M:%S %Z", &lt);
	snprintf(o, n, "%s UTC = %s", a, b);
}

double heure_bootarg_off(const char *args)
{
	const char *s = args;
	while ((s = strstr(s, "sweetrtcoff=")) != NULL) {
		if (s == args || s[-1] == ' ')
			return strtod(s + 12, NULL);
		s += 12;
	}
	return 0;
}

int heure_parse_saved(const char *text, double *rtcoff)
{
	const char *s = strstr(text, "rtcoff ");
	if (!s)
		return -1;
	char *e = NULL;
	double v = strtod(s + 7, &e);
	if (e == s + 7 || !(v > 1.0e9 && v < 4.2e9))	/* an offset from a 1970-based RTC to 2001 .. 2103 */
		return -1;
	*rtcoff = v;
	return 0;
}

static uint64_t rd64(const uint8_t *p)
{
	uint64_t v = 0;
	for (int i = 0; i < 8; i++)
		v = v << 8 | p[i];
	return v;
}

static double ntp_s(uint64_t t)
{
	return (double)(t >> 32) + (double)(uint32_t)t / 4294967296.0;
}

int heure_ntp_answer(const uint8_t *p, size_t n, uint64_t sent, uint64_t t1, uint64_t t4, double *theta,
		     double *delta, int *stratum)
{
	if (n < 48)
		return -1;
	unsigned li = p[0] >> 6, mode = p[0] & 7;
	if (mode != 4 || li == 3 || p[1] < 1 || p[1] > 15)	/* server answer, synchronised, stratum 1..15 */
		return -2;
	if (rd64(p + 24) != sent)				/* origin = our transmit: our answer, not a stray */
		return -3;
	uint64_t t2 = rd64(p + 32), t3 = rd64(p + 40);
	if (!t2 || !t3)
		return -4;
	double s3 = ntp_s(t3) - (double)NTP_UNIX;
	if (s3 < 1735689600.0 || s3 > 4102444800.0)		/* 2025 .. 2100 */
		return -5;
	double a = ntp_s(t1), b = ntp_s(t2), c = ntp_s(t3), d = ntp_s(t4);
	*theta = ((b - a) + (c - d)) / 2.0;
	*delta = (d - a) - (c - b);
	if (*delta < 0 || *delta > 5.0)
		return -6;
	*stratum = p[1];
	return 0;
}

__attribute__((unused)) static uint64_t ntp_now(void)
{
	struct timeval tv;
	gettimeofday(&tv, NULL);
	return ((uint64_t)tv.tv_sec + NTP_UNIX) << 32 | (uint64_t)(((double)tv.tv_usec / 1e6) * 4294967296.0);
}

#ifndef HEURE_TEST
static void save(double rtcoff, const char *how)
{
	char tmp[] = HEURE_FILE ".new", t[64];
	stamp(t, sizeof(t));
	FILE *f = fopen(tmp, "w");
	if (!f) {
		say("cannot write %s: %s", tmp, strerror(errno));
		return;
	}
	fprintf(f, "rtcoff %.3f\nset %s\nby %s\n", rtcoff, t, how);
	fflush(f);
	fsync(fileno(f));
	fclose(f);
	if (rename(tmp, HEURE_FILE)) {
		say("cannot rename %s: %s", tmp, strerror(errno));
		return;
	}
	say("RTC offset %.0f saved to %s (was %s%.0f): the next boots start at the right time", rtcoff, HEURE_FILE,
	    saved < 0 ? "none " : "", saved < 0 ? 0.0 : saved);
	saved = rtcoff;
}

static int move_clock(double by)
{
	struct timeval tv;
	gettimeofday(&tv, NULL);
	double t = (double)tv.tv_sec + (double)tv.tv_usec / 1e6 + by;
	tv.tv_sec = (time_t)floor(t);
	tv.tv_usec = (suseconds_t)((t - floor(t)) * 1e6);
	if (settimeofday(&tv, NULL)) {
		say("settimeofday(%+.3f s) refused: %s", by, strerror(errno));
		return -1;
	}
	applied += by;
	return 0;
}

/* one SNTP exchange with each address of `host` until one answers well; best of 3 samples (smallest round trip) */
static int sntp(const char *host, char *who, size_t whon, double *theta, double *delta, int *stratum, char *why,
		size_t whyn)
{
	struct addrinfo hints, *ai = NULL;
	memset(&hints, 0, sizeof(hints));
	hints.ai_family = AF_INET;
	hints.ai_socktype = SOCK_DGRAM;
	hints.ai_flags = AI_NUMERICSERV;
	int e = getaddrinfo(host, "123", &hints, &ai);
	if (e || !ai) {
		snprintf(why, whyn, "DNS %s: %s", host, gai_strerror(e));
		return -1;
	}
	int ok = -1;
	snprintf(why, whyn, "%s: no answer", host);
	for (struct addrinfo *a = ai; a && ok; a = a->ai_next) {
		int fd = socket(a->ai_family, a->ai_socktype, a->ai_protocol);
		if (fd < 0)
			continue;
		struct timeval tv = { 2, 0 };
		setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
		if (connect(fd, a->ai_addr, a->ai_addrlen)) {
			snprintf(why, whyn, "%s: connect: %s", host, strerror(errno));
			close(fd);
			continue;
		}
		double best_d = 1e9;
		for (int k = 0; k < 3; k++) {
			uint8_t q[48], r[96];
			memset(q, 0, sizeof(q));
			q[0] = 0x23;			/* LI 0, version 4, mode 3 (client) */
			uint64_t t1 = ntp_now();
			for (int i = 0; i < 8; i++)
				q[40 + i] = (uint8_t)(t1 >> (56 - 8 * i));
			if (send(fd, q, sizeof(q), 0) != (ssize_t)sizeof(q)) {
				snprintf(why, whyn, "%s: send: %s", host, strerror(errno));
				break;
			}
			ssize_t n = recv(fd, r, sizeof(r), 0);
			uint64_t t4 = ntp_now();
			if (n <= 0) {
				snprintf(why, whyn, "%s: %s", host, n < 0 ? strerror(errno) : "empty");
				continue;
			}
			double th, de;
			int st, rc = heure_ntp_answer(r, (size_t)n, t1, t1, t4, &th, &de, &st);
			if (rc) {
				snprintf(why, whyn, "%s: answer refused (%d, mode %u stratum %u)", host, rc, r[0] & 7, r[1]);
				continue;
			}
			if (de < best_d) {
				best_d = de;
				*theta = th;
				*delta = de;
				*stratum = st;
				char ip[INET_ADDRSTRLEN] = "?";
				inet_ntop(AF_INET, &((struct sockaddr_in *)a->ai_addr)->sin_addr, ip, sizeof(ip));
				snprintf(who, whon, "%s %s", host, ip);
				ok = 0;
			}
			usleep(200000);
		}
		close(fd);
	}
	freeaddrinfo(ai);
	return ok;
}

static void *ntp_thread(void *arg)
{
	(void)arg;
	/* names first; literal anycast addresses last, in case the phone's DNS is not up for root daemons */
	static const char *const servers[] = { "time.apple.com", "pool.ntp.org", "time.google.com", "162.159.200.1",
					       "216.239.35.0" };
	unsigned fails = 0, syncs = 0;
	for (;;) {
		char who[96] = "", why[160] = "", last_why[160] = "";
		double th = 0, de = 0;
		int st = 0, ok = -1;
		for (unsigned i = 0; ok && i < sizeof(servers) / sizeof(servers[0]); i++) {
			ok = sntp(servers[i], who, sizeof(who), &th, &de, &st, why, sizeof(why));
			if (ok)
				snprintf(last_why, sizeof(last_why), "%s", why);
		}
		if (ok) {
			fails++;
			if (fails == 1 || fails % 20 == 0)
				say("no time server answered yet (try %u; last: %s): again in %s", fails, last_why,
				    syncs ? "10 min" : "15 s");
			sleep(syncs ? 600 : 15);
			continue;
		}
		fails = 0;
		syncs++;
		char t[64];
		int moved = 0;
		if (fabs(th) >= 0.5)
			moved = move_clock(th) == 0;
		stamp(t, sizeof(t));
		say("NTP %s stratum %d, round trip %.0f ms: clock %s %+.3f s -> %s", who, st, de * 1000.0,
		    moved ? "moved by" : fabs(th) >= 0.5 ? "NOT moved, off by" : "right, off by", th, t);
		double rtcoff = boot_off + applied + (moved ? 0.0 : th);
		if (saved < 0 || fabs(rtcoff - saved) >= 1.0)
			save(rtcoff, who);
		struct timeval tv;
		gettimeofday(&tv, NULL);
		pthread_mutex_lock(&mu);
		fresh_utc_ms = (uint64_t)tv.tv_sec * 1000ull + (uint64_t)tv.tv_usec / 1000ull;
		fresh = 1;
		pthread_mutex_unlock(&mu);
		sleep(RESYNC_S);
	}
	return NULL;
}

void heure_start(void)
{
	char args[1024] = "";
#ifdef __APPLE__
	size_t n = sizeof(args) - 1;
	sysctlbyname("kern.bootargs", args, &n, NULL, 0);
#endif
	(void)link_ms();				/* its zero is taken here, on the main thread */
	if (strstr(args, "davinciheure=0")) {
		say("off (boot-arg davinciheure=0): the clock is left alone, no time server asked");
		return;
	}
	boot_off = heure_bootarg_off(args);
	char t[64], b[256] = "";
	FILE *f = fopen(HEURE_FILE, "r");
	int have = f != NULL;
	if (f) {
		size_t r = fread(b, 1, sizeof(b) - 1, f);
		b[r] = 0;
		fclose(f);
	}
	double rtcoff = 0;
	if (have && !heure_parse_saved(b, &rtcoff)) {
		saved = rtcoff;
		double by = rtcoff - boot_off;
		if (fabs(by) >= 1.0 && move_clock(by) == 0) {
			stamp(t, sizeof(t));
			say("clock set from the RTC offset saved on disk (%.0f, boot-arg sweetrtcoff %.0f): %+.0f s -> %s",
			    rtcoff, boot_off, by, t);
		} else {
			stamp(t, sizeof(t));
			say("saved RTC offset %.0f agrees with this boot's clock (sweetrtcoff %.0f): %s", rtcoff, boot_off, t);
		}
	} else {
		stamp(t, sizeof(t));
		say("no saved RTC offset (%s): clock %s (sweetrtcoff %.0f) until a time server answers", have ? "unreadable" :
		    HEURE_FILE, t, boot_off);
	}
	pthread_t th;
	pthread_attr_t a;
	pthread_attr_init(&a);
	pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
	if (pthread_create(&th, &a, ntp_thread, NULL))
		say("NTP thread not started: %s", strerror(errno));
	pthread_attr_destroy(&a);
}

void heure_poll(void)
{
	uint64_t ms = 0;
	pthread_mutex_lock(&mu);
	if (fresh) {
		fresh = 0;
		ms = fresh_utc_ms;
	}
	pthread_mutex_unlock(&mu);
	if (ms)
		gnss_ntp_time(ms);
}
#endif /* HEURE_TEST */
