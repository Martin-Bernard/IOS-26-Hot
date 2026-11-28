/*
 * davinci v10w: the network iOS knows, at boot, without anyone in Settings.
 *
 * Measured on the Mi 9T (v9, 28/11): en0 live 19 s after boot, then no request at all from wifid (no scan, no join)
 * in 900 s, although the home network was joined from Settings on this same userdata the day before. This file:
 *
 * 1. DIAG, 45 s after en0 is live: short "WIFI DIAG:" console lines (never a secret): wifid's known-networks plist
 *    (and the older names), the keychain database, what wifid asked of wland, what wland's own scan hears, and
 *    what the keychain holds for the service "AirPort" (wifid's network passwords), read with SecItemCopyMatching
 *    by a child `wland kc` (same binary, entitlements keychain-access-groups apple / com.apple.wifi(d); no "*",
 *    which iOS 26's securityd rejects for binaries Apple has not allowlisted, upstream HANDOFF.md:19): a hang or
 *    a crash in Security.framework never touches the parent, which holds the modem (one boot per phone boot).
 * 2. AUTO: 60 s after the first scan, if nothing is joined, wifid has asked for nothing and wland has no wlan.conf
 *    or remembered network: for each visible network with a password in the keychain (strongest first), join it
 *    (radio_join derives the PMK on the phone, PBKDF2-SHA1 4096) and, once joined, keep SSID + PMK in wland's
 *    known-network file exactly as v9 does (bridge.c known_save, root 0600). "WIFI AUTO: '<ssid>' <step> <result>".
 * 3. DHCP: configd does it on en0 as in v9; if en0 still has no IPv4 30 s after any join, a minimal DHCP of wland
 *    (DISCOVER / REQUEST from the radio's MAC) puts the address on en0 and the default route through the router.
 *
 * The password exists only in the child's and the parent's memory (a pipe between them), is wiped once the join
 * works, and never reaches a file, the log, the console or the PC: lines carry SSIDs, sizes and status codes only.
 */
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>
#include <ifaddrs.h>
#include <arpa/inet.h>
#include <net/if.h>
#include <netinet/in.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/stat.h>
#include <mach-o/dyld.h>
#include <CoreFoundation/CoreFoundation.h>
#include <Security/Security.h>
#if __has_include(<net/route.h>)
#include <net/route.h>
#else
/* the iOS SDK may lack <net/route.h>: XNU's layout (bsd/net/route.h), stable since 10.x */
struct rt_metrics {
	uint32_t rmx_locks, rmx_mtu, rmx_hopcount;
	int32_t rmx_expire;
	uint32_t rmx_recvpipe, rmx_sendpipe, rmx_ssthresh, rmx_rtt, rmx_rttvar, rmx_pksent, rmx_state, rmx_filler[3];
};
struct rt_msghdr {
	unsigned short rtm_msglen;
	unsigned char rtm_version, rtm_type;
	unsigned short rtm_index;
	int rtm_flags, rtm_addrs;
	pid_t rtm_pid;
	int rtm_seq, rtm_errno, rtm_use;
	uint32_t rtm_inits;
	struct rt_metrics rtm_rmx;
};
#define RTM_VERSION	5
#define RTM_ADD		0x1
#define RTM_CHANGE	0x3
#define RTF_UP		0x1
#define RTF_GATEWAY	0x2
#define RTF_STATIC	0x800
#define RTA_DST		0x1
#define RTA_GATEWAY	0x2
#define RTA_NETMASK	0x4
#endif
#include "link.h"
#include "radio.h"
#include "bridge.h"
#include "autojoin.h"

extern char **environ;

#define LOG(fmt, ...)	printf("[%6llu] autojoin: " fmt "\n", (unsigned long long)link_ms(), ##__VA_ARGS__)
#define SAY(fmt, ...)	printf("[%6llu] WIFI " fmt "\n", (unsigned long long)link_ms(), ##__VA_ARGS__)

/* (the #ifndef: test-autojoin.c, the CI's host test on macOS, points them elsewhere; the phone build never does) */
#ifndef KN_PLIST
#define KN_PLIST	"/private/var/preferences/com.apple.wifi.known-networks.plist"
#endif
#ifndef W1_PLIST
#define W1_PLIST	"/private/var/preferences/SystemConfiguration/com.apple.wifi.plist"
#endif
#ifndef W2_PLIST
#define W2_PLIST	"/private/var/preferences/com.apple.wifi.plist"
#endif
#define KC_DB		"/private/var/Keychains/keychain-2.db"
#define WLAND_KNOWN	"/private/var/local/wland/known-network"
#define WLAND_PATH	"/private/var/local/bin/wland"
#ifndef AJ_IF
#define AJ_IF		"en0"
#endif

#define DIAG_MS		45000u	/* after en0 is live (the first scan with /dev/wlan open) */
#define AUTO_MS		60000u	/* wifid's own join first: wland's only if none 60 s after the first scan */
#define KC_TIMEOUT_MS	25000u
#define KC_RETRY_MS	150000u
#define DHCP_AFTER_MS	30000u
#define ST_TIMEOUT	900001
#define ST_NOSPAWN	900002

/* ---------------------------------------------------------------- small helpers */

static void hex_of(char *out, const uint8_t *in, unsigned n)
{
	static const char d[] = "0123456789abcdef";
	for (unsigned i = 0; i < n; i++) {
		out[2 * i] = d[in[i] >> 4];
		out[2 * i + 1] = d[in[i] & 15];
	}
	out[2 * n] = 0;
}

static int unhex(const char *in, uint8_t *out, unsigned max)
{
	unsigned n = 0;
	for (; in[0] && in[1] && n < max; in += 2) {
		int hi = in[0] <= '9' ? in[0] - '0' : (in[0] | 32) - 'a' + 10;
		int lo = in[1] <= '9' ? in[1] - '0' : (in[1] | 32) - 'a' + 10;
		if (hi < 0 || hi > 15 || lo < 0 || lo > 15)
			return -1;
		out[n++] = (uint8_t)(hi << 4 | lo);
	}
	return in[0] && in[0] != ' ' ? -1 : (int)n;
}

/* an SSID (or a key name) as console text: printable ASCII, quotes and the rest as '?', at most 32 */
static void text_of(char *out, size_t n, const uint8_t *s, unsigned l)
{
	size_t k = 0;
	for (unsigned i = 0; i < l && k + 1 < n; i++)
		out[k++] = s[i] >= 32 && s[i] < 127 && s[i] != '\'' ? (char)s[i] : '?';
	out[k] = 0;
}

static const char *st_name(long st)
{
	switch (st) {
	case 0: return "ok";
	case -25300: return "not found";
	case -34018: return "missing entitlement";
	case -25308: return "interaction not allowed (locked?)";
	case -25291: return "keychain not available";
	case -25293: return "auth failed";
	case -26275: return "decode error";
	case -25243: return "no access for item";
	case -26276: return "internal error";
	case -50: return "bad parameter";
	case ST_TIMEOUT: return "no answer in 25 s (killed)";
	case ST_NOSPAWN: return "reader not started";
	default: return "error";
	}
}

/* a console line built in pieces, cut at 140 characters (the screen console's lines stay readable) */
struct lb {
	char s[176];
	size_t n;
	int cut;
};

static void lb_init(struct lb *b, const char *head)
{
	b->n = (size_t)snprintf(b->s, sizeof(b->s), "%s", head);
	b->cut = 0;
}

static void lb_add(struct lb *b, const char *fmt, ...)
{
	char t[160];
	va_list ap;
	if (b->cut)
		return;
	va_start(ap, fmt);
	int m = vsnprintf(t, sizeof(t), fmt, ap);
	va_end(ap);
	if (m < 0)
		return;
	if (b->n + (size_t)m > 140) {
		b->cut = 1;
		snprintf(b->s + b->n, sizeof(b->s) - b->n, " ...");
		b->n = strlen(b->s);
		return;
	}
	memcpy(b->s + b->n, t, (size_t)m + 1);
	b->n += (size_t)m;
}

static unsigned channel_of(unsigned f)
{
	if (f == 2484)
		return 14;
	if (f >= 2412 && f < 2484)
		return (f - 2407) / 5;
	if (f >= 5000 && f < 5900)
		return (f - 5000) / 5;
	return 0;
}

static uint32_t en0_ipv4(void)	/* network order, 0 = none */
{
	struct ifaddrs *list = NULL;
	uint32_t have = 0;
	if (getifaddrs(&list) == 0) {
		for (struct ifaddrs *i = list; i; i = i->ifa_next)
			if (i->ifa_addr && i->ifa_addr->sa_family == AF_INET && !strcmp(i->ifa_name, AJ_IF))
				have = ((const struct sockaddr_in *)(const void *)i->ifa_addr)->sin_addr.s_addr;
		freeifaddrs(list);
	}
	return have;
}

/* ---------------------------------------------------------------- the keychain reader (child: `wland kc HEX...`) */

static int cf_bytes(CFTypeRef v, uint8_t *out, unsigned max)
{
	if (!v)
		return -1;
	if (CFGetTypeID(v) == CFStringGetTypeID()) {
		CFIndex used = 0, n = CFStringGetLength((CFStringRef)v);
		if (CFStringGetBytes((CFStringRef)v, CFRangeMake(0, n), kCFStringEncodingUTF8, 0, false, out, (CFIndex)max, &used) != n)
			return -1;
		return (int)used;
	}
	if (CFGetTypeID(v) == CFDataGetTypeID()) {
		CFIndex n = CFDataGetLength((CFDataRef)v);
		if (n > (CFIndex)max)
			return -1;
		CFDataGetBytes((CFDataRef)v, CFRangeMake(0, n), out);
		return (int)n;
	}
	return -1;
}

static void kc_put_hex(const char *tag, const char *tag2, CFTypeRef v, const char *rest)
{
	uint8_t raw[64];
	char hex[129];
	int n = cf_bytes(v, raw, 32);
	if (n <= 0)
		return;
	hex_of(hex, raw, (unsigned)n);
	printf("%s %s%s%s %s\n", tag, tag2, tag2[0] ? " " : "", hex, rest ? rest : "");
}

static int cf_true(CFDictionaryRef d, const char *key)
{
	CFStringRef k = CFStringCreateWithCString(NULL, key, kCFStringEncodingUTF8);
	CFTypeRef v = k ? CFDictionaryGetValue(d, k) : NULL;
	int r = v && CFGetTypeID(v) == CFBooleanGetTypeID() && CFBooleanGetValue((CFBooleanRef)v);
	if (k)
		CFRelease(k);
	return r;
}

static int cf_has(CFDictionaryRef d, const char *key)
{
	CFStringRef k = CFStringCreateWithCString(NULL, key, kCFStringEncodingUTF8);
	int r = k && CFDictionaryContainsKey(d, k);
	if (k)
		CFRelease(k);
	return r;
}

static long cf_int(CFDictionaryRef d, const char *key)
{
	CFStringRef k = CFStringCreateWithCString(NULL, key, kCFStringEncodingUTF8);
	CFTypeRef v = k ? CFDictionaryGetValue(d, k) : NULL;
	long r = -1;
	if (v && CFGetTypeID(v) == CFNumberGetTypeID())
		CFNumberGetValue((CFNumberRef)v, kCFNumberLongType, &r);
	if (k)
		CFRelease(k);
	return r;
}

/* flags of one known network (no value but these): u joined by the user, s by the system, noauto, sec<types> */
static void kn_flags(CFTypeRef v, char *out, size_t n)
{
	out[0] = 0;
	if (!v || CFGetTypeID(v) != CFDictionaryGetTypeID())
		return;
	CFDictionaryRef d = (CFDictionaryRef)v;
	long sec = cf_int(d, "SupportedSecurityTypes");
	snprintf(out, n, "%s%s%s%s%ld,keys%ld", cf_has(d, "JoinedByUserAt") ? "u," : "", cf_has(d, "JoinedBySystemAt") ? "s," : "",
		 cf_true(d, "AutoJoinDisabled") ? "noauto," : "", sec >= 0 ? "sec" : "sec?", sec >= 0 ? sec : 0L,
		 (long)CFDictionaryGetCount(d));
}

/* K <tag> ok|absent|unreadable <n>, then k <tag> <ssidhex> <flags> per network, x <tag> <keyhex> for other keys */
static void kc_plist(const char *path, const char *tag)
{
	struct stat st;
	int fd = open(path, O_RDONLY);
	if (fd < 0 || fstat(fd, &st) != 0 || st.st_size <= 0 || st.st_size > (8 << 20)) {
		printf("K %s %s 0\n", tag, fd < 0 ? "absent" : "unreadable");
		if (fd >= 0)
			close(fd);
		return;
	}
	uint8_t *buf = malloc((size_t)st.st_size);
	ssize_t r = buf ? read(fd, buf, (size_t)st.st_size) : -1;
	close(fd);
	CFDataRef data = r == st.st_size ? CFDataCreate(NULL, buf, (CFIndex)r) : NULL;
	free(buf);
	CFPropertyListRef pl = data ? CFPropertyListCreateWithData(NULL, data, kCFPropertyListImmutable, NULL, NULL) : NULL;
	if (data)
		CFRelease(data);
	if (!pl || CFGetTypeID(pl) != CFDictionaryGetTypeID()) {
		printf("K %s unreadable 0\n", tag);
		if (pl)
			CFRelease(pl);
		return;
	}
	CFDictionaryRef d = (CFDictionaryRef)pl;
	CFIndex n = CFDictionaryGetCount(d);
	const void **keys = calloc((size_t)n + 1, sizeof(void *)), **vals = calloc((size_t)n + 1, sizeof(void *));
	unsigned nets = 0, other = 0;
	char flags[64];
	if (keys && vals) {
		CFDictionaryGetKeysAndValues(d, keys, vals);
		/* iOS 14+: "wifi.network.ssid.<SSID>" -> dict; older: "List of known networks" -> [ { SSID_STR } ] */
		for (CFIndex i = 0; i < n; i++)
			if (CFGetTypeID(keys[i]) == CFStringGetTypeID() &&
			    CFStringHasPrefix((CFStringRef)keys[i], CFSTR("wifi.network.ssid.")))
				nets++;
		CFArrayRef list = CFDictionaryGetValue(d, CFSTR("List of known networks"));
		if (list && CFGetTypeID(list) == CFArrayGetTypeID())
			nets += (unsigned)CFArrayGetCount(list);
		printf("K %s ok %u\n", tag, nets);
		for (CFIndex i = 0; i < n; i++) {
			if (CFGetTypeID(keys[i]) != CFStringGetTypeID())
				continue;
			CFStringRef k = (CFStringRef)keys[i];
			if (CFStringHasPrefix(k, CFSTR("wifi.network.ssid."))) {
				CFStringRef ssid = CFStringCreateWithSubstring(NULL, k, CFRangeMake(18, CFStringGetLength(k) - 18));
				kn_flags(vals[i], flags, sizeof(flags));
				if (ssid) {
					kc_put_hex("k", tag, ssid, flags);
					CFRelease(ssid);
				}
			} else if (other < 4 && !CFEqual(k, CFSTR("List of known networks"))) {
				other++;
				kc_put_hex("x", tag, k, NULL);
			}
		}
		if (list && CFGetTypeID(list) == CFArrayGetTypeID())
			for (CFIndex i = 0; i < CFArrayGetCount(list) && i < 16; i++) {
				CFTypeRef e = CFArrayGetValueAtIndex(list, i);
				if (e && CFGetTypeID(e) == CFDictionaryGetTypeID())
					kc_put_hex("k", tag, CFDictionaryGetValue((CFDictionaryRef)e, CFSTR("SSID_STR")), "old");
			}
	}
	free(keys);
	free(vals);
	CFRelease(pl);
}

static CFMutableDictionaryRef kc_query(int with_service)
{
	CFMutableDictionaryRef q = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks,
							     &kCFTypeDictionaryValueCallBacks);
	CFDictionarySetValue(q, kSecClass, kSecClassGenericPassword);
	if (with_service)
		CFDictionarySetValue(q, kSecAttrService, CFSTR("AirPort"));
	CFDictionarySetValue(q, kSecAttrSynchronizable, kSecAttrSynchronizableAny);
	return q;
}

static int ci_has(const char *s, const char *needle)
{
	size_t n = strlen(needle);
	for (; *s; s++)
		if (!strncasecmp(s, needle, n))
			return 1;
	return 0;
}

int autojoin_kc_main(int argc, char **argv)
{
	CFTypeRef res = NULL;
	OSStatus st;
	/* 1. what wifid wrote of its known networks (no secret in these plists) */
	kc_plist(KN_PLIST, "kn");
	kc_plist(W1_PLIST, "w1");
	kc_plist(W2_PLIST, "w2");
	fflush(stdout);
	/* 2. the AirPort items' attributes: SSID (account) and access group, never the data */
	CFMutableDictionaryRef q = kc_query(1);
	CFDictionarySetValue(q, kSecReturnAttributes, kCFBooleanTrue);
	CFDictionarySetValue(q, kSecMatchLimit, kSecMatchLimitAll);
	st = SecItemCopyMatching(q, &res);
	CFRelease(q);
	CFIndex n = res && CFGetTypeID(res) == CFArrayGetTypeID() ? CFArrayGetCount((CFArrayRef)res) : 0;
	printf("A %d %ld\n", (int)st, (long)n);
	for (CFIndex i = 0; i < n && i < 16; i++) {
		CFTypeRef e = CFArrayGetValueAtIndex((CFArrayRef)res, i);
		char grp[48] = "?";
		if (!e || CFGetTypeID(e) != CFDictionaryGetTypeID())
			continue;
		CFTypeRef g = CFDictionaryGetValue((CFDictionaryRef)e, kSecAttrAccessGroup);
		uint8_t raw[40];
		int gl = cf_bytes(g, raw, 39);
		if (gl > 0)
			text_of(grp, sizeof(grp), raw, (unsigned)gl);
		for (char *c = grp; *c; c++)
			if (*c == ' ')
				*c = '_';
		kc_put_hex("a", "", CFDictionaryGetValue((CFDictionaryRef)e, kSecAttrAccount), grp);
	}
	if (res)
		CFRelease(res);
	res = NULL;
	fflush(stdout);
	/* 3. is the keychain readable at all: every generic password's service (Wi-Fi-like names listed) */
	q = kc_query(0);
	CFDictionarySetValue(q, kSecReturnAttributes, kCFBooleanTrue);
	CFDictionarySetValue(q, kSecMatchLimit, kSecMatchLimitAll);
	st = SecItemCopyMatching(q, &res);
	CFRelease(q);
	n = res && CFGetTypeID(res) == CFArrayGetTypeID() ? CFArrayGetCount((CFArrayRef)res) : 0;
	printf("G %d %ld\n", (int)st, (long)n);
	unsigned listed = 0;
	for (CFIndex i = 0; i < n && listed < 6; i++) {
		CFTypeRef e = CFArrayGetValueAtIndex((CFArrayRef)res, i);
		uint8_t raw[40];
		char svc[48];
		if (!e || CFGetTypeID(e) != CFDictionaryGetTypeID())
			continue;
		int sl = cf_bytes(CFDictionaryGetValue((CFDictionaryRef)e, kSecAttrService), raw, 39);
		if (sl <= 0)
			continue;
		text_of(svc, sizeof(svc), raw, (unsigned)sl);
		for (char *c = svc; *c; c++)
			if (*c == ' ')
				*c = '_';
		if (ci_has(svc, "airport") || ci_has(svc, "wifi") || ci_has(svc, "wi-fi") || ci_has(svc, "wlan") ||
		    ci_has(svc, "802")) {
			printf("g %s\n", svc);
			listed++;
		}
	}
	if (res)
		CFRelease(res);
	res = NULL;
	fflush(stdout);
	/* 4. the passwords of the visible networks asked by the parent: to the pipe only (wland's memory) */
	for (int a = 2; a < argc && a < 2 + 8; a++) {
		uint8_t ssid[33], pw[72];
		char hex[160];
		int sl = unhex(argv[a], ssid, 32);
		if (sl <= 0)
			continue;
		CFStringRef acct = CFStringCreateWithBytes(NULL, ssid, sl, kCFStringEncodingUTF8, false);
		if (!acct)
			continue;
		q = kc_query(1);
		CFDictionarySetValue(q, kSecAttrAccount, acct);
		CFDictionarySetValue(q, kSecReturnData, kCFBooleanTrue);
		CFDictionarySetValue(q, kSecMatchLimit, kSecMatchLimitOne);
		st = SecItemCopyMatching(q, &res);
		CFRelease(q);
		CFRelease(acct);
		int pl = st == 0 ? cf_bytes(res, pw, 65) : -1;
		while (pl > 0 && pw[pl - 1] == 0)
			pl--;				/* a C string's NUL kept with it */
		if (st == 0 && pl >= 8 && pl <= 64 && !memchr(pw, 0, (size_t)pl)) {
			hex_of(hex, pw, (unsigned)pl);
			printf("P %s 0 %s\n", argv[a], hex);
		} else {
			printf("P %s %d\n", argv[a], st == 0 ? 1 : (int)st);	/* 1: a password that is not 8-64 bytes */
		}
		memset(pw, 0, sizeof(pw));
		memset(hex, 0, sizeof(hex));
		if (res) {
			if (CFGetTypeID(res) == CFDataGetTypeID() && CFDataGetLength((CFDataRef)res) > 0) {
				CFMutableDataRef m = CFDataCreateMutableCopy(NULL, 0, (CFDataRef)res);
				if (m) {
					memset(CFDataGetMutableBytePtr(m), 0, (size_t)CFDataGetLength(m));
					CFRelease(m);
				}
			}
			CFRelease(res);
		}
		res = NULL;
		fflush(stdout);
	}
	printf("E\n");
	fflush(stdout);
	return 0;
}

/* ---------------------------------------------------------------- parent: the visible networks and the reader */

#define NVIS	8
struct vnet {
	uint8_t ssid[32], sl;
	int16_t rssi;
	uint16_t freq;
	char pass[65];		/* the passphrase (8-63) or 64 hex digits; wiped once joined */
	int has;
	long st;
};
static struct vnet vis[NVIS];
static unsigned nvis;

static uint64_t t0;
static pid_t kc_pid = -1;
static int kc_fd = -1, kc_state;	/* 0 never, 1 running, 2 done */
static uint64_t kc_deadline;
static char kc_buf[16384];
static size_t kc_len;
static long kc_air_st = ST_NOSPAWN;	/* the AirPort query's status (or reader failure) */
static int kc_retried;

static void scan_list(const char *when)
{
	static struct radio_bss r;
	struct lb b;
	char t[40], head[48];
	nvis = 0;
	memset(vis, 0, sizeof(vis));
	unsigned heard = 0;
	for (unsigned i = 0; radio_heard(i, &r) == 0; i++) {
		if (r.age_ms > 120000 || !r.ssid_len || r.ssid_len > 32 || memchr(r.ssid, 0, r.ssid_len))
			continue;
		heard++;
		unsigned k;
		for (k = 0; k < nvis; k++)
			if (vis[k].sl == r.ssid_len && !memcmp(vis[k].ssid, r.ssid, r.ssid_len))
				break;
		if (k < nvis) {
			if (r.rssi > vis[k].rssi) {
				vis[k].rssi = r.rssi;
				vis[k].freq = r.freq;
			}
			continue;
		}
		if (nvis == NVIS) {
			unsigned w = 0;		/* full: replace the weakest if this one is stronger */
			for (unsigned j = 1; j < NVIS; j++)
				if (vis[j].rssi < vis[w].rssi)
					w = j;
			if (r.rssi <= vis[w].rssi)
				continue;
			k = w;
		} else {
			k = nvis++;
		}
		memset(&vis[k], 0, sizeof(vis[k]));
		memcpy(vis[k].ssid, r.ssid, r.ssid_len);
		vis[k].sl = r.ssid_len;
		vis[k].rssi = r.rssi;
		vis[k].freq = r.freq;
	}
	for (unsigned i = 1; i < nvis; i++)	/* strongest first */
		for (unsigned j = i; j > 0 && vis[j].rssi > vis[j - 1].rssi; j--) {
			struct vnet x = vis[j];
			vis[j] = vis[j - 1];
			vis[j - 1] = x;
		}
	snprintf(head, sizeof(head), "DIAG: scan%s: ", when);
	lb_init(&b, head);
	lb_add(&b, "%u scans, %u names heard:", radio_scans(), heard);
	for (unsigned i = 0; i < nvis; i++) {
		text_of(t, sizeof(t), vis[i].ssid, vis[i].sl);
		lb_add(&b, " '%s' ch%u %d", t, channel_of(vis[i].freq), vis[i].rssi);
	}
	SAY("%s", b.s);
}

static void kc_start(void)
{
	char path[1024], *argv[2 + NVIS + 1], hex[NVIS][65];
	uint32_t psz = sizeof(path);
	int p[2];
	if (_NSGetExecutablePath(path, &psz) != 0)
		snprintf(path, sizeof(path), "%s", WLAND_PATH);
	argv[0] = "wland";
	argv[1] = "kc";
	unsigned a = 2;
	for (unsigned i = 0; i < nvis; i++) {
		hex_of(hex[i], vis[i].ssid, vis[i].sl);
		argv[a++] = hex[i];
	}
	argv[a] = NULL;
	kc_state = 2;
	kc_air_st = ST_NOSPAWN;
	if (pipe(p) != 0) {
		LOG("keychain reader: pipe: %s", strerror(errno));
		return;
	}
	posix_spawn_file_actions_t fa;
	posix_spawnattr_t at;
	posix_spawn_file_actions_init(&fa);
	posix_spawnattr_init(&at);
	posix_spawnattr_setflags(&at, POSIX_SPAWN_CLOEXEC_DEFAULT);	/* only 0, 1, 2 below reach the child */
	posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
	posix_spawn_file_actions_adddup2(&fa, p[1], 1);
	posix_spawn_file_actions_addopen(&fa, 2, "/dev/null", O_WRONLY, 0);
	int e = posix_spawn(&kc_pid, path, &fa, &at, argv, environ);
	posix_spawn_file_actions_destroy(&fa);
	posix_spawnattr_destroy(&at);
	close(p[1]);
	if (e) {
		close(p[0]);
		kc_pid = -1;
		SAY("DIAG: keychain reader not started: spawn %s: %s", path, strerror(e));
		return;
	}
	(void)fcntl(p[0], F_SETFL, O_NONBLOCK);
	kc_fd = p[0];
	kc_len = 0;
	kc_state = 1;
	kc_deadline = link_ms() + KC_TIMEOUT_MS;
	LOG("keychain reader: pid %d, %u visible networks asked", (int)kc_pid, nvis);
}

static struct vnet *vis_find(const uint8_t *s, int l)
{
	for (unsigned i = 0; i < nvis; i++)
		if (vis[i].sl == l && !memcmp(vis[i].ssid, s, (size_t)l))
			return &vis[i];
	return NULL;
}

static void kc_parse(int timed_out)
{
	struct lb kn, old, air, all, pw;
	int seen_kn = 0, seen_old = 0, seen_a = 0, seen_g = 0, seen_p = 0;
	char *save = NULL, t[40];
	uint8_t raw[72];
	lb_init(&kn, "DIAG: known-networks.plist: ");
	lb_init(&old, "DIAG: older com.apple.wifi.plist:");
	lb_init(&air, "DIAG: keychain AirPort: ");
	lb_init(&all, "DIAG: keychain all passwords: ");
	lb_init(&pw, "DIAG: keychain password of the visible:");
	kc_buf[kc_len < sizeof(kc_buf) ? kc_len : sizeof(kc_buf) - 1] = 0;
	for (char *l = strtok_r(kc_buf, "\n", &save); l; l = strtok_r(NULL, "\n", &save)) {
		char tag[8] = "", word[24] = "", h[200] = "", rest[64] = "";
		long v = 0;
		if (l[0] == 'K' && sscanf(l, "K %7s %23s %ld", tag, word, &v) == 3) {
			if (!strcmp(tag, "kn")) {
				seen_kn = 1;
				if (!strcmp(word, "ok"))
					lb_add(&kn, "%ld networks:", v);
				else
					lb_add(&kn, "%s", word);
			} else if (strcmp(word, "absent")) {
				seen_old = 1;
				lb_add(&old, " %s %s %ld", tag, word, v);
			}
		} else if ((l[0] == 'k' || l[0] == 'x') && sscanf(l + 2, "%7s %199s %63s", tag, h, rest) >= 2) {
			int n = unhex(h, raw, 32);
			if (n <= 0)
				continue;
			text_of(t, sizeof(t), raw, (unsigned)n);
			struct lb *b = !strcmp(tag, "kn") ? &kn : &old;
			if (l[0] == 'k')
				lb_add(b, " '%s'[%s]", t, rest);
			else
				lb_add(b, " key '%s'", t);
		} else if (l[0] == 'A' && sscanf(l, "A %ld", &v) == 1) {
			long cnt = 0;
			sscanf(l, "A %*d %ld", &cnt);
			seen_a = 1;
			kc_air_st = v;
			lb_add(&air, "%ld (%s), %ld items:", v, st_name(v), cnt);
		} else if (l[0] == 'a' && sscanf(l, "a %199s %63s", h, rest) >= 1) {
			int n = unhex(h, raw, 32);
			if (n <= 0)
				continue;
			text_of(t, sizeof(t), raw, (unsigned)n);
			lb_add(&air, " '%s'(%s)", t, rest[0] ? rest : "?");
		} else if (l[0] == 'G' && sscanf(l, "G %ld", &v) == 1) {
			long cnt = 0;
			sscanf(l, "G %*d %ld", &cnt);
			seen_g = 1;
			lb_add(&all, "%ld (%s), %ld items; Wi-Fi-like services:", v, st_name(v), cnt);
		} else if (l[0] == 'g' && sscanf(l, "g %63s", rest) == 1) {
			lb_add(&all, " %s", rest);
		} else if (l[0] == 'P' && sscanf(l, "P %199s %ld", h, &v) == 2) {
			uint8_t s[33];
			int n = unhex(h, s, 32);
			struct vnet *e = n > 0 ? vis_find(s, n) : NULL;
			if (!e)
				continue;
			seen_p = 1;
			e->st = v;
			text_of(t, sizeof(t), s, (unsigned)n);
			char *ph = strchr(l + 2, ' ');
			ph = ph ? strchr(ph + 1, ' ') : NULL;
			int pl = v == 0 && ph ? unhex(ph + 1, raw, 64) : -1;
			if (pl >= 8 && pl <= 64) {
				memcpy(e->pass, raw, (size_t)pl);
				e->pass[pl] = 0;
				e->has = 1;
				lb_add(&pw, " '%s' yes", t);
			} else {
				lb_add(&pw, " '%s' no(%ld %s)", t, v, v == 1 ? "not 8-64 bytes" : st_name(v));
			}
			memset(raw, 0, sizeof(raw));
			if (ph)
				memset(ph, 0, strlen(ph));
		}
	}
	memset(kc_buf, 0, sizeof(kc_buf));
	kc_len = 0;
	if (timed_out && !seen_a)
		kc_air_st = ST_TIMEOUT;
	if (!seen_kn)
		lb_add(&kn, "%s", timed_out ? st_name(ST_TIMEOUT) : "no answer");
	SAY("%s", kn.s);
	if (seen_old)
		SAY("%s", old.s);
	if (!seen_a)
		lb_add(&air, "%s", st_name(kc_air_st));
	SAY("%s", air.s);
	if (seen_g)
		SAY("%s", all.s);
	if (seen_p)
		SAY("%s", pw.s);
	else if (nvis)
		SAY("DIAG: keychain password of the visible: not asked (%s)", st_name(kc_air_st));
}

static void kc_poll(uint64_t now)
{
	if (kc_state != 1)
		return;
	for (;;) {
		if (kc_len >= sizeof(kc_buf) - 1)
			break;
		ssize_t r = read(kc_fd, kc_buf + kc_len, sizeof(kc_buf) - 1 - kc_len);
		if (r > 0) {
			kc_len += (size_t)r;
			continue;
		}
		if (r == 0) {			/* EOF: the reader is done */
			close(kc_fd);
			kc_fd = -1;
			kc_state = 2;
			kc_parse(0);
			return;
		}
		break;				/* EAGAIN: later */
	}
	if (now > kc_deadline || kc_len >= sizeof(kc_buf) - 1) {
		if (kc_pid > 0)
			kill(kc_pid, SIGKILL);
		close(kc_fd);
		kc_fd = -1;
		kc_state = 2;
		kc_parse(now > kc_deadline);
	}
}

/* ---------------------------------------------------------------- DIAG */

static void file_info(char *out, size_t n, const char *path)
{
	struct stat st;
	if (stat(path, &st) != 0)
		snprintf(out, n, "absent");
	else
		snprintf(out, n, "%lld B m%ld", (long long)st.st_size, (long)st.st_mtime);
}

static void diag_files(void)
{
	char a[40], b[40], c[40], d[40], w[40], k[40];
	file_info(a, sizeof(a), KN_PLIST);
	file_info(b, sizeof(b), W1_PLIST);
	file_info(c, sizeof(c), W2_PLIST);
	SAY("DIAG: files: wifi.known-networks.plist %s; SC/com.apple.wifi.plist %s; com.apple.wifi.plist %s; now %ld", a, b, c,
	    (long)time(NULL));
	file_info(d, sizeof(d), KC_DB);
	file_info(w, sizeof(w), KC_DB "-wal");
	file_info(k, sizeof(k), WLAND_KNOWN);
	SAY("DIAG: files: keychain-2.db %s, -wal %s; wland known-network %s", d, w, k);
}

static void diag_wifid(const char *when)
{
	uint32_t ip = en0_ipv4();
	char a[16] = "none";
	if (ip)
		inet_ntop(AF_INET, &ip, a, sizeof(a));
	SAY("DIAG: wifid %s after en0 live: %u scans, %u joins, %u leaves asked, %u frames out on en0; radio %s; en0 IPv4 %s",
	    when, bridge_n_scan, bridge_n_join, bridge_n_leave, bridge_n_tx,
	    radio_joined() ? "joined" : radio_join_result() == -1 ? "joining" : "idle", a);
}

/* ---------------------------------------------------------------- AUTO: join a visible network of the keychain */

enum { A_WAIT, A_NEXT, A_JOINING, A_UP, A_DONE };
static int a_state;
static unsigned a_i, a_tries, a_rounds, a_joins_seen;
static uint64_t a_next;

static void wipe_passwords(void)
{
	for (unsigned i = 0; i < NVIS; i++)
		memset(vis[i].pass, 0, sizeof(vis[i].pass));
}

static unsigned candidates(void)
{
	unsigned n = 0;
	for (unsigned i = 0; i < nvis; i++)
		n += vis[i].has;
	return n;
}

static int transient(long st)
{
	return st == ST_TIMEOUT || st == ST_NOSPAWN || st == -25308 || st == -25291 || st == -26276;
}

static void auto_stop(const char *why)
{
	a_state = A_DONE;
	wipe_passwords();
	SAY("AUTO: - stands down: %s", why);
}

/* a join of candidate a_i failed (a_tries counts): again in 5 s (3 tries), then the next candidate */
static void auto_failed(uint64_t now)
{
	if (a_tries < 3) {
		a_next = now + 5000;
		a_state = A_NEXT;
		return;
	}
	a_tries = 0;
	unsigned from = a_i;
	do
		a_i = (a_i + 1) % nvis;
	while (!vis[a_i].has && a_i != from);
	if (a_i <= from) {			/* every candidate tried: a fresh scan, 30 s later */
		a_rounds++;
		a_next = now + 30000;
		radio_rescan(25000);
	} else {
		a_next = now + 2000;
	}
	a_state = A_NEXT;
}

static void auto_poll(uint64_t now)
{
	char t[40];
	if (a_state == A_DONE || !t0 || now < t0 + AUTO_MS || kc_state != 2)
		return;
	if (a_state != A_WAIT && (bridge_n_join != a_joins_seen || bridge_left)) {
		auto_stop(bridge_left ? "wifid asked to leave" : "wifid asked for a network itself");
		return;
	}
	switch (a_state) {
	case A_WAIT:
		if (radio_join_result() == -1 && radio_join_t0())
			return;				/* a join (wifid's) runs: see how it ends */
		if (bridge_wifid_join || radio_joined()) {
			a_state = A_DONE;
			wipe_passwords();
			SAY("AUTO: - not needed: %s", bridge_wifid_join ? "wifid joined" : "already joined");
			return;
		}
		if (wland_conf_active()) {
			a_state = A_DONE;
			wipe_passwords();
			SAY("AUTO: - not needed: wland has wlan.conf or its remembered network (v9 path)");
			return;
		}
		if (bridge_left) {
			a_state = A_DONE;
			wipe_passwords();
			SAY("AUTO: - not done: wifid asked to leave");
			return;
		}
		if (!candidates()) {
			if (!kc_retried && transient(kc_air_st)) {
				if (now < t0 + KC_RETRY_MS)
					return;
				kc_retried = 1;
				SAY("AUTO: - no password yet (%s): reading the keychain again", st_name(kc_air_st));
				scan_list(" again");
				kc_start();
				return;
			}
			a_state = A_DONE;
			SAY("AUTO: - nothing to join: no keychain password for the %u visible networks (AirPort query: %s)", nvis,
			    st_name(kc_air_st));
			wipe_passwords();
			return;
		}
		a_joins_seen = bridge_n_join;
		a_i = 0;
		while (a_i < nvis && !vis[a_i].has)
			a_i++;
		a_tries = 0;
		a_next = now;
		a_state = A_NEXT;
		SAY("AUTO: no join from wifid %u s after the first scan: wland joins from the keychain (%u candidates)",
		    AUTO_MS / 1000, candidates());
		return;
	case A_NEXT: {
		if (now < a_next)
			return;
		struct vnet *e = &vis[a_i];
		char ssid[33];
		memcpy(ssid, e->ssid, e->sl);
		ssid[e->sl] = 0;
		text_of(t, sizeof(t), e->ssid, e->sl);
		int r = radio_join(ssid, e->pass);	/* the PMK is derived here, on the phone (PBKDF2-SHA1 4096) */
		SAY("AUTO: '%s' join (%s, ch%u %d) -> %d", t, strlen(e->pass) == 64 ? "the PMK kept in memory" :
		    "keychain password, PMK derived here",
		    channel_of(e->freq), e->rssi, r);
		if (r) {
			a_tries = 3;			/* refused at once: the next candidate */
			auto_failed(now);
			return;
		}
		a_state = A_JOINING;
		return;
	}
	case A_JOINING: {
		int r = radio_join_result();
		struct vnet *e = &vis[a_i];
		text_of(t, sizeof(t), e->ssid, e->sl);
		if (r == -1)
			return;
		if (r == 0) {
			uint8_t pmk[32];
			SAY("AUTO: '%s' join OK in %llu ms", t, (unsigned long long)(now - radio_join_t0()));
			known_save();			/* v9's file: SSID + PMK, root 0600, so the next boots join it */
			/* rejoins after a loss use the PMK: the passphrase leaves memory */
			wipe_passwords();
			for (unsigned i = 0; i < nvis; i++)
				vis[i].has = i == a_i;
			if (radio_pmk(pmk)) {
				hex_of(e->pass, pmk, 32);
				memset(pmk, 0, sizeof(pmk));
			} else {
				e->has = 0;
			}
			a_state = A_UP;
			return;
		}
		a_tries++;
		SAY("AUTO: '%s' join FAILED (%s), try %u", t, strerror(r), a_tries);
		auto_failed(now);
		return;
	}
	case A_UP: {
		int r = radio_join_result();
		if (r != ENOTCONN)
			return;
		struct vnet *e = &vis[a_i];
		text_of(t, sizeof(t), e->ssid, e->sl);
		if (!e->has) {
			auto_stop("link lost and no PMK to join again");
			return;
		}
		SAY("AUTO: '%s' link lost: joining again in 3 s (PMK)", t);
		a_tries = 0;
		a_next = now + 3000;
		a_state = A_NEXT;
		return;
	}
	default:
		return;
	}
}

/* ---------------------------------------------------------------- DHCP of wland's own (en0 without IPv4) */

static struct {
	int state;			/* 0 idle, 1 DISCOVER sent, 2 REQUEST sent, 3 bound, 4 iOS has an address */
	uint32_t xid, offered, server, ip, mask, router, lease;		/* network order (lease: seconds) */
	uint64_t sent_ms, start_ms, bound_ms;
	unsigned tries, rounds;
} dh;
static int link_was_up;
static uint64_t link_at, ip_check_at;

static uint16_t csum16(const uint8_t *p, unsigned len)
{
	uint32_t s = 0;
	for (unsigned i = 0; i + 1 < len; i += 2)
		s += (uint32_t)(p[i] << 8 | p[i + 1]);
	if (len & 1)
		s += (uint32_t)p[len - 1] << 8;
	while (s >> 16)
		s = (s & 0xffff) + (s >> 16);
	return (uint16_t)~s;
}

static void dh_send(int type)
{
	uint8_t f[14 + 20 + 8 + 300];
	memset(f, 0, sizeof(f));
	uint8_t *ip = f + 14, *u = ip + 20, *b = u + 8, *o;
	memset(f, 0xff, 6);
	memcpy(f + 6, radio_mac, 6);
	f[12] = 0x08;
	b[0] = 1;				/* BOOTREQUEST, Ethernet, 6-byte address */
	b[1] = 1;
	b[2] = 6;
	memcpy(b + 4, &dh.xid, 4);
	uint16_t secs = htons((uint16_t)((link_ms() - dh.start_ms) / 1000));
	memcpy(b + 8, &secs, 2);
	b[10] = 0x80;				/* answers broadcast: en0 has no address yet */
	memcpy(b + 28, radio_mac, 6);
	o = b + 236;
	*o++ = 99; *o++ = 130; *o++ = 83; *o++ = 99;
	*o++ = 53; *o++ = 1; *o++ = (uint8_t)type;
	*o++ = 61; *o++ = 7; *o++ = 1;
	memcpy(o, radio_mac, 6);
	o += 6;
	if (type == 3) {
		*o++ = 50; *o++ = 4;
		memcpy(o, &dh.offered, 4);
		o += 4;
		*o++ = 54; *o++ = 4;
		memcpy(o, &dh.server, 4);
		o += 4;
	}
	*o++ = 12; *o++ = 6;
	memcpy(o, "iPhone", 6);
	o += 6;
	*o++ = 55; *o++ = 4; *o++ = 1; *o++ = 3; *o++ = 6; *o++ = 51;
	*o++ = 255;
	uint16_t tot = 20 + 8 + 300, ul = 8 + 300;
	ip[0] = 0x45;
	ip[2] = (uint8_t)(tot >> 8);
	ip[3] = (uint8_t)tot;
	ip[8] = 64;
	ip[9] = 17;
	memset(ip + 16, 0xff, 4);
	uint16_t c = csum16(ip, 20);
	ip[10] = (uint8_t)(c >> 8);
	ip[11] = (uint8_t)c;
	u[1] = 68;
	u[3] = 67;
	u[4] = (uint8_t)(ul >> 8);
	u[5] = (uint8_t)ul;
	int r = radio_tx_ether(f, sizeof(f));
	dh.sent_ms = link_ms();
	LOG("dhcp: %s sent (xid %08x, try %u) -> %d", type == 1 ? "DISCOVER" : "REQUEST", ntohl(dh.xid), dh.tries + 1, r);
}

static void dh_start(void)
{
	arc4random_buf(&dh.xid, sizeof(dh.xid));
	dh.state = 1;
	dh.tries = 0;
	dh.start_ms = link_ms();
	dh_send(1);
}

static int route_default(uint32_t gw, int type)
{
	struct {
		struct rt_msghdr h;
		struct sockaddr_in dst, gw, mask;
	} m;
	memset(&m, 0, sizeof(m));
	int s = socket(PF_ROUTE, SOCK_RAW, 0);
	if (s < 0)
		return errno;
	m.h.rtm_msglen = sizeof(m);
	m.h.rtm_version = RTM_VERSION;
	m.h.rtm_type = (unsigned char)type;
	m.h.rtm_flags = RTF_UP | RTF_GATEWAY | RTF_STATIC;
	m.h.rtm_addrs = RTA_DST | RTA_GATEWAY | RTA_NETMASK;
	m.h.rtm_pid = getpid();
	m.h.rtm_seq = 1;
	m.dst.sin_len = m.gw.sin_len = m.mask.sin_len = sizeof(struct sockaddr_in);
	m.dst.sin_family = m.gw.sin_family = m.mask.sin_family = AF_INET;
	m.gw.sin_addr.s_addr = gw;
	int r = write(s, &m, sizeof(m)) == (ssize_t)sizeof(m) ? 0 : errno;
	close(s);
	return r;
}

static void ifa_set(struct sockaddr *sa, uint32_t a)
{
	struct sockaddr_in *in = (struct sockaddr_in *)(void *)sa;
	in->sin_len = sizeof(*in);
	in->sin_family = AF_INET;
	in->sin_addr.s_addr = a;
}

static int en0_set(char *res, size_t n)
{
	struct ifaliasreq ifra;
	struct ifreq ifr;
	int s = socket(AF_INET, SOCK_DGRAM, 0), e1 = 0, e2;
	if (s < 0) {
		snprintf(res, n, "socket: %s", strerror(errno));
		return -1;
	}
	memset(&ifra, 0, sizeof(ifra));
	snprintf(ifra.ifra_name, sizeof(ifra.ifra_name), "%s", AJ_IF);
	ifa_set(&ifra.ifra_addr, dh.ip);
	ifa_set(&ifra.ifra_broadaddr, dh.ip | ~dh.mask);
	ifa_set(&ifra.ifra_mask, dh.mask);
	if (ioctl(s, SIOCAIFADDR, &ifra) < 0)
		e1 = errno;
	memset(&ifr, 0, sizeof(ifr));
	snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", AJ_IF);
	if (ioctl(s, SIOCGIFFLAGS, &ifr) == 0 && !(ifr.ifr_flags & IFF_UP)) {
		ifr.ifr_flags |= IFF_UP;
		(void)ioctl(s, SIOCSIFFLAGS, &ifr);
	}
	close(s);
	e2 = dh.router ? route_default(dh.router, RTM_ADD) : -1;
	if (e2 == EEXIST)
		e2 = route_default(dh.router, RTM_CHANGE);
	snprintf(res, n, "address %s, default route %s", e1 ? strerror(e1) : "set",
		 e2 < 0 ? "none (no router)" : e2 ? strerror(e2) : "set");
	return e1 ? -1 : 0;
}

void autojoin_rx(const uint8_t *e, uint32_t len)
{
	if (dh.state != 1 && dh.state != 2)
		return;
	if (len < 14 + 20 + 8 + 240 || e[12] != 0x08 || e[13] != 0x00 || (e[14] >> 4) != 4 || e[14 + 9] != 17)
		return;
	uint32_t ihl = (e[14] & 0xfu) * 4u;
	if (ihl < 20 || len < 14 + ihl + 8 + 240)
		return;
	const uint8_t *u = e + 14 + ihl, *b = u + 8;
	uint32_t blen = len - 14 - ihl - 8;
	if (u[1] != 67 || u[3] != 68 || b[0] != 2 || memcmp(b + 4, &dh.xid, 4) || memcmp(b + 28, radio_mac, 6) ||
	    b[236] != 99 || b[237] != 130 || b[238] != 83 || b[239] != 99)
		return;
	uint32_t yi, mask = 0, gw = 0, sid = 0, lt = 0;
	int type = 0;
	memcpy(&yi, b + 16, 4);
	for (uint32_t o = 240; o < blen && b[o] != 255;) {
		if (b[o] == 0) {
			o++;
			continue;
		}
		if (o + 2 > blen || o + 2u + b[o + 1] > blen)
			break;
		const uint8_t *v = b + o + 2;
		uint8_t l = b[o + 1];
		if (b[o] == 53 && l >= 1)
			type = v[0];
		else if (b[o] == 1 && l >= 4)
			memcpy(&mask, v, 4);
		else if (b[o] == 3 && l >= 4)
			memcpy(&gw, v, 4);
		else if (b[o] == 51 && l >= 4) {
			memcpy(&lt, v, 4);
			lt = ntohl(lt);
		} else if (b[o] == 54 && l >= 4)
			memcpy(&sid, v, 4);
		o += 2u + l;
	}
	char a[16], r[16], res[96], t[40] = "?";
	uint8_t ss[32];
	unsigned sl = radio_ssid(ss, NULL);
	text_of(t, sizeof(t), ss, sl);
	if (type == 2 && dh.state == 1) {
		dh.offered = yi;
		dh.server = sid;
		dh.state = 2;
		dh.tries = 0;
		inet_ntop(AF_INET, &yi, a, sizeof(a));
		LOG("dhcp: OFFER %s", a);
		dh_send(3);
	} else if (type == 5 && dh.state == 2) {
		dh.ip = yi;
		dh.mask = mask ? mask : htonl(0xffffff00);
		dh.router = gw;
		dh.lease = lt ? lt : 3600;
		dh.state = 3;
		dh.bound_ms = link_ms();
		int ok = en0_set(res, sizeof(res));
		inet_ntop(AF_INET, &dh.ip, a, sizeof(a));
		inet_ntop(AF_INET, &dh.router, r, sizeof(r));
		SAY("AUTO: '%s' dhcp ACK %s/%u router %s lease %u s: %s%s", t, a, (unsigned)__builtin_popcount(dh.mask), r, dh.lease,
		    res, ok ? " (FAILED)" : "");
	} else if (type == 6) {
		SAY("AUTO: '%s' dhcp NAK: starting over", t);
		dh_start();
	}
}

static void dhcp_poll(uint64_t now)
{
	int up = radio_joined();
	char t[40], a[16];
	uint8_t ss[32];
	if (up && !link_was_up) {
		link_was_up = 1;
		link_at = now;
		memset(&dh, 0, sizeof(dh));
	} else if (!up && link_was_up) {
		link_was_up = 0;
		dh.state = 0;
		return;
	}
	if (!up)
		return;
	if (dh.state == 4 || now < link_at + DHCP_AFTER_MS || now < ip_check_at)
		return;
	ip_check_at = now + 1000;
	uint32_t have = en0_ipv4();
	unsigned sl = radio_ssid(ss, NULL);
	text_of(t, sizeof(t), ss, sl);
	if (have && (dh.state == 0 || ((dh.state == 1 || dh.state == 2) && have != dh.ip))) {
		inet_ntop(AF_INET, &have, a, sizeof(a));
		if (dh.state == 0)
			SAY("DIAG: '%s' en0 has %s %llu s after the join (iOS's own DHCP)", t, a,
			    (unsigned long long)((now - link_at) / 1000));
		else
			SAY("AUTO: '%s' dhcp: en0 got %s meanwhile (iOS): wland stops asking", t, a);
		dh.state = 4;
		return;
	}
	switch (dh.state) {
	case 0:
		SAY("AUTO: '%s' dhcp: no IPv4 on en0 %u s after the join: wland asks (DISCOVER)", t, DHCP_AFTER_MS / 1000);
		dh_start();
		break;
	case 1:
	case 2:
		if (now - dh.sent_ms < 3000 + 1000u * dh.tries)
			break;
		if (++dh.tries > 6) {
			dh.rounds++;
			if (dh.rounds == 1 || dh.rounds % 10 == 0)
				SAY("AUTO: '%s' dhcp: no %s after 7 tries: starting over", t, dh.state == 1 ? "OFFER" : "ACK");
			dh_start();
		} else {
			dh_send(dh.state == 1 ? 1 : 3);
		}
		break;
	case 3:
		if (now - dh.bound_ms > 500ull * dh.lease) {
			LOG("dhcp: half the lease: asking again");
			dh_start();		/* the same address comes back; en0 is set again */
		}
		break;
	default:
		break;
	}
}

/* ---------------------------------------------------------------- from wland's idle loop */

void autojoin_poll(void)
{
	static int rescanned, diag_done, late_done;
	if (!bridge_active())
		return;
	uint64_t now = link_ms();
	if (!t0) {
		if (!radio_scans())
			return;
		t0 = now;
		LOG("en0 live (first scan): DIAG at +%u s, AUTO from +%u s", DIAG_MS / 1000, AUTO_MS / 1000);
	}
	kc_poll(now);
	if (!rescanned && now >= t0 + DIAG_MS - 7000) {
		rescanned = 1;			/* a fresh scan for the list below (an idle radio only) */
		if (!radio_joined() && !(radio_join_result() == -1 && radio_join_t0()))
			radio_rescan(0);
	}
	if (!diag_done && now >= t0 + DIAG_MS) {
		diag_done = 1;
		diag_files();
		diag_wifid("45 s");
		scan_list("");
		kc_start();
	}
	if (!late_done && now >= t0 + 300000) {
		late_done = 1;
		diag_wifid("300 s");
	}
	auto_poll(now);
	dhcp_poll(now);
}
