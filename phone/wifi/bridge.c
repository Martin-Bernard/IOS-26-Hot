/*
 * The kernel's Wi-Fi station over /dev/wlan (flamewlan.h; the kernel side is bsd/dev/flame_wlan.c, under en0
 * and wifid's Apple80211 requests): wifid's scans and joins come here as requests, en0's frames both ways.
 * In this mode iOS does the IP side itself on en0 (configd, DHCP), so ipnet.c's utun is not made. Without the
 * device (an older kernel, or boot-arg sweetwifid=0) wland keeps its own utun.
 */
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <stddef.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include "flamewlan.h"
#include "link.h"
#include "radio.h"
#include "gnss.h"
#include "bridge.h"
#include "autojoin.h"

static int bfd = -1;
static int hello_sent, configd_checked;
static int scan_pending, join_pending;
static unsigned scans_at;
static uint64_t hello_ms, scan_deadline, join_deadline, last_bg_scan;
int bridge_joins;	/* wifid has asked for a network (or to leave): wland's own wlan.conf join stands down */
int bridge_wifid_join, bridge_left;
unsigned bridge_n_scan, bridge_n_join, bridge_n_leave, bridge_n_tx;	/* v10w: what wifid asked (autojoin.c DIAG) */

#define SC_PREFS	"/private/var/preferences/SystemConfiguration/preferences.plist"
#define SC_NETIF	"/private/var/preferences/SystemConfiguration/NetworkInterfaces.plist"

static void bridge_console(const char *msg)
{
	int cfd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (cfd >= 0) {
		(void)write(cfd, msg, strlen(msg));
		close(cfd);
	}
}

static int has_ascii(const uint8_t *buf, size_t len, const char *needle)
{
	size_t nlen = strlen(needle);
	if (!nlen || len < nlen)
		return 0;
	for (size_t i = 0; i + nlen <= len; i++) {
		if (!memcmp(buf + i, needle, nlen))
			return 1;
	}
	return 0;
}

/*
 * configd starts at boot (~13 s) before wland finishes booting the modem + WCN3990 (~22 s), so on the
 * first boot without Wi-Fi it writes a SystemConfiguration preferences.plist with no en0 NetworkService.
 * Once FW_HELLO has published en0 + RedwoodWLAN in IORegistry, check preferences.plist and, if en0 is
 * missing, move the stale pre-Wi-Fi plist aside and SIGTERM configd so launchd respawns it with en0 live.
 */
static void ensure_en0_configd(void)
{
	static uint8_t buf[65536];
	int has_en0 = 0;
	int fd = open(SC_PREFS, O_RDONLY);
	if (fd >= 0) {
		ssize_t n = read(fd, buf, sizeof(buf));
		close(fd);
		if (n > 0 && has_ascii(buf, (size_t)n, "en0"))
			has_en0 = 1;
	}
	if (has_en0) {
		printf("[%6llu] bridge: SystemConfiguration already has en0\n", (unsigned long long)link_ms());
		return;
	}
	if (fd >= 0) {
		(void)rename(SC_PREFS, SC_PREFS ".pre-wifi");
		(void)rename(SC_NETIF, SC_NETIF ".pre-wifi");
	}
	int mib[4] = { CTL_KERN, KERN_PROC, KERN_PROC_ALL, 0 };
	size_t len = 0;
	int killed = 0;
	if (sysctl(mib, 3, NULL, &len, NULL, 0) == 0 && len > 0) {
		len += len / 4;
		struct kinfo_proc *p = malloc(len);
		if (p && sysctl(mib, 3, p, &len, NULL, 0) == 0) {
			int count = (int)(len / sizeof(*p));
			for (int i = 0; i < count; i++) {
				if (!strcmp(p[i].kp_proc.p_comm, "configd") &&
				    kill(p[i].kp_proc.p_pid, SIGTERM) == 0)
					killed++;
			}
		}
		free(p);
	}
	printf("[%6llu] bridge: seeded en0 in SystemConfiguration (killed %d configd)\n",
	       (unsigned long long)link_ms(), killed);
	bridge_console("wland: seeded en0 in SystemConfiguration (restarted configd)\n");
}

static void bridge_send(uint16_t type, const void *data, size_t len)
{
	uint8_t m[FW_MSG_MAX];
	struct fw_hdr h = { type, (uint16_t)len };
	if (bfd < 0 || len > sizeof(m) - sizeof(h))
		return;
	memcpy(m, &h, sizeof(h));
	if (len)
		memcpy(m + sizeof(h), data, len);
	link_note_activity();
	if (write(bfd, m, sizeof(h) + len) < 0 && type != FW_RX)
		printf("[%6llu] bridge: write type %u: %s\n", (unsigned long long)link_ms(), type, strerror(errno));
}

static void bridge_status(uint16_t type, int32_t status)
{
	bridge_send(type, &status, sizeof(status));
}

/*
 * What iOS does with the link once it is up, read from the frames that pass here (nothing is changed): its DHCP
 * (DISCOVER/REQUEST out, OFFER/ACK in: address, router, DNS, lease), the address it then puts on en0 (getifaddrs),
 * its first DNS answer, its first TCP connection and the time server. A "WIFI " line each on the screen console
 * (wland.c, wlandcons=1), with the time since the join was asked; the rest in the log only.
 */
static struct {
	uint64_t link_ms, ack_ms, en0_next, summary_at;
	unsigned discovers, requests, offers, acks, naks, out, in;
	unsigned dns_q, dns_a, syn, synack, ntp_q, ntp_a, summaries;
	uint32_t ip, mask, router, dns[2], lease;
	int en0_said, dns_said, tcp_said, ntp_said, late_said;
} nw;

#define IPQ(a)	(unsigned)((a) >> 24), (unsigned)(((a) >> 16) & 0xff), (unsigned)(((a) >> 8) & 0xff), (unsigned)((a) & 0xff)

static unsigned since_join(void)
{
	uint64_t t0 = radio_join_t0(), now = link_ms();
	return t0 && now >= t0 ? (unsigned)(now - t0) : 0;
}

static uint32_t be32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static unsigned prefix_len(uint32_t mask)
{
	unsigned n = 0;
	while (n < 32 && (mask & (0x80000000u >> n)))
		n++;
	return n;
}

static void watch_dhcp(const uint8_t *b, uint32_t n, int out)
{
	static const char *const names[] = { "?", "DISCOVER", "OFFER", "REQUEST", "DECLINE", "ACK", "NAK", "RELEASE", "INFORM" };
	uint32_t mask = 0, router = 0, dns[2] = { 0, 0 }, lease = 0, server = 0;
	int type = 0;
	if (n < 240 || b[236] != 99 || b[237] != 130 || b[238] != 83 || b[239] != 99)
		return;
	for (uint32_t o = 240; o < n;) {
		uint8_t c = b[o];
		if (c == 0) {
			o++;
			continue;
		}
		if (c == 255 || o + 2 > n || o + 2u + b[o + 1] > n)
			break;
		uint8_t l = b[o + 1];
		const uint8_t *v = b + o + 2;
		if (c == 53 && l >= 1)
			type = v[0];
		else if (c == 1 && l >= 4)
			mask = be32(v);
		else if (c == 3 && l >= 4)
			router = be32(v);
		else if (c == 6 && l >= 4) {
			dns[0] = be32(v);
			dns[1] = l >= 8 ? be32(v + 4) : 0;
		} else if (c == 51 && l >= 4)
			lease = be32(v);
		else if (c == 54 && l >= 4)
			server = be32(v);
		o += 2u + l;
	}
	uint32_t yiaddr = be32(b + 16);
	printf("[%6llu] wifi +%u ms DHCP %s %s (address %u.%u.%u.%u, server %u.%u.%u.%u)\n", (unsigned long long)link_ms(),
	       since_join(), names[type >= 1 && type <= 8 ? type : 0], out ? "sent" : "received", IPQ(yiaddr), IPQ(server));
	if (out) {
		nw.discovers += type == 1;
		nw.requests += type == 3;
		return;
	}
	if (type == 2) {
		nw.offers++;
	} else if (type == 6) {
		nw.naks++;
		printf("[%6llu] WIFI +%u ms DHCP NAK from %u.%u.%u.%u: the router refused the address asked\n",
		       (unsigned long long)link_ms(), since_join(), IPQ(server));
	} else if (type == 5) {
		nw.acks++;
		nw.ip = yiaddr;
		nw.mask = mask;
		nw.router = router;
		nw.dns[0] = dns[0];
		nw.dns[1] = dns[1];
		nw.lease = lease;
		nw.ack_ms = link_ms();
		nw.en0_said = 0;
		nw.en0_next = nw.ack_ms + 300;
		printf("[%6llu] WIFI +%u ms DHCP ACK %u.%u.%u.%u/%u router %u.%u.%u.%u DNS %u.%u.%u.%u %u.%u.%u.%u lease %u s"
		       " (%u DISCOVER, %u REQUEST, %u ms after the link)\n", (unsigned long long)nw.ack_ms, since_join(), IPQ(yiaddr),
		       prefix_len(mask), IPQ(router), IPQ(dns[0]), IPQ(dns[1]), lease, nw.discovers, nw.requests,
		       nw.link_ms ? (unsigned)(nw.ack_ms - nw.link_ms) : 0);
	}
}

/* an Ethernet II frame out (from en0) or in (to en0) */
static void watch(const uint8_t *e, uint32_t len, int out)
{
	if (out)
		nw.out++;
	else
		nw.in++;
	if (len < 14 + 20 + 8 || e[12] != 0x08 || e[13] != 0x00 || (e[14] >> 4) != 4)
		return;
	const uint8_t *ip = e + 14;
	uint32_t ihl = (ip[0] & 0xfu) * 4u;
	if (ihl < 20 || len < 14 + ihl + 8)
		return;
	const uint8_t *l4 = ip + ihl;
	uint32_t l4len = len - 14 - ihl, src = be32(ip + 12), dst = be32(ip + 16);
	uint16_t sport = (uint16_t)(l4[0] << 8 | l4[1]), dport = (uint16_t)(l4[2] << 8 | l4[3]);
	int off_link = nw.mask && ((out ? dst : src) & nw.mask) != (nw.ip & nw.mask);
	if (ip[9] == 17) {
		if (out && sport == 68 && dport == 67) {
			watch_dhcp(l4 + 8, l4len - 8, 1);
		} else if (!out && sport == 67 && dport == 68) {
			watch_dhcp(l4 + 8, l4len - 8, 0);
		} else if (out && dport == 53) {
			nw.dns_q++;
		} else if (!out && sport == 53) {
			nw.dns_a++;
			if (!nw.dns_said) {
				nw.dns_said = 1;
				printf("[%6llu] WIFI +%u ms DNS works: first answer from %u.%u.%u.%u (%u question(s) so far)\n",
				       (unsigned long long)link_ms(), since_join(), IPQ(src), nw.dns_q);
			}
		} else if (out && dport == 123) {
			nw.ntp_q++;
		} else if (!out && sport == 123) {
			nw.ntp_a++;
			/* gps2: the server's transmit time (NTP payload bytes 40..47, seconds since 1900 + fraction) for
			 * the GNSS engine's UTC time injection; only a server answer (mode 4), stratum 1..15, not "alarm" */
			if (l4len >= 8 + 48) {
				const uint8_t *np = l4 + 8;
				uint32_t secs = (uint32_t)np[40] << 24 | (uint32_t)np[41] << 16 | (uint32_t)np[42] << 8 | np[43];
				uint32_t frac = (uint32_t)np[44] << 24 | (uint32_t)np[45] << 16 | (uint32_t)np[46] << 8 | np[47];
				if ((np[0] & 7) == 4 && np[1] >= 1 && np[1] <= 15 && (np[0] >> 6) != 3 && secs > 2208988800u)
					gnss_ntp_time((uint64_t)(secs - 2208988800u) * 1000ull + (((uint64_t)frac * 1000ull) >> 32));
			}
			if (!nw.ntp_said) {
				nw.ntp_said = 1;
				printf("[%6llu] WIFI +%u ms a time server (NTP %u.%u.%u.%u) answered: the clock can be set\n",
				       (unsigned long long)link_ms(), since_join(), IPQ(src));
			}
		}
	} else if (ip[9] == 6 && l4len >= 14) {
		uint8_t fl = l4[13];
		if (out && (fl & 0x12) == 0x02) {
			nw.syn++;
		} else if (!out && (fl & 0x12) == 0x12) {
			nw.synack++;
			if (!nw.tcp_said) {
				nw.tcp_said = 1;
				printf("[%6llu] WIFI +%u ms TCP works: first answer from %u.%u.%u.%u port %u%s (%u connection(s) asked)\n",
				       (unsigned long long)link_ms(), since_join(), IPQ(src), sport,
				       off_link ? ", through the router: default route OK" : " (on the local network)", nw.syn);
			}
		}
	}
}

/* from bridge_poll: en0's address once the ACK is in, the late DHCP, the traffic summary */
static void watch_poll(void)
{
	uint64_t now = link_ms();
	if (nw.ack_ms && !nw.en0_said && now >= nw.en0_next) {
		struct ifaddrs *list = NULL;
		uint32_t have = 0;
		nw.en0_next = now + 500;
		if (getifaddrs(&list) == 0) {
			for (struct ifaddrs *i = list; i; i = i->ifa_next)
				if (i->ifa_addr && i->ifa_addr->sa_family == AF_INET && !strcmp(i->ifa_name, "en0"))
					have = ntohl(((const struct sockaddr_in *)(const void *)i->ifa_addr)->sin_addr.s_addr);
			freeifaddrs(list);
		}
		if (have == nw.ip) {
			nw.en0_said = 1;
			printf("[%6llu] WIFI +%u ms en0 has %u.%u.%u.%u: iOS took the lease (%u ms after the ACK)\n",
			       (unsigned long long)now, since_join(), IPQ(have), (unsigned)(now - nw.ack_ms));
		} else if (now > nw.ack_ms + 10000) {
			nw.en0_said = 1;
			printf("[%6llu] WIFI en0 has %u.%u.%u.%u, not the %u.%u.%u.%u of the ACK, 10 s after it\n",
			       (unsigned long long)now, IPQ(have), IPQ(nw.ip));
		}
	}
	if (nw.link_ms && !nw.acks && !nw.late_said && now > nw.link_ms + 20000) {
		nw.late_said = 1;
		printf("[%6llu] WIFI no DHCP ACK 20 s after the link came up (%u DISCOVER, %u REQUEST sent, %u OFFER, %u NAK received)\n",
		       (unsigned long long)now, nw.discovers, nw.requests, nw.offers, nw.naks);
	}
	if (nw.ack_ms && nw.summaries < 2 && now >= nw.ack_ms + (nw.summaries ? 300000u : 60000u)) {
		nw.summaries++;
		printf("[%6llu] WIFI %u s after the ACK: DNS %u questions / %u answers, TCP %u asked / %u answered, NTP %u/%u, "
		       "frames %u out / %u in\n", (unsigned long long)now, (unsigned)((now - nw.ack_ms) / 1000), nw.dns_q, nw.dns_a,
		       nw.syn, nw.synack, nw.ntp_q, nw.ntp_a, nw.out, nw.in);
	}
}

static void bridge_rx(const uint8_t *frame, uint32_t len)
{
	autojoin_rx(frame, len);	/* v10w: wland's own DHCP answers (only while it asks) */
	if (len <= FW_FRAME_MAX) {
		watch(frame, len, 0);
		bridge_send(FW_RX, frame, len);
	}
}

/*
 * wifiui1: a join wland makes ITSELF (the remembered network, v9 join_poll; the keychain, v10w AUTO) reached en0 as a
 * link (FW_LINK -> KEV_DL_LINK_ON) but never iOS's Wi-Fi side: the kernel posts Apple80211's events (ASSOC_DONE 9,
 * SSID/BSSID_CHANGED 2/3, LINK_CHANGED 4, KEV_IEEE80211) only after a join of ITS station (redwood_sta.c), and
 * flame_sta.c's link hook only turns FW_LINK into the en0 link state. wifid, which had asked for nothing, never heard
 * of the network: Settings said "Not Connected" (journal n2: wland's join at 80.5 s, no kernel "WIFI: link UP" line;
 * wifid 0 scans / 0 joins in 300 s). So wland now hands its join to the kernel's station the way Settings does: an
 * Apple80211 ASSOCIATE (SIOCSA80211, type 20, 908 bytes) on en0 with the SSID, the access point and the PMK (cipher 6)
 * of the link that is up. The station asks wland (FW_JOIN), bridge answers "joined already" at once (radio untouched,
 * wifid's flags untouched: v9/AUTO keep their rejoin), the station takes the network with the scan record sent just
 * before (channel, RSSI, Privacy, RSN element) and posts the events: wifid reads SSID/BSSID/CURRENT_NETWORK/RSSI.
 * If wifid asks to leave within 30 s of that (a network it does not want), wland obeys, announces no more this boot
 * and its own rejoin goes on as before (the Wi-Fi is never lost to this). The PMK never reaches a log line.
 */
#define UI_SIOCSA80211	0x802869c8UL	/* _IOW('i', 200, struct apple80211req) */
struct ui_req {
	char ifname[16];
	int32_t type, value;
	uint32_t length;
	void *data;
};
struct ui_assoc {			/* ASSOCIATE (20) as iOS 26 has it (kernel redwood_apple80211.c, 0145) */
	uint32_t version;
	uint16_t mode, unused_0;
	uint32_t auth_lower, auth_upper;
	uint32_t ssid_length;
	uint8_t ssid[32];
	uint8_t bssid[6], unused_1[2];
	uint32_t key_version, key_length, key_cipher;
	uint16_t key_flags, key_index;
	uint8_t key[64];
	uint8_t rest[768];
};
_Static_assert(sizeof(struct ui_req) == 40, "struct apple80211req: 40 bytes (0x28 in SIOCSA80211)");
_Static_assert(sizeof(struct ui_assoc) == 908 && offsetof(struct ui_assoc, ssid_length) == 0x10 &&
    offsetof(struct ui_assoc, bssid) == 0x34 && offsetof(struct ui_assoc, key_cipher) == 0x44 &&
    offsetof(struct ui_assoc, key) == 0x4c && offsetof(struct ui_assoc, rest) == 0x8c, "ASSOCIATE as iOS 26 has it");

enum { UI_IDLE, UI_LIST, UI_ASK, UI_WAIT, UI_DONE };
static struct {
	int state, tries, refused, in_on_join, pending;	/* pending: requests the station has not brought back yet */
	unsigned announced;
	uint64_t at, asked_ms, done_ms;
	uint8_t ssid[32];
	unsigned ssid_len;
} ui;

static void bridge_list(int32_t status);

/* the link came up (or went down); up and not from wifid's join: announce it in a second */
static void ui_link(int up)
{
	if (!up) {
		if (ui.state != UI_DONE)
			ui.state = UI_IDLE;
		return;
	}
	if (ui.in_on_join || join_pending || ui.refused || !hello_sent)
		return;				/* wifid's own join (it knows), or announcing is off */
	ui.state = UI_LIST;
	ui.tries = 0;
	ui.at = link_ms() + 1000;
}

static int ui_ask(void)
{
	struct ui_assoc a;
	struct ui_req r;
	uint8_t pmk[32];
	memset(&a, 0, sizeof(a));
	memset(&r, 0, sizeof(r));
	ui.ssid_len = radio_ssid(ui.ssid, a.bssid);
	if (!ui.ssid_len || ui.ssid_len > 32 || !radio_joined())
		return ENOTCONN;
	a.version = 1;
	a.mode = 1;
	a.auth_lower = 1;			/* open system, then WPA2-PSK as wifid asks (0x1/0x8) */
	a.ssid_length = ui.ssid_len;
	memcpy(a.ssid, ui.ssid, ui.ssid_len);
	if (radio_pmk(pmk)) {
		a.auth_upper = 8;
		a.key_version = 1;
		a.key_length = 32;
		a.key_cipher = 6;		/* the PMK itself (the kernel's CIPHER_PMK) */
		memcpy(a.key, pmk, 32);
		memset(pmk, 0, sizeof(pmk));
	}
	snprintf(r.ifname, sizeof(r.ifname), "en0");
	r.type = 20;
	r.length = sizeof(a);
	r.data = &a;
	int s = socket(AF_INET, SOCK_DGRAM, 0), rc = 0;
	if (s < 0)
		rc = errno;
	else {
		if (ioctl(s, UI_SIOCSA80211, &r) != 0)
			rc = errno;
		close(s);
	}
	memset(&a, 0, sizeof(a));
	return rc;
}

static void ui_poll(uint64_t now)
{
	char ssid[33];
	if (ui.state != UI_LIST && ui.state != UI_ASK && ui.state != UI_WAIT)
		return;
	if (ui.state != UI_WAIT && now < ui.at)
		return;
	if (!radio_joined()) {
		ui.state = UI_IDLE;
		return;
	}
	if (ui.state == UI_LIST) {
		if (scan_pending) {
			ui.at = now + 1000;	/* wifid's scan answers with the list */
			return;
		}
		bridge_list(0);			/* the kernel gets the joined network's record (channel, RSSI, RSN) */
		ui.state = UI_ASK;
		ui.at = now + 500;
		return;
	}
	if (ui.state == UI_ASK) {
		int rc = ui_ask();
		memcpy(ssid, ui.ssid, ui.ssid_len);
		ssid[ui.ssid_len] = 0;
		ui.tries++;
		printf("[%6llu] WIFI UI: '%s' joined by wland: told to the kernel station for wifid (ASSOCIATE en0, try %d) -> %d\n",
		       (unsigned long long)now, ssid, ui.tries, rc);
		if (rc == 0) {
			ui.state = UI_WAIT;
			ui.pending++;
			ui.asked_ms = now;
			ui.at = now + 30000;	/* (the station may first finish a scan of wifid's: <= 25 s) */
		} else if (ui.tries < 3) {
			ui.at = now + 5000;
		} else {
			ui.state = UI_IDLE;
		}
		return;
	}
	if (now > ui.at) {			/* UI_WAIT: the station did not come to it */
		memcpy(ssid, ui.ssid, ui.ssid_len);
		ssid[ui.ssid_len] = 0;
		printf("[%6llu] WIFI UI: '%s': no FW_JOIN from the kernel station %llu ms after the request (try %d)\n",
		       (unsigned long long)now, ssid, (unsigned long long)(now - ui.asked_ms), ui.tries);
		ui.state = ui.tries < 3 ? UI_ASK : UI_IDLE;
		ui.at = now;
	}
}

/* FW_JOIN: 1 when it is the station taking wland's own join (answered here), 0 for one of wifid's */
static int ui_own_join(const struct fw_join *j)
{
	uint8_t cur[32];
	char ssid[33];
	unsigned cl = radio_ssid(cur, NULL);
	if (ui.pending > 0 && link_ms() - ui.asked_ms > 60000)
		ui.pending = 0;			/* (requests the station merged into one) */
	if (ui.pending <= 0 || j->ssid_len != ui.ssid_len || memcmp(j->ssid, ui.ssid, ui.ssid_len))
		return 0;
	ui.pending--;
	memcpy(ssid, ui.ssid, ui.ssid_len);
	ssid[ui.ssid_len] = 0;
	if (!radio_joined() || cl != j->ssid_len || memcmp(cur, j->ssid, cl)) {
		if (ui.state == UI_WAIT)
			ui.state = UI_IDLE;
		printf("[%6llu] WIFI UI: '%s': the station asked after the link went (%llu ms): answered ENOTCONN\n",
		       (unsigned long long)link_ms(), ssid, (unsigned long long)(link_ms() - ui.asked_ms));
		bridge_status(FW_JOIN_DONE, ENOTCONN);
		return 1;
	}
	if (ui.state == UI_DONE) {		/* a late answer to a repeated request: already announced */
		bridge_status(FW_JOIN_DONE, 0);
		return 1;
	}
	ui.state = UI_DONE;
	ui.done_ms = link_ms();
	ui.announced++;
	printf("[%6llu] WIFI UI: '%s' taken by the kernel station in %llu ms (radio untouched): LINK_CHANGED to wifid (#%u)\n",
	       (unsigned long long)ui.done_ms, ssid, (unsigned long long)(ui.done_ms - ui.asked_ms), ui.announced);
	bridge_status(FW_JOIN_DONE, 0);
	return 1;
}

/* FW_LEAVE right after an announcement: wifid does not want a network it does not know */
static int ui_refused_leave(void)
{
	if (ui.state != UI_DONE || bridge_wifid_join || link_ms() - ui.done_ms > 30000)
		return 0;
	ui.refused = 1;
	ui.state = UI_IDLE;
	printf("[%6llu] WIFI UI: wifid left %llu ms after the announcement: obeyed, no more this boot, wland rejoins\n",
	       (unsigned long long)link_ms(), (unsigned long long)(link_ms() - ui.done_ms));
	return 1;
}

static void bridge_link(int up)
{
	struct fw_link l;
	memset(&l, 0, sizeof(l));
	l.up = (uint8_t)(up != 0);
	l.ssid_len = (uint8_t)radio_ssid(l.ssid, l.bssid);
	printf("[%6llu] bridge: link %s '%.*s'\n", (unsigned long long)link_ms(), up ? "up" : "down", l.ssid_len, l.ssid);
	if (up) {
		memset(&nw, 0, sizeof(nw));	/* a new link: its own DHCP, DNS, TCP */
		nw.link_ms = link_ms();
	} else {
		nw.link_ms = 0;
	}
	bridge_send(FW_LINK, &l, sizeof(l));
	ui_link(up);
}

static int bss_has_ssid(const struct radio_bss *r)
{
	if (!r->ssid_len)
		return 0;
	for (uint8_t i = 0; i < r->ssid_len && i < sizeof(r->ssid); i++)
		if (r->ssid[i] != 0)
			return 1;
	return 0;
}

static int cmp_bss(const void *pa, const void *pb)
{
	const struct radio_bss *a = (const struct radio_bss *)pa;
	const struct radio_bss *b = (const struct radio_bss *)pb;
	int ha = bss_has_ssid(a), hb = bss_has_ssid(b);
	if (ha != hb)
		return hb - ha;				/* real SSIDs before <hidden> */
	if (a->rssi != b->rssi)
		return (int)b->rssi - (int)a->rssi;	/* strongest RSSI descending */
	return memcmp(a->bssid, b->bssid, 6);
}

/* what the scans heard (in the last two minutes), sorted & capped to FW_MAX_BSS (64), then SCAN_DONE */
static void bridge_list(int32_t status)
{
	static struct radio_bss list[128];
	static struct radio_bss r;
	static struct fw_bss b;
	unsigned count = 0, n = 0;
	for (unsigned i = 0; radio_heard(i, &r) == 0; i++) {
		if (r.age_ms > 120000)
			continue;			/* not heard in the last two minutes */
		if (count < sizeof(list) / sizeof(list[0]))
			list[count++] = r;
	}
	if (count > 1)
		qsort(list, count, sizeof(list[0]), cmp_bss);
	unsigned limit = count < 64 ? count : 64;
	bridge_send(FW_BSS_BEGIN, NULL, 0);
	for (unsigned i = 0; i < limit; i++) {
		const struct radio_bss *e = &list[i];
		memset(&b, 0, sizeof(b));
		memcpy(b.bssid, e->bssid, 6);
		memcpy(b.ssid, e->ssid, e->ssid_len);
		b.ssid_len = e->ssid_len;
		b.frequency = e->freq;
		b.rssi = e->rssi;
		b.beacon_interval = e->bintval;
		b.capability = e->capab;
		b.age_ms = e->age_ms;
		b.elements_len = e->ie_len;
		memcpy(b.elements, e->ie, e->ie_len);
		bridge_send(FW_BSS, &b, sizeof(b));
		n++;
	}
	bridge_status(FW_SCAN_DONE, status);
	printf("[%6llu] bridge: scan done, %u/%u networks for wifid\n", (unsigned long long)link_ms(), n, count);
}

/*
 * davinci v9: the network iOS joined. When a join asked by wifid with a key (passphrase or PMK) succeeds, wland
 * keeps that network's SSID and PMK (never the passphrase) in KNOWN_FILE: on the phone only, root, 0600, in a 0700
 * folder; rewritten only when it changes. At the next boots, if wifid has asked for no network 60 s after the
 * first scan, wland joins it itself (wland.c join_poll) and iOS takes the link as usual (configd's DHCP on en0).
 * The PMK never reaches the log, the console or the PC: lines say only the SSID and "PMK".
 */
#define KNOWN_DIR	"/private/var/local/wland"
#define KNOWN_FILE	KNOWN_DIR "/known-network"

static void to_hex(char *out, const uint8_t *in, unsigned n)
{
	static const char d[] = "0123456789abcdef";
	for (unsigned i = 0; i < n; i++) {
		out[2 * i] = d[in[i] >> 4];
		out[2 * i + 1] = d[in[i] & 15];
	}
	out[2 * n] = 0;
}

static int from_hex(const char *in, uint8_t *out, unsigned max)
{
	unsigned n = 0;
	for (; in[0] && in[1] && n < max; in += 2) {
		unsigned v;
		if (sscanf(in, "%2x", &v) != 1)
			return -1;
		out[n++] = (uint8_t)v;
	}
	return in[0] ? -1 : (int)n;
}

void known_save(void)
{
	uint8_t ssid[32], pmk[32];
	char text[192], old[192];
	unsigned sl = radio_ssid(ssid, NULL);
	if (!sl || sl > 32 || !radio_pmk(pmk))
		return;				/* open network: nothing to keep */
	int n = snprintf(text, sizeof(text), "v1\nssid=");
	to_hex(text + n, ssid, sl);
	n += (int)(2 * sl);
	n += snprintf(text + n, sizeof(text) - (size_t)n, "\npmk=");
	to_hex(text + n, pmk, 32);
	n += 64;
	text[n++] = '\n';
	memset(pmk, 0, sizeof(pmk));
	int fd = open(KNOWN_FILE, O_RDONLY | O_NOFOLLOW);
	if (fd >= 0) {
		ssize_t r = read(fd, old, sizeof(old));
		close(fd);
		int same = r == n && !memcmp(old, text, (size_t)n);
		memset(old, 0, sizeof(old));
		if (same) {
			memset(text, 0, sizeof(text));
			return;
		}
	}
	(void)mkdir(KNOWN_DIR, 0700);
	(void)chown(KNOWN_DIR, 0, 0);
	(void)chmod(KNOWN_DIR, 0700);
	(void)unlink(KNOWN_FILE ".new");
	fd = open(KNOWN_FILE ".new", O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW, 0600);
	int ok = fd >= 0;
	if (ok) {
		(void)fchown(fd, 0, 0);
		ok = fchmod(fd, 0600) == 0 && write(fd, text, (size_t)n) == n && fsync(fd) == 0;
		close(fd);
	}
	memset(text, 0, sizeof(text));
	if (!ok || rename(KNOWN_FILE ".new", KNOWN_FILE) != 0) {
		int e = errno;
		(void)unlink(KNOWN_FILE ".new");
		printf("[%6llu] WIFI could not keep '%.*s' for the next boots: %s\n", (unsigned long long)link_ms(), (int)sl, ssid,
		       strerror(e));
		return;
	}
	printf("[%6llu] WIFI remembered '%.*s' for the next boots (SSID + PMK in %s, root 0600, on the phone only)\n",
	       (unsigned long long)link_ms(), (int)sl, ssid, KNOWN_FILE);
}

int known_load(char ssid[33], char pmk_hex[65])
{
	char text[192], *s, *p;
	struct stat st;
	uint8_t raw[32];
	int fd = open(KNOWN_FILE, O_RDONLY | O_NOFOLLOW);
	if (fd < 0)
		return 0;
	if (fstat(fd, &st) != 0 || st.st_uid != 0 || (st.st_mode & 077) != 0 || !S_ISREG(st.st_mode)) {
		close(fd);
		printf("net: %s is not root 0600: ignored\n", KNOWN_FILE);
		return 0;
	}
	ssize_t r = read(fd, text, sizeof(text) - 1);
	close(fd);
	if (r <= 0)
		return 0;
	text[r] = 0;
	s = strstr(text, "\nssid=");
	p = strstr(text, "\npmk=");
	int ok = !strncmp(text, "v1\n", 3) && s && p;
	if (ok) {
		s += 6;
		p += 5;
		s[strcspn(s, "\n")] = 0;
		p[strcspn(p, "\n")] = 0;
		int sl = from_hex(s, raw, 32);
		ok = sl > 0 && memchr(raw, 0, (size_t)sl) == NULL && strlen(p) == 64 && from_hex(p, (uint8_t[32]){0}, 32) == 32;
		if (ok) {
			memcpy(ssid, raw, (size_t)sl);
			ssid[sl] = 0;
			memcpy(pmk_hex, p, 65);
		}
	}
	memset(text, 0, sizeof(text));
	if (!ok)
		printf("net: %s unreadable: ignored\n", KNOWN_FILE);
	return ok;
}

int bridge_open(void)
{
	bfd = open("/dev/wlan", O_RDWR | O_NONBLOCK);
	if (bfd < 0) {
		printf("bridge: no /dev/wlan (%s): wland's own utun\n", strerror(errno));
		return -1;
	}
	radio_rx_hook = bridge_rx;
	radio_link_hook = bridge_link;
	printf("bridge: /dev/wlan open: en0 and wifid\n");
	return 0;
}

static void on_join(const struct fw_join *j)
{
	char pass[65] = "";
	char ssid[33];
	uint8_t cur[32];
	unsigned cl = radio_ssid(cur, NULL);
	bridge_joins = 1;
	memcpy(ssid, j->ssid, j->ssid_len);
	ssid[j->ssid_len] = 0;
	if (radio_joined() && cl == j->ssid_len && !memcmp(cur, j->ssid, cl)) {
		printf("[%6llu] bridge: join '%s': joined already\n", (unsigned long long)link_ms(), ssid);
		bridge_wifid_join = 1;
		ui.in_on_join = 1;		/* wifid asked: it knows (no announcement) */
		bridge_link(1);
		ui.in_on_join = 0;
		bridge_status(FW_JOIN_DONE, 0);
		return;
	}
	if (j->key_kind == FW_KEY_PASSPHRASE && j->key_len >= 8 && j->key_len <= 63) {
		memcpy(pass, j->key, j->key_len);
		pass[j->key_len] = 0;
	} else if (j->key_kind == FW_KEY_PMK && j->key_len == 32) {
		for (int i = 0; i < 32; i++)
			snprintf(pass + 2 * i, 3, "%02x", j->key[i]);	/* radio_join takes the PMK as 64 hex digits */
	}
	if (radio_joined())
		radio_disconnect();
	int scanning_now = radio_scanning();
	int r = radio_join(ssid, pass);
	memset(pass, 0, sizeof(pass));
	printf("[%6llu] WIFI join '%s' asked by wifid (%s)%s -> %d\n", (unsigned long long)link_ms(), ssid,
	       j->key_kind == FW_KEY_PMK ? "PMK" : j->key_kind == FW_KEY_PASSPHRASE ? "passphrase" : "open",
	       scanning_now ? ", a scan is running: the join starts after it" : "", r);
	if (r) {
		bridge_status(FW_JOIN_DONE, r);
		return;
	}
	join_pending = 1;
	join_deadline = link_ms() + 35000;
}

/* from wland's idle loop */
void bridge_poll(void)
{
	static uint8_t m[FW_MSG_MAX];
	if (bfd < 0)
		return;
	if (!hello_sent && radio_scans() > 0) {
		struct fw_hello h;
		memcpy(h.address, radio_mac, 6);
		bridge_send(FW_HELLO, &h, sizeof(h));
		bridge_list(0);
		hello_sent = 1;
		hello_ms = link_ms();
		configd_checked = 0;
		(void)setpriority(PRIO_PROCESS, 0, 0);
		printf("[%6llu] bridge: hello: the kernel makes en0 (priority->0)\n", (unsigned long long)hello_ms);
		bridge_console("wland: FW_HELLO sent -> en0 live\n");
	}
	if (hello_sent && !configd_checked && link_ms() - hello_ms >= 800) {
		configd_checked = 1;
		ensure_en0_configd();
	}
	for (int n = 0; n < 32; n++) {
		ssize_t r = read(bfd, m, sizeof(m));
		if (r < (ssize_t)sizeof(struct fw_hdr))
			break;
		link_note_activity();
		struct fw_hdr h;
		memcpy(&h, m, sizeof(h));
		const uint8_t *p = m + sizeof(h);
		switch (h.type) {
		case FW_SCAN:
			bridge_n_scan++;
			if (scan_pending)
				break;			/* the scan under way answers it */
			if (radio_joined() && link_ms() - last_bg_scan < 15000) {
				bridge_list(0);		/* joined: a background scan at most every 15 s; what is known */
				break;
			}
			scan_pending = 1;
			scans_at = radio_scans();
			scan_deadline = link_ms() + (radio_joined() ? 25000 : 12000);
			if (radio_joined()) {
				last_bg_scan = link_ms();
				radio_scan_now();
			} else {
				radio_rescan(0);
			}
			break;
		case FW_JOIN:
			if (h.len >= sizeof(struct fw_join) && ui_own_join((const struct fw_join *)p))
				break;		/* wifiui1: wland's own join, taken by the station (not wifid's) */
			bridge_n_join++;
			if (h.len >= sizeof(struct fw_join))
				on_join((const struct fw_join *)p);
			else
				bridge_status(FW_JOIN_DONE, EINVAL);
			break;
		case FW_LEAVE:
			bridge_n_leave++;
			if (ui_refused_leave()) {
				radio_disconnect();	/* wland's rejoin (v9/AUTO) is not stopped: bridge_joins/left untouched */
				bridge_status(FW_LEFT, 0);
				break;
			}
			bridge_joins = 1;
			if (radio_joined() || radio_join_result() == -1 || join_pending)
				bridge_left = 1;	/* (a leave while idle does not stop the remembered network) */
			printf("[%6llu] %s\n", (unsigned long long)link_ms(), bridge_left ? "WIFI wifid asked to leave the network" :
			       "bridge: leave (idle)");
			radio_disconnect();
			bridge_status(FW_LEFT, 0);
			break;
		case FW_TX:
			bridge_n_tx++;
			watch(p, h.len, 1);
			radio_tx_ether(p, h.len);
			break;
		default:
			break;
		}
	}
	watch_poll();
	uint64_t now = link_ms();
	ui_poll(now);
	if (scan_pending && (radio_scans() > scans_at || now > scan_deadline)) {
		scan_pending = 0;
		bridge_list(0);			/* (after the deadline: what is known so far) */
	}
	if (join_pending) {
		int r = radio_join_result();
		if (r != -1 || now > join_deadline) {
			join_pending = 0;
			if (r == 0) {
				bridge_wifid_join = 1;	/* wifid is in charge now: wland's remembered-network join stands down */
				known_save();		/* v9: the next boots join it even if wifid does not */
			}
			bridge_status(FW_JOIN_DONE, r == -1 ? ETIMEDOUT : r);
			if (r == -1)
				printf("[%6llu] WIFI join timed out for the kernel (35 s): told wifid\n", (unsigned long long)now);
		}
	}
}

int bridge_active(void)
{
	return bfd >= 0;
}
