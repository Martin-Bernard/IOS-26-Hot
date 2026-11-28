/*
 * Host test of bridge.c's wifiui1 announcement (no phone, no kernel): bridge.c is included as is; /dev/wlan is one end of
 * a socketpair (the test plays the kernel's flame_wlan.c on the other end), the radio is faked, ioctl/socket are caught.
 *  1. wland's own join (v9/AUTO, not asked by wifid) comes up -> FW_LINK, then 1 s later a fresh list with the joined
 *     network's record (FW_BSS_BEGIN, FW_BSS, FW_SCAN_DONE), 0.5 s later ONE Apple80211 ASSOCIATE on en0: SIOCSA80211,
 *     type 20, 908 bytes, SSID, BSSID, auth 0x1/0x8, cipher 6, the 32-byte PMK.
 *  2. The station's FW_JOIN for it is answered FW_JOIN_DONE 0 at once, radio untouched; wifid's counters and flags untouched.
 *  3. A leave from wifid 5 s later is obeyed (FW_LEFT 0, radio dropped) without stopping wland's rejoin; the next link up
 *     is not announced again.
 *  4. A join that wifid really asks for (another network) still goes to the radio as before (radio_join, bridge_joins=1).
 *  5. wifid's own join link-up is never announced; no line holds the PMK.
 * Build: cc -O1 -Wall -Wextra -Werror -Wno-unused-parameter -o test-wifiui test-wifiui.c ; prints WIFIUI_TEST_OK.
 */
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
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

static int t_open(const char *path, int flags, ...);
static int t_ioctl(int fd, unsigned long request, ...);
static int t_socket(int domain, int type, int protocol);
static int t_kill(pid_t pid, int sig);
#define open t_open
#define ioctl t_ioctl
#define socket t_socket
#define kill t_kill
#include "bridge.c"
#undef open
#undef ioctl
#undef socket
#undef kill

#ifdef __linux__	/* (WSL check only: no sysctl in glibc; macOS has the real one) */
int sysctl(int *name, unsigned namelen, void *old, size_t *oldlen, void *new_, size_t newlen) { errno = ENOSYS; return -1; }
#endif

#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

/* ---- fakes ---- */
static int kfd = -1, wfd = -1;		/* kernel side, wland side of /dev/wlan */
static uint64_t now_ms = 1000;
uint64_t link_ms(void) { return now_ms; }
void link_note_activity(void) {}
void autojoin_rx(const uint8_t *frame, uint32_t len) {}
void gnss_ntp_time(uint64_t utc_ms) {}
const uint8_t radio_mac[6] = { 2, 0x50, 0x49, 0x58, 0x45, 0x4c };
void (*radio_rx_hook)(const uint8_t *frame, uint32_t len);
void (*radio_link_hook)(int up);
static int r_joined, r_running, r_scans = 1, r_join_calls, r_disconnects;
static uint8_t r_ssid[32], r_bssid[6] = { 0x10, 0x20, 0x30, 0x40, 0x50, 0x60 }, r_pmk[32];
static unsigned r_ssid_len;
unsigned radio_scans(void) { return (unsigned)r_scans; }
void radio_scan_now(void) {}
void radio_rescan(unsigned ms) {}
int radio_scanning(void) { return 0; }
int radio_joined(void) { return r_joined; }
int radio_join_result(void) { return r_running ? -1 : r_joined ? 0 : ENOTCONN; }
uint64_t radio_join_t0(void) { return 0; }
int radio_tx_ether(const uint8_t *frame, uint32_t len) { return 0; }
int radio_join(const char *ssid, const char *pass) { r_join_calls++; r_running = 1; return 0; }
void radio_disconnect(void)
{
	r_disconnects++;
	if (r_joined) {
		r_joined = 0;
		radio_link_hook(0);
	}
}
unsigned radio_ssid(uint8_t ssid[32], uint8_t bssid[6])
{
	if (!r_ssid_len)
		return 0;
	memcpy(ssid, r_ssid, r_ssid_len);
	if (bssid)
		memcpy(bssid, r_bssid, 6);
	return r_ssid_len;
}
int radio_pmk(uint8_t pmk[32])
{
	if (!r_joined)
		return 0;
	memcpy(pmk, r_pmk, 32);
	return 1;
}
int radio_heard(unsigned i, struct radio_bss *out)
{
	if (i > 0)
		return -1;
	memset(out, 0, sizeof(*out));
	memcpy(out->bssid, r_bssid, 6);
	memcpy(out->ssid, "Maison", 6);
	out->ssid_len = 6;
	out->freq = 5500;
	out->rssi = -64;
	out->capab = 0x11;
	out->ie_len = 2;
	out->ie[0] = 48;		/* (an RSN element, empty) */
	return 0;
}

static int ioctls;
static unsigned long io_req;
static struct ui_req io_r;
static struct ui_assoc io_a;
static int t_open(const char *path, int flags, ...)
{
	if (!strcmp(path, "/dev/wlan"))
		return wfd;
	errno = ENOENT;
	return -1;
}
static int t_socket(int domain, int type, int protocol) { return 99; }
static int t_kill(pid_t pid, int sig) { return 0; }
static int t_ioctl(int fd, unsigned long request, ...)
{
	va_list ap;
	va_start(ap, request);
	struct ui_req *r = va_arg(ap, struct ui_req *);
	va_end(ap);
	ioctls++;
	io_req = request;
	io_r = *r;
	if (r->length == sizeof(io_a))
		memcpy(&io_a, r->data, sizeof(io_a));
	return 0;
}

/* the kernel's side: the messages wland wrote since the last call */
static int got[32], ngot;
static int32_t last_status;
static void drain(void)
{
	uint8_t m[FW_MSG_MAX];
	ngot = 0;
	for (;;) {
		ssize_t n = recv(kfd, m, sizeof(m), MSG_DONTWAIT);
		if (n < (ssize_t)sizeof(struct fw_hdr))
			break;
		struct fw_hdr h;
		memcpy(&h, m, sizeof(h));
		if (ngot < 32)
			got[ngot++] = h.type;
		if ((h.type == FW_JOIN_DONE || h.type == FW_LEFT || h.type == FW_SCAN_DONE) && h.len >= 4)
			memcpy(&last_status, m + sizeof(h), 4);
	}
}
static int has(int type)
{
	for (int i = 0; i < ngot; i++)
		if (got[i] == type)
			return 1;
	return 0;
}
static void kernel_send(uint16_t type, const void *data, uint16_t len)
{
	uint8_t m[FW_MSG_MAX];
	struct fw_hdr h = { type, len };
	memcpy(m, &h, sizeof(h));
	memcpy(m + sizeof(h), data, len);
	CHECK(send(kfd, m, sizeof(h) + len, 0) == (ssize_t)(sizeof(h) + len));
}
static void run(uint64_t ms)	/* wland's idle loop for MS ms (10 ms steps) */
{
	for (uint64_t t = 0; t < ms; t += 10) {
		now_ms += 10;
		bridge_poll();
	}
}
static void join_from_kernel(const char *ssid)
{
	struct fw_join j;
	memset(&j, 0, sizeof(j));
	j.ssid_len = (uint8_t)strlen(ssid);
	memcpy(j.ssid, ssid, j.ssid_len);
	memcpy(j.bssid, r_bssid, 6);
	j.key_kind = FW_KEY_PMK;
	j.key_len = 32;
	memcpy(j.key, r_pmk, 32);
	kernel_send(FW_JOIN, &j, sizeof(j));
}

int main(void)
{
	int sv[2];
	setvbuf(stdout, NULL, _IOLBF, 0);
	CHECK(socketpair(AF_UNIX, SOCK_DGRAM, 0, sv) == 0);
	kfd = sv[0];
	wfd = sv[1];
	CHECK(fcntl(wfd, F_SETFL, O_NONBLOCK) == 0);
	for (int i = 0; i < 32; i++)
		r_pmk[i] = (uint8_t)(0xA0 + i);
	CHECK(bridge_open() == 0);
	run(20);
	drain();
	CHECK(has(FW_HELLO));
	run(2000);			/* configd check (faked: no SC file, no kill) */
	drain();

	/* 1. wland's own join (v9 path) comes up */
	memcpy(r_ssid, "Maison", 6);
	r_ssid_len = 6;
	r_joined = 1;
	radio_link_hook(1);
	drain();
	CHECK(has(FW_LINK) && ioctls == 0);
	run(900);
	drain();
	CHECK(!has(FW_BSS) && ioctls == 0);
	run(200);
	drain();
	CHECK(has(FW_BSS_BEGIN) && has(FW_BSS) && has(FW_SCAN_DONE) && ioctls == 0);
	run(600);
	drain();
	CHECK(ioctls == 1);
	CHECK(io_req == 0x802869c8UL && !strcmp(io_r.ifname, "en0") && io_r.type == 20 && io_r.length == 908);
	CHECK(io_a.ssid_length == 6 && !memcmp(io_a.ssid, "Maison", 6) && !memcmp(io_a.bssid, r_bssid, 6));
	CHECK(io_a.auth_lower == 1 && io_a.auth_upper == 8 && io_a.key_cipher == 6 && io_a.key_length == 32);
	CHECK(!memcmp(io_a.key, r_pmk, 32));
	printf("1. ASSOCIATE en0 type 20, 908 B, SSID+BSSID, auth 0x1/0x8, cipher 6, PMK 32 B: ok (after FW_LINK and a fresh list)\n");

	/* 2. the station's FW_JOIN for it */
	join_from_kernel("Maison");
	run(20);
	drain();
	CHECK(has(FW_JOIN_DONE) && last_status == 0);
	CHECK(r_join_calls == 0 && r_disconnects == 0 && r_joined);
	CHECK(bridge_n_join == 0 && bridge_joins == 0 && bridge_wifid_join == 0 && bridge_left == 0);
	CHECK(ui.state == UI_DONE && ui.announced == 1 && ui.pending == 0);
	run(5000);
	drain();
	CHECK(ioctls == 1);		/* announced once */
	printf("2. FW_JOIN answered JOIN_DONE 0 at once, radio untouched, wifid's counters/flags untouched: ok\n");

	/* 3. wifid leaves 5 s later: obeyed, rejoin not stopped, no new announcement */
	kernel_send(FW_LEAVE, NULL, 0);
	run(20);
	drain();
	CHECK(has(FW_LEFT) && last_status == 0 && r_disconnects == 1 && !r_joined);
	CHECK(bridge_left == 0 && bridge_joins == 0 && ui.refused == 1);
	r_joined = 1;			/* wland's v9 rejoin */
	radio_link_hook(1);
	run(3000);
	drain();
	CHECK(ioctls == 1);
	printf("3. leave from wifid 5 s after: obeyed (FW_LEFT 0), bridge_left/joins 0 (wland rejoins), no 2nd announcement: ok\n");

	/* 4. a join wifid really asks (another network) goes to the radio as before */
	join_from_kernel("Voisin");
	run(20);
	CHECK(r_join_calls == 1 && bridge_n_join == 1 && bridge_joins == 1);
	printf("4. wifid's own join of another network: radio_join, bridge_joins=1 (unchanged path): ok\n");

	/* 5. wifid's own join link-up is not announced (fresh state) */
	memset(&ui, 0, sizeof(ui));
	r_joined = 0;
	r_running = 0;
	join_pending = 0;
	join_from_kernel("Voisin");
	run(20);
	CHECK(join_pending == 1);
	memcpy(r_ssid, "Voisin", 6);
	r_joined = 1;
	radio_link_hook(1);
	r_running = 0;
	run(3000);
	CHECK(ioctls == 1 && ui.state == UI_IDLE);
	printf("5. link up of wifid's own join: no announcement: ok\n");
	printf("WIFIUI_TEST_OK\n");
	return 0;
}
