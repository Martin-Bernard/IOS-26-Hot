/*
 * Host test of autojoin.c on the CI's macOS runner (wland-davinci workflow): the same C file, Apple's compiler and
 * frameworks, the radio/bridge/link replaced by stubs. Checks, with no phone:
 *  - the keychain reader for real: the parent spawns this binary as `kc`, the child reads a known-networks plist
 *    written here (wifid's iOS 14+ layout) and the host keychain, the parent parses the pipe and prints DIAG lines;
 *  - the parser on a synthetic answer (a password for one visible network, none for the other);
 *  - AUTO: join from the keychain, a failed try then a retry, success -> known_save + passphrase replaced by the
 *    PMK, link lost -> rejoin with the PMK, wifid asking for a network -> wland stands down;
 *  - DHCP: no IPv4 30 s after the join -> DISCOVER; OFFER -> REQUEST (asked address + server); ACK -> bound.
 * Build (CI): clang -DKN_PLIST='"/tmp/aj-kn.plist"' -DAJ_IF='"zz9"' test-autojoin.c -framework CoreFoundation
 *             -framework Security ; prints AUTOJOIN_TEST_OK, exit 1 on the first failed check.
 * Test values only ("Maison", "motdepasse-test"): no real network, no real secret.
 */
#include "autojoin.c"
#include <time.h>

static uint64_t fake_ms;
static int use_fake;
uint64_t link_ms(void)
{
	if (use_fake)
		return fake_ms;
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

const uint8_t radio_mac[6] = { 0x02, 0x50, 0x49, 0x58, 0x45, 0x4c };
static int st_joined, st_result = -1, n_joins, n_known;
static uint64_t st_t0;
static char j_ssid[33], j_pass[65];
static uint8_t txf[2048];
static uint32_t txl;
static int ntx;
static struct radio_bss heard[3];

unsigned radio_scans(void) { return 1; }
void radio_rescan(unsigned ms) { }
void radio_scan_now(void) { }
int radio_join(const char *s, const char *p)
{
	snprintf(j_ssid, sizeof(j_ssid), "%s", s);
	snprintf(j_pass, sizeof(j_pass), "%s", p);
	n_joins++;
	st_result = -1;
	st_t0 = fake_ms ? fake_ms : 1;
	return 0;
}
int radio_join_result(void) { return st_result; }
uint64_t radio_join_t0(void) { return st_t0; }
int radio_joined(void) { return st_joined; }
unsigned radio_ssid(uint8_t s[32], uint8_t b[6])
{
	if (!st_joined)
		return 0;
	memcpy(s, j_ssid, strlen(j_ssid));
	return (unsigned)strlen(j_ssid);
}
int radio_pmk(uint8_t p[32])
{
	if (!st_joined)
		return 0;
	memset(p, 0xab, 32);
	return 1;
}
int radio_tx_ether(const uint8_t *f, uint32_t l)
{
	memcpy(txf, f, l);
	txl = l;
	ntx++;
	return 0;
}
int radio_heard(unsigned i, struct radio_bss *o)
{
	if (i >= 3)
		return -1;
	*o = heard[i];
	return 0;
}
int bridge_active(void) { return 1; }
unsigned bridge_n_scan, bridge_n_join, bridge_n_leave, bridge_n_tx;
int bridge_wifid_join, bridge_left;
void known_save(void)
{
	n_known++;
	printf("(stub) known_save\n");
}
int wland_conf_active(void) { return 0; }

#define CHECK(c) do { if (!(c)) { printf("TEST FAILED line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

static void bss(struct radio_bss *b, const char *ssid, int rssi, unsigned freq, uint8_t last)
{
	memset(b, 0, sizeof(*b));
	memcpy(b->ssid, ssid, strlen(ssid));
	b->ssid_len = (uint8_t)strlen(ssid);
	b->rssi = (int16_t)rssi;
	b->freq = (uint16_t)freq;
	b->age_ms = 1000;
	b->bssid[5] = last;
}

static uint32_t reply(uint8_t *f, int type)
{
	static const uint8_t yi[4] = { 192, 168, 1, 50 }, rt[4] = { 192, 168, 1, 1 }, mk[4] = { 255, 255, 255, 0 };
	memset(f, 0, 400);
	memset(f, 0xff, 6);
	f[11] = 1;
	f[12] = 8;
	uint8_t *ip = f + 14, *u = ip + 20, *b = u + 8, *o;
	ip[0] = 0x45;
	ip[9] = 17;
	u[1] = 67;
	u[3] = 68;
	b[0] = 2;
	b[1] = 1;
	b[2] = 6;
	memcpy(b + 4, &dh.xid, 4);
	memcpy(b + 16, yi, 4);
	memcpy(b + 28, radio_mac, 6);
	b[236] = 99; b[237] = 130; b[238] = 83; b[239] = 99;
	o = b + 240;
	*o++ = 53; *o++ = 1; *o++ = (uint8_t)type;
	*o++ = 54; *o++ = 4; memcpy(o, rt, 4); o += 4;
	*o++ = 1; *o++ = 4; memcpy(o, mk, 4); o += 4;
	*o++ = 3; *o++ = 4; memcpy(o, rt, 4); o += 4;
	*o++ = 51; *o++ = 4; *o++ = 0; *o++ = 1; *o++ = 0x51; *o++ = 0x80;
	*o++ = 255;
	return 14 + 20 + 8 + 300;
}

int main(int argc, char **argv)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	if (argc >= 2 && !strcmp(argv[1], "kc"))
		return autojoin_kc_main(argc, argv);
	bss(&heard[0], "Maison", -40, 2437, 1);
	bss(&heard[1], "Voisin", -70, 5180, 2);
	bss(&heard[2], "Maison", -55, 2412, 3);

	/* 1. a known-networks plist in wifid's iOS 14+ layout */
	CFMutableDictionaryRef top = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFMutableDictionaryRef net = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	int four = 4;
	CFNumberRef n4 = CFNumberCreate(NULL, kCFNumberIntType, &four);
	CFDateRef dt = CFDateCreate(NULL, 0);
	CFDictionarySetValue(net, CFSTR("SupportedSecurityTypes"), n4);
	CFDictionarySetValue(net, CFSTR("JoinedByUserAt"), dt);
	CFDictionarySetValue(net, CFSTR("AutoJoinDisabled"), kCFBooleanFalse);
	CFDictionarySetValue(top, CFSTR("wifi.network.ssid.Maison"), net);
	CFDictionarySetValue(top, CFSTR("Version"), n4);
	CFDataRef d = CFPropertyListCreateData(NULL, top, kCFPropertyListBinaryFormat_v1_0, 0, NULL);
	CHECK(d);
	FILE *pf = fopen(KN_PLIST, "wb");
	CHECK(pf && fwrite(CFDataGetBytePtr(d), 1, (size_t)CFDataGetLength(d), pf) == (size_t)CFDataGetLength(d));
	fclose(pf);

	/* 2. a test item in the host keychain (best effort: the runner's keychain may refuse) */
	CFMutableDictionaryRef add = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFDataRef pw = CFDataCreate(NULL, (const UInt8 *)"motdepasse-test", 15);
	CFDictionarySetValue(add, kSecClass, kSecClassGenericPassword);
	CFDictionarySetValue(add, kSecAttrService, CFSTR("AirPort"));
	CFDictionarySetValue(add, kSecAttrAccount, CFSTR("Maison"));
	CFDictionarySetValue(add, kSecValueData, pw);
	printf("host keychain add: %d\n", (int)SecItemAdd(add, NULL));

	/* 3. the real reader: spawn, pipe, parse, DIAG lines */
	use_fake = 0;
	t0 = link_ms();
	scan_list("");
	CHECK(nvis == 2 && vis[0].rssi == -40 && vis[0].freq == 2437 && vis[1].sl == 6);
	diag_files();
	kc_start();
	CHECK(kc_state == 1 || kc_state == 2);
	for (int i = 0; i < 4000 && kc_state != 2; i++) {
		kc_poll(link_ms());
		usleep(10000);
	}
	CHECK(kc_state == 2);
	printf("real reader: AirPort status %ld (%s); 'Maison' has a password: %d\n", kc_air_st, st_name(kc_air_st), vis[0].has);

	/* 4. the parser on a synthetic answer */
	for (unsigned i = 0; i < nvis; i++) {
		vis[i].has = 0;
		memset(vis[i].pass, 0, sizeof(vis[i].pass));
	}
	snprintf(kc_buf, sizeof(kc_buf), "K kn ok 1\nk kn 4d6169736f6e u,sec4,keys3\nx kn 56657273696f6e \nK w1 absent 0\n"
		 "A 0 1\na 4d6169736f6e apple\nG 0 5\ng AirPort\nP 4d6169736f6e 0 6d6f7464657061737365 2d74657374\n"
		 "P 566f6973696e -25300\nE\n");
	/* (a space inside the password hex is refused: the line must give "no") */
	kc_len = strlen(kc_buf);
	kc_parse(0);
	CHECK(!vis[0].has && !vis[1].has);
	snprintf(kc_buf, sizeof(kc_buf), "K kn ok 1\nk kn 4d6169736f6e u,sec4,keys3\nA 0 1\na 4d6169736f6e apple\n"
		 "P 4d6169736f6e 0 6d6f7464657061737365 2d2d\nP 4d6169736f6e 0 6d6f74646570617373652d74657374\nP 566f6973696e -25300\nE\n");
	kc_len = strlen(kc_buf);
	kc_parse(0);
	CHECK(vis[0].has && !strcmp(vis[0].pass, "motdepasse-test") && !vis[1].has && vis[1].st == -25300);
	CHECK(kc_air_st == 0);
	for (size_t i = 0; i < sizeof(kc_buf); i++)
		CHECK(kc_buf[i] == 0);			/* the buffer that held the password is wiped */

	/* 5. AUTO */
	use_fake = 1;
	t0 = 1000;
	fake_ms = t0 + AUTO_MS + 1;
	kc_state = 2;
	a_state = A_WAIT;
	auto_poll(fake_ms);
	CHECK(a_state == A_NEXT);
	auto_poll(fake_ms);
	CHECK(n_joins == 1 && !strcmp(j_ssid, "Maison") && !strcmp(j_pass, "motdepasse-test") && a_state == A_JOINING);
	st_result = ETIMEDOUT;
	fake_ms += 100;
	auto_poll(fake_ms);
	CHECK(a_state == A_NEXT);
	fake_ms += 4000;
	auto_poll(fake_ms);
	CHECK(n_joins == 1);				/* 5 s between tries */
	fake_ms += 1001;
	auto_poll(fake_ms);
	CHECK(n_joins == 2);
	st_result = 0;
	st_joined = 1;
	fake_ms += 3000;
	auto_poll(fake_ms);
	CHECK(a_state == A_UP && n_known == 1);
	CHECK(strlen(vis[0].pass) == 64 && !strncmp(vis[0].pass, "abab", 4));	/* the PMK, the passphrase gone */

	/* 6. DHCP of wland's own */
	fake_ms += 1;
	dhcp_poll(fake_ms);				/* the link is seen up */
	fake_ms += DHCP_AFTER_MS - 1000;
	dhcp_poll(fake_ms);
	CHECK(dh.state == 0 && ntx == 0);
	fake_ms += 1001;
	dhcp_poll(fake_ms);
	CHECK(dh.state == 1 && ntx == 1 && txl == 14 + 20 + 8 + 300);
	CHECK(txf[12] == 8 && txf[13] == 0 && txf[14 + 9] == 17 && txf[35] == 68 && txf[37] == 67 && txf[42] == 1 &&
	      txf[282] == 53 && txf[284] == 1 && !memcmp(txf + 6, radio_mac, 6) && txf[0] == 0xff);
	CHECK(csum16(txf + 14, 20) == 0);		/* a valid IPv4 header checksum */
	uint8_t f[400];
	uint32_t fl = reply(f, 2);
	autojoin_rx(f, fl);
	CHECK(dh.state == 2 && ntx == 2 && txf[284] == 3 && txf[294] == 50 && txf[296] == 192 && txf[299] == 50 && txf[300] == 54);
	fl = reply(f, 5);
	autojoin_rx(f, fl);
	CHECK(dh.state == 3 && dh.lease == 86400 && dh.router == htonl(0xc0a80101) && dh.mask == htonl(0xffffff00));
	fl = reply(f, 5);
	f[42 + 4] ^= 1;					/* another xid: ignored */
	autojoin_rx(f, fl);
	CHECK(dh.state == 3);

	/* 7. link lost: rejoin with the PMK */
	st_joined = 0;
	st_result = ENOTCONN;
	fake_ms += 10;
	auto_poll(fake_ms);
	dhcp_poll(fake_ms);
	CHECK(a_state == A_NEXT && dh.state == 0);
	fake_ms += 3001;
	auto_poll(fake_ms);
	CHECK(n_joins == 3 && strlen(j_pass) == 64);

	/* 8. wifid asks for a network: wland stands down and forgets */
	bridge_n_join++;
	auto_poll(fake_ms + 1);
	CHECK(a_state == A_DONE && vis[0].pass[0] == 0);

	unlink(KN_PLIST);
	printf("AUTOJOIN_TEST_OK\n");
	return 0;
}
