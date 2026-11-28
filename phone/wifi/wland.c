/*
 * wland: WLAN bring-up for the Pixel 4 from userland (/dev/pmem), the way
 * the GPU was brought up: the modem DSP hosts the WLAN firmware (icnss /
 * WCN3990 family), so: power votes, PAS-boot the modem, SMP2P, then GLINK +
 * QRTR + QMI to the WLFW service, then the WLAN copy engines for WMI.
 *
 *   wland smem              SMEM partitions and the items we care about
 *   wland smp2p             modem SMP2P state (in: 435, out: 428)
 *   wland vote RES LVL      RPMh ARC level vote (index) for RES (e.g. mss.lvl)
 *   wland levels RES        cmd-db levels of an ARC resource
 *   wland bcm RES X [Y]     RPMh BCM (bus bandwidth) vote, e.g. MC0 (DDR) / SH0 (memory NoC); 0x3fff = top
 *   wland smp2p-init        our outbound SMP2P item + doorbell; shows the modem's entries
 *   wland qmp MSG           message to the AOP over QMP (opens the link if needed)
 *   wland shutdown          PAS shutdown of the modem
 *   wland boot              power votes + PAS boot of the modem + wait for ready
 *   wland smmu              the WLAN DMA stream through a translation-off SMMU bank (radio.c)
 *   wland up [SECS]         all of it from a fresh boot, then the radio: copy engines, WMI, passive scans
 *   wland auto              the boot job (launchd org.iosonpixel.wland): `up 0` once per phone boot, log in
 *                           /var/local/wland.log (last boot's: .prev); off with /var/local/wland.off or sweetwifi=0
 *   wland kc SSIDHEX...     (autojoin.c, started by wland itself) what wifid's plists and the keychain hold, to a pipe
 * While joined, SIGUSR1 drops the link (tests the rejoin).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/resource.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <time.h>
#include <stdint.h>
#include <pthread.h>
#include "pmem.h"
#include "autojoin.h"
#include "smem.h"
#include "glink.h"
#include "link.h"
#include "rmtfs.h"
#include "pdmapper.h"
#include "servreg.h"
#include "tftp.h"
#include "wlfw.h"
#include "radio.h"
#include "ipnet.h"
#include "bridge.h"
#include "qrtr_mux.h"
#include "board.h"
#include "gnss.h"
#include "heure.h"

/* cmd-db aux levels (as in the GPU's arc votes) */
/* Every cmd-db entry: name, RPMh slave (3 ARC, 4 VRM, 5 BCM), address. */
static void cmddb_list(void)
{
	uint64_t db = rd32(0x0c3f000cull);
	if (rd32(db + 4) != 0x0c0330db)
		return;
	uint64_t data = db + 4 + 4 + 8 * 16 + 4 + 4;
	for (uint32_t r = 0; r < 8; r++) {
		uint64_t rh = db + 8 + 16 * r;
		uint32_t w0 = rd32(rh), w1 = rd32(rh + 4);
		uint32_t hoff = w0 >> 16, cnt = w1 >> 16;
		for (uint32_t e = 0; e < cnt; e++) {
			uint64_t ent = data + hoff + 24 * e;
			char name[9];
			for (uint32_t i = 0; i < 8; i++)
				name[i] = (char)(rd32(ent + (i & ~3u)) >> (8 * (i & 3)));
			name[8] = 0;
			printf("%-8s slave %u addr %05x\n", name, w0 & 0xffff, rd32(ent + 16));
		}
	}
}

static int cmddb_aux(const char *id, uint64_t *aux, uint32_t *len)
{
	uint64_t db = rd32(0x0c3f000cull);
	if (rd32(db + 4) != 0x0c0330db)
		return -1;
	uint64_t data = db + 4 + 4 + 8 * 16 + 4 + 4;
	for (uint32_t r = 0; r < 8; r++) {
		uint64_t rh = db + 8 + 16 * r;
		uint32_t w0 = rd32(rh), w1 = rd32(rh + 4);
		uint32_t hoff = w0 >> 16, doff = w1 & 0xffff, cnt = w1 >> 16;
		for (uint32_t e = 0; e < cnt; e++) {
			uint64_t ent = data + hoff + 24 * e;
			char name[9];
			for (uint32_t i = 0; i < 8; i++)
				name[i] = (char)(rd32(ent + (i & ~3u)) >> (8 * (i & 3)));
			name[8] = 0;
			if (strncmp(name, id, 8))
				continue;
			uint32_t w5 = rd32(ent + 20);
			*len = w5 & 0xffff;
			*aux = data + doff + (w5 >> 16);
			return 0;
		}
	}
	return -1;
}

static uint32_t aux16(uint64_t aux, uint32_t i)
{
	return (rd32(aux + 2 * (i & ~1u)) >> (16 * (i & 1))) & 0xffff;
}

static int levels(const char *res, int print)
{
	uint64_t aux;
	uint32_t len;
	if (cmddb_aux(res, &aux, &len)) {
		fprintf(stderr, "%s: not in cmd-db\n", res);
		return -1;
	}
	if (print) {
		printf("%s:", res);
		for (uint32_t i = 0; i < len / 2; i++)
			printf(" [%u]=%u", i, aux16(aux, i));
		printf("\n");
	}
	return (int)(len / 2);
}

static void wland_console(const char *msg);

/*
 * gps2 / perf4 section 5: the first RPMh commands (ldoa9, then ldoc1/2/10, cx.lvl, mss.lvl) can time out in the
 * kernel (TCS done=0 although every command says "completed": the completion IRQ was missed), -> 60 (ETIMEDOUT).
 * wland used to stop there without a word. Now: 3 tries (100 ms, then 500 ms apart), a console line for every
 * failure, and the bring-up goes on after the last one (the commands reached the RPMh; without them there is no
 * Wi-Fi at all anyway). Kernel 0062/0102: after a timeout the RPMh slot is quarantined for the boot ("refusing
 * further access"), so the later tries come back -> 5 (EIO) at once: the line says it, the fix is in the kernel.
 */
static const char *rpmh_why(int rc)
{
	return rc == 60 ? "ETIMEDOUT: the RPMh completion IRQ was missed" :
	       rc == 5 ? "EIO: the kernel refuses RPMh after an earlier timeout (slot quarantined for this boot)" :
	       rc == 16 ? "EBUSY: no free RPMh TCS" : rc == 22 ? "EINVAL: not in cmd-db" : "error";
}

static int rpmh_retry(const char *res, unsigned n, uint32_t *off, uint32_t *val, const char *what)
{
	int rc = -1;
	for (int t = 1; t <= 3; t++) {
		rc = pm_rpmh(res, n, off, val);
		if (!rc) {
			if (t > 1) {
				char m[160];
				snprintf(m, sizeof(m), "wland: RPMh %s (%s) -> 0 at try %d of 3\n", res, what, t);
				wland_console(m);
				printf("%s", m);
			}
			return 0;
		}
		char m[240];
		snprintf(m, sizeof(m), "wland: RPMh %s (%s) -> %d (%s), try %d of 3%s\n", res, what, rc, rpmh_why(rc), t,
			 t < 3 ? (t == 1 ? ": again in 100 ms" : ": again in 500 ms") : "");
		wland_console(m);
		printf("%s", m);
		if (t < 3)
			usleep(t == 1 ? 100000 : 500000);
	}
	return rc;
}

static int vote(const char *res, uint32_t level_index)
{
	uint32_t off[1] = { 0 }, val[1] = { level_index };
	int rc = rpmh_retry(res, 1, off, val, "level vote");
	printf("vote %s level index %u -> %d\n", res, level_index, rc);
	if (rc) {
		char m[200];
		snprintf(m, sizeof(m), "wland: RPMh %s level %u NOT confirmed after 3 tries (-> %d): going on anyway\n", res,
			 level_index, rc);
		wland_console(m);
		printf("%s", m);
	}
	return 0;
}

/*
 * The WLAN supplies (icnss in the stock DT: vdd-cx-mx, vdd-1.8-xo, vdd-1.3-rfa, vdd-3.3-ch0), RPMh VRM
 * votes as Linux qcom-rpmh-regulator: voltage (mV) at 0, enable at 4, mode at 8 (PMIC5 LDO HPM = 7).
 * Without them the WLAN firmware takes an exception once calibration starts (after the cal report).
 */
static int qmp_send(const char *msg);

static int wlan_power(void)
{
#ifdef WLAND_BOARD_DAVINCI
	/*
	 * davinci-miui.dts qcom,icnss@18800000: vdd-cx-mx = pm6150 L9 (ldoa9, 624..760 mV, qcom,vdd-cx-mx-config
	 * 640000 uV), vdd-1.8-xo = pm6150l L1 (ldoc1), vdd-1.3-rfa = pm6150l L2 (ldoc2), vdd-3.3-ch0 = pm6150l L10
	 * (ldoc10, 3200..3311 mV in the DT: 3304 mV, the 8 mV step just under the DT max, not icnss's 3312);
	 * 1800 / 1304 mV = icnss defaults, inside their ranges.
	 */
	static const struct { const char *res; uint32_t mv; } ldo[] = {
		{ "ldoa9", 640 }, { "ldoc1", 1800 }, { "ldoc2", 1304 }, { "ldoc10", 3304 },
	};
#else
	static const struct { const char *res; uint32_t mv; } ldo[] = {
		{ "ldoa1", 752 }, { "ldoa7", 1800 }, { "ldoc2", 1304 }, { "ldoc11", 3104 },
	};
#endif
	for (unsigned i = 0; i < sizeof(ldo) / sizeof(ldo[0]); i++) {
		uint32_t off[3] = { 0, 8, 4 }, val[3] = { ldo[i].mv, 7, 1 };
		int rc = rpmh_retry(ldo[i].res, 3, off, val, "WLAN/modem supply");
		printf("wlan power: %s %u mV on -> %d\n", ldo[i].res, ldo[i].mv, rc);
		if (rc) {
			/* was: return -1, silently (no Wi-Fi for the whole boot) */
			char m[200];
			snprintf(m, sizeof(m), "wland: WIFI POWER: %s %u mV NOT confirmed after 3 tries (-> %d): going on anyway\n",
				 ldo[i].res, ldo[i].mv, rc);
			wland_console(m);
			printf("%s", m);
		}
	}
#ifdef WLAND_BOARD_DAVINCI
	/*
	 * davinci: neither icnss nor the bt_wcn3990 node names an RPMh RF clock (the stock ROM never votes one for
	 * the WCN3990). WLAND_RFCLK=rfclka2 (or another cmd-db name) votes it anyway, for a test; not fatal.
	 */
	const char *rfclk = getenv("WLAND_RFCLK");
	if (rfclk && *rfclk) {
		uint32_t off[1] = { 4 }, val[1] = { 1 };
		printf("wlan power: %s on -> %d\n", rfclk, pm_rpmh(rfclk, 1, off, val));
	}
#else
	/* the WCN399x reference clock (mainline: clocks = <&rpmhcc RPMH_RF_CLK2>, "cxo_ref_clk_pin"): VRM enable */
	uint32_t off[1] = { 4 }, val[1] = { 1 };
	int rc = pm_rpmh("rfclka2", 1, off, val);
	printf("wlan power: rfclka2 on -> %d\n", rc);
	if (rc)
		return -1;
#endif
	/* mainline sm8150 wifi: clocks "cxo_ref_clk_pin", "qdss" = <&aoss_qmp>: the QDSS clock is an AOSS message */
	return qmp_send("{class: clock, res: qdss, val: 1}") ? -1 : 0;
}

/* SMP2P item: magic "$SMP", version/features, local/remote pid, total/valid entries, flags, entries[16+4] */
static void smp2p_show(const char *what, unsigned item)
{
	uint64_t pa;
	uint32_t sz;
	if (smem_get(SMEM_HOST_MODEM, item, &pa, &sz)) {
		printf("smp2p %s (item %u): absent\n", what, item);
		return;
	}
	uint32_t w1 = rd32(pa + 4), pids = rd32(pa + 8), counts = rd32(pa + 12);
	printf("smp2p %s (item %u) at %llx: magic %08x ver %u feat %x pids %u->%u entries %u/%u flags %x\n", what, item,
	       (unsigned long long)pa, rd32(pa), w1 & 0xff, w1 >> 8, pids & 0xffff, pids >> 16, counts >> 16,
	       counts & 0xffff, rd32(pa + 16));
	for (uint32_t i = 0; i < (counts >> 16) && i < 16; i++) {
		uint64_t e = pa + 20 + 20ull * i;
		char name[17];
		for (int k = 0; k < 16; k++)
			name[k] = (char)(rd32(e + (k & ~3)) >> (8 * (k & 3)));
		name[16] = 0;
		printf("  entry %u: %-16s value %08x\n", i, name, rd32(e + 16));
	}
}

/* ---- SMP2P outbound (Linux qcom_smp2p_alloc_outbound_item) and the APCS doorbell ---- */

#define APCS_IPC	0x17c0000cull	/* apss_shared + 12: write BIT(n) */
#define IPC_MODEM_SMP2P	14
#define IPC_MODEM_GLINK	12
#define SMP2P_OUT	428
#define SMP2P_IN	435

static void kick(unsigned bit)
{
	wr32(APCS_IPC, 1u << bit);
}

static void wr_name(uint64_t pa, const char *name)
{
	char n[16] = { 0 };
	strncpy(n, name, sizeof(n));
	for (int i = 0; i < 16; i += 4) {
		uint32_t w;
		memcpy(&w, n + i, 4);
		wr32(pa + i, w);
	}
}

static uint64_t smp2p_out_pa;

/* Our outbound item (Linux allocates it at probe, before the modem boots: the modem needs it). */
static int smp2p_create(void)
{
	uint64_t pa;
	if (smem_alloc(SMEM_HOST_MODEM, SMP2P_OUT, 20 + 16 * 20, &pa)) {
		fprintf(stderr, "smp2p: cannot allocate item %u\n", SMP2P_OUT);
		return -1;
	}
	if (rd32(pa) != 0x504d5324) {
		wr32(pa + 8, 0 | (1u << 16));		/* local pid 0, remote pid 1 */
		wr32(pa + 12, 16 | (1u << 16));		/* total 16 entries, 1 valid */
		wr32(pa + 16, 0);			/* flags */
		wr_name(pa + 20, "master-kernel");
		wr32(pa + 36, 0);
		wr32(pa + 0, 0x504d5324);		/* "$SMP" */
		__asm__ volatile("dsb sy" ::: "memory");
		wr32(pa + 4, 1 | (1u << 8));		/* version 1 last, features: SSR ack */
	}
	smp2p_out_pa = pa;
	kick(IPC_MODEM_SMP2P);
	return 0;
}

/* Address of the value of the modem's inbound entry NAME (0 = found). */
static int smp2p_in_entry(const char *name, uint64_t *va)
{
	uint64_t pa;
	uint32_t sz;
	if (smem_get(SMEM_HOST_MODEM, SMP2P_IN, &pa, &sz))
		return -1;
	uint32_t n = rd32(pa + 12) >> 16;
	for (uint32_t i = 0; i < n && i < 16; i++) {
		uint64_t e = pa + 20 + 20ull * i;
		char nm[17];
		for (int k = 0; k < 16; k++)
			nm[k] = (char)(rd32(e + (k & ~3)) >> (8 * (k & 3)));
		nm[16] = 0;
		if (!strcmp(nm, name)) {
			*va = e + 16;
			return 0;
		}
	}
	return -1;
}

static int smp2p_in_value(const char *name, uint32_t *v)
{
	uint64_t va;
	if (smp2p_in_entry(name, &va))
		return -1;
	*v = rd32(va);
	return 0;
}

/*
 * Keep the SMP2P side going: SSR ack (Linux qcom_smp2p_do_ssr_ack: after a
 * restart the modem flips RESTART_DONE, flags bit 0, and waits for the same
 * in our RESTART_ACK, bit 1), and report changes of the modem's state bits
 * (slave-kernel: 0 err-fatal, 1 ready, 2 handover, 3 stop-ack).
 */
static uint32_t modem_state = 0xffffffff;
static uint64_t smp2p_in_pa, slave_kernel_pa;
static int modem_proxy_votes_held;
static uint32_t cx_svs_idx = 2;

static void release_modem_proxy_votes(void)
{
	if (!modem_proxy_votes_held)
		return;
	modem_proxy_votes_held = 0;
	vote("mss.lvl", 0);
	vote("cx.lvl", cx_svs_idx);
	printf("[%6llu] boot: smp2p handover -> released modem proxy votes (mss->0, cx->svs[%u])\n",
	       (unsigned long long)link_ms(), cx_svs_idx);
}

static void smp2p_service(void)
{
	uint32_t sz, v;
	if (!smp2p_out_pa && smem_get(SMEM_HOST_MODEM, SMP2P_OUT, &smp2p_out_pa, &sz))
		return;
	if (!smp2p_in_pa && smem_get(SMEM_HOST_MODEM, SMP2P_IN, &smp2p_in_pa, &sz))
		return;
	if (smp2p_in_pa) {
		uint32_t want = (rd32(smp2p_in_pa + 16) & 1) ? 2 : 0;
		if ((rd32(smp2p_out_pa + 16) & 2) != want) {
			wr32(smp2p_out_pa + 16, (rd32(smp2p_out_pa + 16) & ~2u) | want);
			kick(IPC_MODEM_SMP2P);
			printf("smp2p: restart %s\n", want ? "acked" : "ack cleared");
		}
	}
	if (!slave_kernel_pa)
		(void)smp2p_in_entry("slave-kernel", &slave_kernel_pa);
	if (slave_kernel_pa) {
		v = rd32(slave_kernel_pa);
		if (v != modem_state) {
			printf("[%6llu] smp2p: modem state %x%s%s%s%s\n", (unsigned long long)link_ms(), v, v & 1 ? " ERR-FATAL" : "", v & 2 ? " ready" : "",
			       v & 4 ? " handover" : "", v & 8 ? " stop-ack" : "");
			modem_state = v;
		}
		if ((v & 4) && !(v & 1))
			release_modem_proxy_votes();
	}
}

static int smp2p_init(void)
{
	if (smp2p_create())
		return -1;
	printf("smp2p: outbound item %u at %llx ready, modem kicked\n", SMP2P_OUT, (unsigned long long)smp2p_out_pa);
	for (int t = 0; t < 50; t++) {
		smp2p_service();
		usleep(100000);
	}
	smp2p_show("in", SMP2P_IN);
	return 0;
}

/* ---- AOSS QMP (Linux qcom_aoss.c): messages to the always-on processor ---- */

#define QMP_RAM		0x0c300000ull
#define IPC_AOSS	0
#define QMP_UP		0x0000ffffu

static int wait_eq(uint64_t pa, uint32_t want, int ms)
{
	for (int i = 0; i < ms; i++) {
		if (rd32(pa) == want)
			return 0;
		usleep(1000);
	}
	return -1;
}

static int qmp_open(void)
{
	if (rd32(QMP_RAM) != 0x4d41494c || rd32(QMP_RAM + 4) != 1) {
		fprintf(stderr, "qmp: magic %08x version %u\n", rd32(QMP_RAM), rd32(QMP_RAM + 4));
		return -1;
	}
	if (rd32(QMP_RAM + 0x24) == QMP_UP && rd32(QMP_RAM + 0x2c) == QMP_UP && rd32(QMP_RAM + 0x30) == QMP_UP)
		return 0;	/* already open */
	wr32(QMP_RAM + 0x10, rd32(QMP_RAM + 0x0c));	/* ack ucore link state */
	wr32(QMP_RAM + 0x24, QMP_UP);			/* mcore link up */
	kick(IPC_AOSS);
	if (wait_eq(QMP_RAM + 0x28, QMP_UP, 1000)) {
		fprintf(stderr, "qmp: link not acked\n");
		return -1;
	}
	wr32(QMP_RAM + 0x2c, QMP_UP);			/* mcore channel up */
	kick(IPC_AOSS);
	if (wait_eq(QMP_RAM + 0x14, QMP_UP, 1000)) {
		fprintf(stderr, "qmp: ucore channel not up\n");
		return -1;
	}
	wr32(QMP_RAM + 0x18, QMP_UP);			/* ack ucore channel */
	kick(IPC_AOSS);
	if (wait_eq(QMP_RAM + 0x30, QMP_UP, 1000)) {
		fprintf(stderr, "qmp: mcore channel not acked\n");
		return -1;
	}
	return 0;
}

static int qmp_send(const char *msg)
{
	if (qmp_open())
		return -1;
	uint32_t off = rd32(QMP_RAM + 0x38), buf[16] = { 0 };
	strncpy((char *)buf, msg, sizeof(buf) - 1);
	for (int i = 0; i < 16; i++)
		wr32(QMP_RAM + off + 4 + 4 * i, buf[i]);
	wr32(QMP_RAM + off, sizeof(buf));
	(void)rd32(QMP_RAM + off);
	kick(IPC_AOSS);
	int rc = wait_eq(QMP_RAM + off, 0, 1000);
	printf("qmp: \"%s\" -> %s\n", msg, rc ? "TIMEOUT" : "acked");
	return rc;
}

/* ---- board guard (board.h): never drive one board's rails, carve-outs and SMMU with the other one's values ---- */

static int board_check(void)
{
	uint64_t pa;
	uint32_t sz;
	if (getenv("WLAND_ANY_SOC"))
		return 0;
	if (smem_get(SMEM_HOST_GLOBAL, 137, &pa, &sz) || sz < 8) {
		printf("board: %s build, socinfo (SMEM 137) not found: going on\n", BOARD_NAME);
		return 0;
	}
	uint32_t id = rd32(pa + 4);
	if (!BOARD_SOCID_OK(id)) {
		printf("board: %s build on SoC id %u: REFUSED (wrong wland for this phone; WLAND_ANY_SOC=1 overrides)\n",
		       BOARD_NAME, id);
		return -1;
	}
	printf("board: %s build, SoC id %u\n", BOARD_NAME, id);
	return 0;
}

/* ---- modem boot: TrustZone PAS (Linux qcom_q6v5_pas + qcom_mdt_loader) ---- */

#define PAS_MODEM	4
#ifdef WLAND_BOARD_DAVINCI
#define MPSS_PA		0x8b000000ull	/* davinci modem_region@8b000000 (davinci-miui.dts reserved-memory) */
#define MPSS_SIZE	0x08400000ull	/* 0x8b000000..0x93400000 (132 MiB); modem.mdt V12.1.4.0 loads 0x8b000000..0x92e00000 */
#else
#define MPSS_PA		0x8dc00000ull	/* RMX1931 modem_region */
#define MPSS_SIZE	0x0a000000ull	/* 0x8dc00000..0x97c00000 (160 MiB) */
#endif
#define FW_DIR		"/var/local/fw/modem"
#define SCM_PIL(cmd)	(0x42000000ull | (2u << 8) | (cmd))

static int64_t scm(uint32_t cmd, uint64_t arginfo, uint64_t a, uint64_t b, uint64_t c, uint64_t *r1)
{
	uint64_t x[8] = { SCM_PIL(cmd), arginfo, a, b, c, 0, 0, 0 };
	pm_smc(x);
	if (r1)
		*r1 = x[1];
	return (int64_t)x[0];
}

static uint8_t *slurp(const char *path, size_t *len)
{
	FILE *f = fopen(path, "rb");
	if (!f)
		return NULL;
	fseek(f, 0, SEEK_END);
	*len = (size_t)ftell(f);
	fseek(f, 0, SEEK_SET);
	uint8_t *b = malloc(*len + 1);
	if (b && fread(b, 1, *len, f) != *len) {
		free(b);
		b = NULL;
	}
	fclose(f);
	return b;
}

struct phdr { uint32_t type, offset, vaddr, paddr, filesz, memsz, flags, align; };

static int boot_modem(void)
{
	/* 1. proxy votes as downstream (vdd_cx/vdd_mss >= 385): top levels until SMP2P handover */
	int ncx = levels("cx.lvl", 0), nmss = levels("mss.lvl", 0);
	uint64_t aux;
	uint32_t len, top_cx = 0, top_mss = 0, svs_cx = 2, best_svs_val = 0xffffffffu;
	if (!cmddb_aux("cx.lvl", &aux, &len)) {
		for (uint32_t i = 0; i < len / 2; i++) {
			uint32_t lv = aux16(aux, i);
			if (lv)
				top_cx = i;
			if (lv >= 128 && lv < best_svs_val) {
				best_svs_val = lv;
				svs_cx = i;
			}
		}
	}
	cx_svs_idx = svs_cx;
	if (!cmddb_aux("mss.lvl", &aux, &len))
		for (uint32_t i = 0; i < len / 2; i++)
			if (aux16(aux, i))
				top_mss = i;
	printf("boot: cx %d levels (svs=%u), mss %d levels: voting cx[%u] mss[%u]\n", ncx, cx_svs_idx, nmss, top_cx, top_mss);
	if (vote("cx.lvl", top_cx) || vote("mss.lvl", top_mss))
		return -1;
	modem_proxy_votes_held = 1;

	/* 2. metadata: ELF header + program headers + hash segment */
	size_t mlen;
	uint8_t *mdt = slurp(FW_DIR "/modem.mdt", &mlen);
	if (!mdt) {
		fprintf(stderr, "boot: no %s/modem.mdt\n", FW_DIR);
		return -1;
	}
	uint32_t phoff, phnum = 0;
	memcpy(&phoff, mdt + 0x1c, 4);
	memcpy(&phnum, mdt + 0x2c, 2);
	struct phdr *ph = (struct phdr *)(mdt + phoff);
	int hash = -1;
	for (uint32_t i = 0; i < phnum; i++)
		if (((ph[i].flags >> 24) & 7) == 2)
			hash = (int)i;
	if (hash < 0) {
		fprintf(stderr, "boot: no hash segment\n");
		return -1;
	}
	size_t ehsz = phoff + 32ull * phnum, meta_len = ehsz + ph[hash].filesz;
	uint8_t *meta = calloc(1, meta_len + 4);	/* + 4: low-RAM (device) writes go by 32-bit words */
	memcpy(meta, mdt, ehsz);
	if (ph[hash].offset + ph[hash].filesz <= mlen) {
		memcpy(meta + ehsz, mdt + ph[hash].offset, ph[hash].filesz);
	} else {
		char path[128];
		size_t hl;
		snprintf(path, sizeof(path), FW_DIR "/modem.b%02d", hash);
		uint8_t *h = slurp(path, &hl);
		if (!h || hl < ph[hash].filesz) {
			fprintf(stderr, "boot: hash segment %s missing\n", path);
			return -1;
		}
		memcpy(meta + ehsz, h, ph[hash].filesz);
		free(h);
	}
#ifdef WLAND_BOARD_DAVINCI
	/* below 4 GiB as Android's scm DMA buffer (board.h); WLAND_META_XNU=1: XNU memory (above 4 GiB) */
	uint64_t meta_pa = 0;
	if (getenv("WLAND_META_XNU"))
		meta_pa = pm_alloc(meta_len, 0x1000);
	else if (meta_len <= BOARD_META_MAX)
		meta_pa = BOARD_META_PA;
	if (!meta_pa)
		return -1;
	pm_wr(meta_pa, meta, (meta_len + 3) & ~(size_t)3);
#else
	uint64_t meta_pa = pm_alloc(meta_len, 0x1000);
	if (!meta_pa)
		return -1;
	pm_wr(meta_pa, meta, meta_len);
#endif
	uint64_t r1 = 0;
	int64_t rc = scm(1, 2 | (2u << 6), PAS_MODEM, meta_pa, 0, &r1);
	printf("boot: init image (%zu bytes metadata at %llx) -> %lld/%llx\n", meta_len, (unsigned long long)meta_pa,
	       (long long)rc, (unsigned long long)r1);
	if (rc || r1)
		return -1;

	/* 3. memory setup for the relocatable image, then the segments at their addresses */
	rc = scm(2, 3, PAS_MODEM, MPSS_PA, MPSS_SIZE, &r1);
	printf("boot: mem setup %llx+%llx -> %lld/%llx\n", MPSS_PA, MPSS_SIZE, (long long)rc, (unsigned long long)r1);
	if (rc || r1)
		return -1;
	uint64_t total = 0;
	static uint8_t zeros[0x10000];
	for (uint32_t i = 0; i < phnum; i++) {
		if (ph[i].type != 1 || (int)i == hash || !ph[i].memsz)
			continue;
		uint64_t pa = ph[i].paddr;
		if (pa < MPSS_PA || pa + ph[i].memsz > MPSS_PA + MPSS_SIZE) {
			fprintf(stderr, "boot: segment %u at %llx outside the region\n", i, (unsigned long long)pa);
			return -1;
		}
		if (ph[i].filesz) {
			char path[128];
			size_t sl;
			snprintf(path, sizeof(path), FW_DIR "/modem.b%02u", i);
			uint8_t *seg = slurp(path, &sl);
			if (!seg || sl < ph[i].filesz) {
				fprintf(stderr, "boot: %s missing or short\n", path);
				return -1;
			}
			pm_wr(pa, seg, (ph[i].filesz + 3) & ~3u);
			free(seg);
			total += ph[i].filesz;
		}
		for (uint64_t o = (ph[i].filesz + 3) & ~3ull; o < ph[i].memsz; o += sizeof(zeros)) {
			uint64_t n = ph[i].memsz - o < sizeof(zeros) ? ph[i].memsz - o : sizeof(zeros);
			pm_wr(pa + o, zeros, (n + 3) & ~3ull);
		}
	}
	printf("boot: %llu bytes of segments loaded\n", (unsigned long long)total);

	/* 4. tell the AOP (Linux q6v5_prepare: before the Q6 runs), then authenticate and release reset */
	qmp_send("{class: image, res: load_state, name: modem, val: on}");
	/* a restart keeps the last run's state bits until the modem rewrites them: forget them */
	uint64_t ve;
	if (smp2p_in_entry("slave-kernel", &ve) == 0)
		wr32(ve, 0);
	modem_state = 0xffffffff;
	smp2p_in_pa = 0;
	slave_kernel_pa = 0;
	rc = scm(5, 1, PAS_MODEM, 0, 0, &r1);
	printf("boot: auth and reset -> %lld/%llx\n", (long long)rc, (unsigned long long)r1);
	if (rc || r1)
		return -1;

	/* 5. wait for SMP2P in: "ready" (bit 1) from the modem */
	for (int t = 0; t < 300; t++) {
		uint32_t v;
		smp2p_service();
		/* after a crash the old entry still says ready + fatal until the modem rewrites it */
		if (smp2p_in_value("slave-kernel", &v) == 0 && (v & 2) && !(v & 1)) {
			printf("boot: modem ready after %d00 ms\n", t);
			for (int h = 0; h < 5 && modem_proxy_votes_held; h++) {
				smp2p_service();
				if (!modem_proxy_votes_held)
					break;
				usleep(20000);
			}
			return 0;
		}
		usleep(100000);
	}
	printf("boot: no ready from the modem in 30 s\n");
	smp2p_show("in", 435);
	return -1;
}

static void net_cb(const struct qrtr_hdr *h, const uint8_t *d, uint32_t n)
{
	uint32_t w[5] = { 0 };
	memcpy(w, d, n < sizeof(w) ? n : sizeof(w));
	if (h->type == QRTR_TYPE_DATA) {
		if (h->confirm_rx)
			qrtr_resume_tx(h);
		if (h->dst_port == RMTFS_PORT) {
			rmtfs_handle(h, d, n);
			return;
		}
		if (h->dst_port == WLFW_PORT) {
			wlfw_handle(h, d, n);
			return;
		}
		if (h->dst_port == SERVREG_PORT) {
			servreg_handle(h, d, n);
			return;
		}
		if (h->dst_port == PDMAPPER_PORT) {
			pdmapper_handle(h, d, n);
			return;
		}
		if (h->dst_port == GNSS_PORT) {
			gnss_handle(h, d, n);	/* gps1: the modem's GNSS engine (QMI LOC) */
			return;
		}
		if (h->dst_port == TFTP_PORT || (h->dst_port >= TFTP_XFER_PORT0 && h->dst_port < TFTP_XFER_PORT0 + TFTP_XFERS)) {
			tftp_handle(h, d, n);
			return;
		}
		if (h->dst_port >= QRTR_MUX_PORT_BASE && h->dst_port < QRTR_MUX_PORT_BASE + QRTR_MUX_MAX_CLIENTS) {
			(void)qrtr_mux_deliver_data(h->dst_port, h->src_node, h->src_port, d, n);
			return;
		}
		printf("qrtr: < DATA %u:%x -> %u:%x, %u bytes\n", h->src_node, h->src_port, h->dst_node, h->dst_port, n);
		return;
	}
	printf("[%6llu] qrtr: < ctrl type %u (cmd %u) from %u:%x: %x %x %x %x\n", (unsigned long long)link_ms(), h->type, w[0], h->src_node, h->src_port,
	       w[1], w[2], w[3], w[4]);
	if (w[0] == QRTR_TYPE_HELLO) {
		uint32_t hello[5] = { QRTR_TYPE_HELLO };	/* struct qrtr_ctrl_pkt: always 20 bytes */
		qrtr_send(QRTR_TYPE_HELLO, QRTR_PORT_CTRL, h->src_node, QRTR_PORT_CTRL, hello, sizeof(hello));
	} else if (w[0] == QRTR_TYPE_NEW_SERVER) {
		printf("qrtr:   server service %#x instance %#x at %u:%x\n", w[1], w[2], w[3], w[4]);
		qrtr_mux_on_ctrl(w[0], w[1], w[2], w[3], w[4]);
		gnss_on_server(w[0], w[1], w[2], w[3], w[4]);
		if (w[1] == SERVREG_SERVICE)
			servreg_new_server(w[2], w[3], w[4]);
		if (w[1] == WLFW_SERVICE) {
			servreg_on_wlfw_up();
			wlfw_new_server(w[3], w[4]);
		}
	} else if (w[0] == QRTR_TYPE_DEL_SERVER) {
		qrtr_mux_on_ctrl(w[0], w[1], w[2], w[3], w[4]);
		gnss_on_server(w[0], w[1], w[2], w[3], w[4]);
		if (w[1] == SERVREG_SERVICE)
			servreg_del_server(w[3], w[4]);
	}
}

/* the network to join: "ssid=NAME" and "psk=PASSPHRASE" lines (on the phone only, never in a repo) */
#define WLAN_CONF	"/var/local/wlan.conf"
static char conf_ssid[33], conf_psk[65];
static int conf_known;		/* v9: 1 = conf_* is the network iOS joined before (bridge.c), not wlan.conf; 2 = joining */
#define KNOWN_WAIT_MS	60000	/* wifid's own join first: wland's only if none 60 s after the first scan */

int wland_conf_active(void)
{
	return conf_ssid[0] != 0;
}

static void read_conf(void)
{
	char line[128];
	FILE *f = fopen(WLAN_CONF, "r");
	if (!f) {
		if (known_load(conf_ssid, conf_psk)) {
			conf_known = 1;
			printf("net: remembered network '%s' (PMK): wland joins it if wifid asks for no network %u s after the "
			       "first scan\n", conf_ssid, KNOWN_WAIT_MS / 1000);
		}
		return;
	}
	while (fgets(line, sizeof(line), f)) {
		line[strcspn(line, "\r\n")] = 0;
		if (!strncmp(line, "ssid=", 5))
			snprintf(conf_ssid, sizeof(conf_ssid), "%s", line + 5);
		else if (!strncmp(line, "psk=", 4))
			snprintf(conf_psk, sizeof(conf_psk), "%s", line + 4);
	}
	fclose(f);
	printf("net: will join '%s' (%s)\n", conf_ssid, conf_psk[0] ? "WPA2-PSK" : "open");
}

/*
 * Join after the first scan and stay joined: a failed try again after 5 s (4 times), then every 30 s with a
 * fresh scan first; a lost link (deauth, kickout, beacon miss) joins again after 3 s.
 */
static void join_poll(void)
{
	static int asked, joined, fails;
	static uint64_t next;
	if (!conf_ssid[0] || !radio_scans())
		return;
	if (conf_known ? bridge_wifid_join || bridge_left : bridge_joins)
		return;				/* (wifid has taken over: bridge.c) */
	uint64_t now = link_ms();
	if (conf_known == 1) {
		static uint64_t first_scan;
		if (!first_scan)
			first_scan = now;
		if (now - first_scan < KNOWN_WAIT_MS)
			return;
		conf_known = 2;
		printf("[%6llu] WIFI no join from wifid %u s after the first scan: wland joins '%s' itself (the network iOS "
		       "joined before, PMK kept on the phone)\n", (unsigned long long)now, KNOWN_WAIT_MS / 1000, conf_ssid);
	}
	int r = radio_join_result();
	if (asked) {
		if (r == -1)
			return;				/* running */
		asked = 0;
		if (r == 0) {
			joined = 1;
			fails = 0;
			return;
		}
		fails++;
		next = now + (fails < 4 ? 5000 : 30000);
		if (fails >= 4)
			radio_rescan(25000);
		printf("[%6llu] net: join failed (%s), try %d, next in %llu s\n", (unsigned long long)now, strerror(r), fails,
		       (unsigned long long)(next - now) / 1000);
		return;
	}
	if (joined) {
		if (r != ENOTCONN)
			return;
		joined = 0;
		fails = 0;
		next = now + 3000;
		printf("[%6llu] net: link lost, joining again in 3 s\n", (unsigned long long)now);
		return;
	}
	if (next && now < next)
		return;
	r = radio_join(conf_ssid, conf_psk);
	printf("[%6llu] %s join '%s' (try %d) -> %d\n", (unsigned long long)now, conf_known ? "WIFI wland's" : "net:",
	       conf_ssid, fails + 1, r);
	if (r == EINVAL || r == EIO) {
		printf("net: cannot join with this %s; not trying again\n", conf_known ? "remembered network" : "wlan.conf");
		conf_ssid[0] = 0;
		return;
	}
	asked = 1;
}

static volatile sig_atomic_t drop_asked;

static void on_usr1(int sig)
{
	drop_asked = 1;
}

static void net_idle(void)
{
	static uint64_t last_smp2p;
	uint64_t now = link_ms();
	if (drop_asked) {
		drop_asked = 0;
		radio_disconnect();
	}
	if (!last_smp2p || now - last_smp2p >= 25) {
		last_smp2p = now;
		smp2p_service();
	}
	qrtr_mux_poll();
	servreg_poll();
	radio_poll();
	ipnet_poll();
	bridge_poll();
	join_poll();
	autojoin_poll();	/* v10w: DIAG, join from the keychain, DHCP of wland's own */
	heure_poll();		/* heure1: the NTP time (heure.c thread) to gnss.c */
	gnss_poll();		/* gps1: QMI LOC session, "GPS: " lines */
}

static void wland_console(const char *msg)
{
	int cfd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (cfd >= 0) {
		(void)write(cfd, msg, strlen(msg));
		close(cfd);
	}
}

static int net(unsigned secs)
{
	if (getenv("WLAND_VERBOSE"))
		verbose_link = atoi(getenv("WLAND_VERBOSE"));
	link_idle = net_idle;
	link_sleep = qrtr_mux_wait;
	signal(SIGPIPE, SIG_IGN);
	signal(SIGUSR1, on_usr1);
	signal(SIGCHLD, SIG_IGN);	/* netsvc children (ipnet.c) reap themselves */
	if (link_up(net_cb, 5000)) {
		wland_console("wland: GLINK/QRTR link_up failed\n");
		return -1;
	}
	wland_console("wland: modem GLINK/QRTR up\n");
	if (qrtr_mux_open())
		printf("net: no qrtr-mux\n");
	if (rmtfs_init())
		printf("net: no rmtfs\n");
	if (pdmapper_init() || tftp_init())
		printf("net: no pd-mapper/tftp\n");
	servreg_ready();
	read_conf();
	uint64_t end = link_ms() + (uint64_t)secs * 1000, stats = link_ms() + 30000;
	while (!secs || link_ms() < end) {
		link_poll(100);
		if (link_ms() > stats) {
			radio_stats();
			stats = link_ms() + 30000;
		}
		if (!wlfw_pending())
			continue;
		if (wlfw_start()) {
			printf("net: WLFW bring-up failed\n");
			wland_console("wland: WLFW bring-up failed\n");
		} else if (!getenv("WLAND_NO_RADIO")) {
			wland_console("wland: WLFW mission mode up\n");
			delay_ms(100);	/* topaz: only after mission mode; before it a CE access hangs the bus */
			if (radio_start()) {
				printf("net: radio start failed\n");
				wland_console("wland: radio start failed\n");
			} else if (bridge_open() != 0) {
				(void)setpriority(PRIO_PROCESS, 0, 0);
				if (conf_ssid[0] && ipnet_init())
					printf("net: no utun: joining without IP\n");
			}
		} else {
			(void)setpriority(PRIO_PROCESS, 0, 0);
		}
	}
	radio_summary();
	radio_stats();
	return 0;
}

/* everything `up` does, from a fresh boot */
static int up(unsigned secs)
{
	if (board_check())
		return 1;
	if (smmu_wlan_identity())
		printf("up: no WLAN SMMU stream: the radio will not start\n");
	if (wlan_power() || smp2p_create())
		return 1;
	/* Pre-allocate GLINK rings, rmtfs 2 MB buffer + EFS fds, and TFTP dir BEFORE
	 * PAS-booting MPSS so the modem never waits on HFS+/SMC after GLINK comes up. */
	if (glink_prepare() || rmtfs_prepare())
		return 1;
	tftp_prepare();
	if (boot_modem())
		return 1;
	return net(secs) ? 1 : 0;
}

/*
 * The boot job: `up 0` at most once per phone boot (a second modem boot in the same phone boot is untested and
 * MSA/rmtfs hangs wedge a CPU), unless switched off. stdout/stderr go to /var/local/wland.log.
 */
#define WLAND_LOG	"/var/local/wland.log"
#define WLAND_STAMP	"/var/local/wland.boot"
/* libsystem_kernel: jetsam control (root may change its own limits); MEMORYSTATUS_CMD_SET_MEMLIMIT_PROPERTIES */
int memorystatus_control(uint32_t command, int32_t pid, uint32_t flags, void *buffer, size_t size);
struct memlimit_properties { int32_t active; uint32_t active_attr; int32_t inactive; uint32_t inactive_attr; };

/*
 * Boot-arg wlandcons=N (wland auto only): mirror some of wland's log lines on /dev/console, so the phone's screen
 * console shows them when nothing else (USB, SSH) reads /var/local/wland.log. All lines go to the log file as
 * before. The console fd is non-blocking: a slow console drops lines instead of stalling the modem services.
 * - wlandcons=1: only the "WIFI " lines (a join asked, how it ended and where its time went, DHCP, en0's address,
 *   the first DNS and TCP answers) and failures, each failure text (numbers aside) twice at most, 10 a minute at
 *   most: every console line scrolls the whole panel on the CPU, and iOS draws on the same panel.
 * - wlandcons=2: the first 300 lines, then failures and link milestones (bring-up diagnosis).
 * gps1: the "GPS: " lines of gnss.c pass in both modes, with their own budget (12 a minute): they are few
 * (milestones once, then 2 summary lines every 30 s, every 2 min after 10 min) and never carry a precise position.
 */
static int tee_log = -1, tee_cons = -1, cons_mode;

/* a line's text without its digits (stamps, counts, addresses): lines that differ only by numbers are one */
static uint32_t line_key(const char *l)
{
	uint32_t h = 2166136261u;
	for (; *l; l++)
		if (*l < '0' || *l > '9')
			h = (h ^ (uint8_t)*l) * 16777619u;
	return h;
}

static int tee_keep(const char *l, unsigned lines)
{
	static const char *const keys[] = { "fail", "err", "fatal", "REFUSED", "mission", "ready", "join", "link", "DHCP",
					     "] GPS: ", "] HEURE: " };
	static const char *const bad[] = { "fail", "FAIL", "fatal", "REFUSED", "error", "timeout", "TIMEOUT", "wrong", "lost" };
	static uint32_t seen_key[64];
	static uint8_t seen_times[64];
	static unsigned seen_count, minute_lines;
	static time_t minute;
	if (cons_mode >= 2) {
		if (lines < 300)
			return 1;
		for (unsigned i = 0; i < sizeof(keys) / sizeof(keys[0]); i++)
			if (strstr(l, keys[i]))
				return 1;
		return 0;
	}
	if (strstr(l, "] GPS: ") || strstr(l, "] HEURE: ")) {	/* gps1/heure1: own budget (a chatty Wi-Fi minute hides nothing) */
		static unsigned gps_lines;
		static time_t gps_minute;
		time_t t = time(NULL);
		if (t / 60 != gps_minute) {
			gps_minute = t / 60;
			gps_lines = 0;
		}
		return gps_lines++ < 16;
	}
	int wifi = strstr(l, "] WIFI ") != NULL || !strncmp(l, "WIFI ", 5), failure = 0;
	for (unsigned i = 0; !wifi && i < sizeof(bad) / sizeof(bad[0]); i++)
		if (strstr(l, bad[i]))
			failure = 1;
	if (!wifi && !failure)
		return 0;
	time_t now = time(NULL);
	if (now / 60 != minute) {
		minute = now / 60;
		minute_lines = 0;
	}
	if (wifi)
		return minute_lines++ < 30;
	uint32_t k = line_key(l);
	unsigned i;
	for (i = 0; i < seen_count && seen_key[i] != k; i++)
		;
	if (i == seen_count) {
		if (seen_count == sizeof(seen_key) / sizeof(seen_key[0]))
			return 0;			/* 64 different failures said: enough */
		seen_key[seen_count++] = k;
	}
	if (seen_times[i] >= 2 || minute_lines >= 10)
		return 0;
	seen_times[i]++;
	minute_lines++;
	return 1;
}

static void *tee_main(void *arg)
{
	int rfd = (int)(intptr_t)arg;
	char buf[4096], line[168];
	size_t ll = 0;
	unsigned lines = 0;
	for (;;) {
		ssize_t n = read(rfd, buf, sizeof(buf));
		if (n < 0 && errno == EINTR)
			continue;
		if (n <= 0)
			break;
		(void)write(tee_log, buf, (size_t)n);
		for (ssize_t i = 0; i < n; i++) {
			if (buf[i] != '\n') {
				if (ll < sizeof(line) - 2)
					line[ll++] = buf[i];
				continue;
			}
			line[ll] = 0;
			if (tee_keep(line, lines)) {
				char out[180];
				int m = snprintf(out, sizeof(out), "wland| %s\n", line);
				if (m > 0)
					(void)write(tee_cons, out, (size_t)(m < (int)sizeof(out) ? m : (int)sizeof(out) - 1));
				lines++;
			}
			ll = 0;
		}
	}
	return NULL;
}

static void cons_tee_start(void)
{
	int p[2];
	tee_cons = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
	if (tee_cons < 0)
		return;
	tee_log = dup(fileno(stdout));
	if (tee_log < 0 || pipe(p)) {
		close(tee_cons);
		tee_cons = -1;
		return;
	}
	pthread_t t;
	if (pthread_create(&t, NULL, tee_main, (void *)(intptr_t)p[0])) {
		close(p[0]);
		close(p[1]);
		return;
	}
	pthread_detach(t);
	fflush(stdout);
	dup2(p[1], 1);
	dup2(p[1], 2);
	close(p[1]);
	printf("wland: console mirror on (wlandcons=%d)\n", cons_mode);
}

static int auto_up(void)
{
	/* launchd's per-process limit for a job killed us while the modem firmware loaded (jetsam reason 7) */
	struct memlimit_properties ml = { 2048, 0, 2048, 0 };
	int mrc = memorystatus_control(7, getpid(), 0, &ml, sizeof(ml));
	char args[1024] = "";
	size_t n = sizeof(args) - 1;
	sysctlbyname("kern.bootargs", args, &n, NULL, 0);
	if (!access("/var/local/wland.off", F_OK) || strstr(args, "sweetwifi=0")) {
		fprintf(stderr, "wland: off (/var/local/wland.off or sweetwifi=0)\n");
		return 0;
	}
	struct timeval bt = { 0 };
	n = sizeof(bt);
	sysctlbyname("kern.boottime", &bt, &n, NULL, 0);
	char stamp[32] = "", now[32];
	snprintf(now, sizeof(now), "%ld\n", (long)bt.tv_sec);
	FILE *f = fopen(WLAND_STAMP, "r");
	if (f) {
		if (!fgets(stamp, sizeof(stamp), f))
			stamp[0] = 0;
		fclose(f);
	}
	if (!strcmp(stamp, now)) {
		fprintf(stderr, "wland: already started in this boot\n");
		return 1;
	}
	if ((f = fopen(WLAND_STAMP, "w"))) {
		fputs(now, f);
		fclose(f);
	}
	rename(WLAND_LOG, WLAND_LOG ".prev");
	if (freopen(WLAND_LOG, "a", stdout))
		dup2(fileno(stdout), 2);
	setvbuf(stdout, NULL, _IONBF, 0);
	signal(SIGPIPE, SIG_IGN);
	const char *wc = strstr(args, "wlandcons=");
	cons_mode = wc ? atoi(wc + 10) : 0;
	if (cons_mode > 0)
		cons_tee_start();
	printf("wland auto: boot %ld, memory limit 2048 MB -> %d\n", (long)bt.tv_sec, mrc);
	heure_start();		/* heure1: saved RTC offset now, then the time server once the network answers */
	return up(0);
}

int main(int argc, char **argv)
{
	if (argc < 2) {
		fprintf(stderr, "usage: wland smem | smp2p | vote RES LVL | levels RES | boot\n");
		return 2;
	}
	/* v10w: the keychain reader started by autojoin.c, before anything touches the hardware */
	if (!strcmp(argv[1], "kc"))
		return autojoin_kc_main(argc, argv);
	/* Escape launchd Darwin-BG CPU/IO throttling so MPSS GLINK/rmtfs/TFTP never starve */
	(void)setpriority(PRIO_DARWIN_PROCESS, 0, 0);
	(void)setpriority(PRIO_PROCESS, 0, -10);
	(void)setiopolicy_np(IOPOL_TYPE_DISK, IOPOL_SCOPE_PROCESS, IOPOL_IMPORTANT);
	setvbuf(stdout, NULL, _IONBF, 0);	/* a stalled bus access must not swallow the output */
	pm_init();
	if (smem_init())
		return 1;
	const char *c = argv[1];
	/* every command that writes the hardware checks the board first (up and auto: in up(), into the log) */
	static const char *const writes[] = { "qmp", "smp2p-init", "shutdown", "net", "smmu", "wlan-power", "boot", "bcm",
					      "vote" };
	for (unsigned i = 0; i < sizeof(writes) / sizeof(writes[0]); i++)
		if (!strcmp(c, writes[i]) && board_check())
			return 3;
	if (!strcmp(c, "smem")) {
		smem_dump();
	} else if (!strcmp(c, "smp2p")) {
		smp2p_show("in", 435);	/* qcom,smem = <435>, <428>: inbound, outbound */
		smp2p_show("out", 428);
	} else if (!strcmp(c, "levels") && argc > 2) {
		levels(argv[2], 1);
	} else if (!strcmp(c, "qmp") && argc > 2) {
		return qmp_send(argv[2]) ? 1 : 0;
	} else if (!strcmp(c, "smp2p-init")) {
		return smp2p_init() ? 1 : 0;
	} else if (!strcmp(c, "shutdown")) {
		uint64_t r1 = 0;
		int64_t rc = scm(6, 1, PAS_MODEM, 0, 0, &r1);	/* PAS_SHUTDOWN */
		printf("shutdown -> %lld/%llx\n", (long long)rc, (unsigned long long)r1);
		return rc ? 1 : 0;
	} else if (!strcmp(c, "items")) {
		smem_list();
	} else if (!strcmp(c, "item") && argc > 2) {
		uint64_t pa;
		uint32_t sz;
		unsigned host = argc > 3 ? (unsigned)strtoul(argv[3], NULL, 0) : SMEM_HOST_MODEM;
		if (smem_get(host, (unsigned)atoi(argv[2]), &pa, &sz)) {
			printf("item %s: not found\n", argv[2]);
			return 1;
		}
		printf("item %s: pa %llx size %u\n", argv[2], (unsigned long long)pa, sz);
		for (uint32_t o = 0; o < sz && o < 4096; o += 16) {
			uint8_t b[16];
			for (int k = 0; k < 16; k += 4) {
				uint32_t w = rd32(pa + o + k);
				memcpy(b + k, &w, 4);
			}
			printf("%04x:", o);
			for (int k = 0; k < 16; k++)
				printf(" %02x", b[k]);
			printf("  ");
			for (int k = 0; k < 16; k++)
				putchar(b[k] >= 32 && b[k] < 127 ? b[k] : '.');
			printf("\n");
		}
	} else if (!strcmp(c, "net")) {
		return net(argc > 2 ? (unsigned)atoi(argv[2]) : 10) ? 1 : 0;
	} else if (!strcmp(c, "auto")) {
		return auto_up();
	} else if (!strcmp(c, "up")) {
		/* everything from a fresh phone boot: SMP2P, the modem, GLINK + QRTR; the WLAN SMMU stream first */
		return up(argc > 2 ? (unsigned)atoi(argv[2]) : 20);
	} else if (!strcmp(c, "smmu")) {
		return smmu_wlan_identity() ? 1 : 0;
	} else if (!strcmp(c, "cmddb")) {
		cmddb_list();
	} else if (!strcmp(c, "wlan-power")) {
		return wlan_power() ? 1 : 0;
	} else if (!strcmp(c, "boot")) {
		return boot_modem() ? 1 : 0;
	} else if (!strcmp(c, "bcm") && argc > 3) {
		/* a BCM (bus) vote: x = average, y = peak, in the BCM's own units (0x3fff = its top level); commit + valid */
		uint32_t x = (uint32_t)strtoul(argv[2 + 1], NULL, 0) & 0x3fff, y = argc > 4 ? (uint32_t)strtoul(argv[4], NULL, 0) & 0x3fff : x;
		uint32_t off[1] = { 0 }, val[1] = { 1u << 30 | 1u << 29 | x << 14 | y };
		int rc = pm_rpmh(argv[2], 1, off, val);
		printf("bcm %s x %#x y %#x (%#x) -> %d\n", argv[2], x, y, val[0], rc);
		return rc ? 1 : 0;
	} else if (!strcmp(c, "vote") && argc > 3) {
		return vote(argv[2], (uint32_t)strtoul(argv[3], NULL, 0)) ? 1 : 0;
	} else {
		fprintf(stderr, "wland: unknown command\n");
		return 2;
	}
	return 0;
}
