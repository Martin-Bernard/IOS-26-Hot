/* Offline harness for btd v2/v3 (Linux host): simulated GENI SE3 + WCN3990 as seen in the bt1 journal (28/11/2026).
 * gcc -O1 -U_FORTIFY_SOURCE -D_FORTIFY_SOURCE=0 -DBTD_SIM -fno-builtin -w sim.c -o sim
 * FWDIR=<dir with crbtfw21.tlv + crnv21.bin> ./sim [mode]   mode: 0 normal, 1 chip refuses the speed change,
 * 2 CC before VSE everywhere + IBS noise, 3 slow last-segment ack (220 ms),
 * 4 = btd 3 relay: stage 1, then two clients (what btshim gives bluetoothd / BlueTool) on the UNIX socket (SIMRUN dir)
 *     send Broadcom vendor commands, HCI_Reset, Read_Local_Version, Read_BD_ADDR, a 5.2+ command, LE scan enable;
 *     the answers are checked ("BANC_RELAIS_OK")
 * 5 = btd 13 ACL loopback bench: the chip announces Write_Loopback_Mode, answers Read_Buffer_Size 1024 x 7 and loops
 *     every ACL packet back with a Number_Of_Completed_Packets (logic of the bursts, the credit stream, the lines) */
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/select.h>
#include <sys/wait.h>
#include <sys/stat.h>
#include <errno.h>
#include <signal.h>
#define main btd_main
#include "btd.c"
#undef main
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <sched.h>
#include <sys/time.h>
#include <fcntl.h>

static int MODE;
/* ---- host side state ---- */
static u32 h_rcg_m, h_div = 1, h_rfr_manual, h_txlen, h_sactive;
static u32 host_baud(void)
{
	u32 hz = 0;
	for (int i = 0; i < 6; i++)
		if (k_m[i] == h_rcg_m)
			hz = k_hz[i];
	return hz / (32 * h_div);
}
/* ---- chip output queue: bytes tagged with the baud they were sent at ---- */
static u8 q[1 << 20];
static u32 qb[1 << 20];
static u32 qh, qt;
static u32 c_baud = 0, c_on = 0;
static u8 c_addr[6] = { 0x00, 0x07, 0x74, 0x21, 0x90, 0x39 };
static int sim_err;
static char sim_inject[640] = "/usr/local/lib/libhot_sysfix.dylib backboardd SpringBoard";
static void out(const u8 *b, unsigned n)
{
	for (unsigned i = 0; i < n; i++)
		q[qt] = b[i], qb[qt] = c_baud, qt++;
}
static void out_ev(const u8 *ev, unsigned n) { u8 t = 4; out(&t, 1); out(ev, n); }
static void nop_cc(void) { u8 e[] = { 0x0e, 4, 1, 0, 0, 0 }; out_ev(e, 6); }
static void dbg_acl(unsigned len)
{
	u8 h[5] = { 2, 0xdc, 0x2e, (u8)len, (u8)(len >> 8) };
	out(h, 5);
	for (unsigned i = 0; i < len; i++) {
		u8 b = (u8)(i % 7 == 0 ? 0x04 : i % 5 == 0 ? 0x0e : i);
		out(&b, 1);
	}
}
/* ---- chip input parser ---- */
static u8 in[1024];
static unsigned inn;
static u32 patch_total, patch_got, in_patch = 1, nvm_seen;
static u64 delayed_at;
static int delayed_kind;
static u8 c_loop;      /* btd 13 bench (mode 5): controller in local loopback */
static u32 c_acl_in;
static void chip_cmd(u16 op, u8 *p, unsigned plen)
{
	if (op == 0xFC00 && p[0] == 0x19) {
		u8 e[] = { 0xff, 0x0e, 0x00, 0x02, 0x0a, 0, 0, 0, 0x01, 0, 0x01, 0x02, 0x40, 0x01, 0x02, 0x40 };
		out_ev(e, sizeof e);
		nop_cc();
		return;
	}
	if (op == 0xFC48) {
		if (MODE == 1)
			return; /* ignores it */
		static const u32 br[] = { [0x0E] = 3000000, [0x11] = 3200000, [0x0D] = 2000000, [0x0A] = 921600, [0x0B] = 1000000 };
		c_baud = br[p[0]];
		u8 e[] = { 0xff, 0x02, 0x92, 0x01 };
		out_ev(e, 4);
		return;
	}
	if (op == 0xFC00 && p[0] == 0x1E) {
		unsigned n = p[1];
		u8 *d = p + 2;
		if (in_patch) {
			if (!patch_total)
				patch_total = 4 + (d[1] | d[2] << 8 | d[3] << 16);
			patch_got += n;
			if (patch_got >= patch_total) {
				in_patch = 0;
				if (MODE == 3) {
					nop_cc();
					delayed_kind = 1;
					delayed_at = now_us() + 220000;
				} else {
					u8 e[] = { 0xff, 3, 0, 4, 0 };
					out_ev(e, 5);
					nop_cc();
				}
			}
			return;
		}
		nvm_seen += n;
		u8 e[] = { 0xff, 3, 0, 4, 0 };
		if (MODE == 2) {
			nop_cc();
			u8 ibs = 0xfe;
			out(&ibs, 1);
			out_ev(e, 5);
		} else {
			out_ev(e, 5);
			nop_cc();
		}
		return;
	}
	if (op == 0x0C03) {
		u8 e[] = { 0x0e, 4, 1, 0x03, 0x0c, 0 };
		out_ev(e, 6);
		dbg_acl(492);
		dbg_acl(300);
		return;
	}
	if (op == 0x1001) {
		dbg_acl(120);
		u8 e[] = { 0x0e, 12, 1, 0x01, 0x10, 0, 0x0a, 0x00, 0x00, 0x0a, 0x1d, 0x00, 0x34, 0x12 };
		out_ev(e, sizeof e);
		return;
	}
	if (op == 0x1009) {
		u8 e[] = { 0x0e, 10, 1, 0x09, 0x10, 0, c_addr[0], c_addr[1], c_addr[2], c_addr[3], c_addr[4], c_addr[5] };
		out_ev(e, sizeof e);
		return;
	}
	if (op == 0xFC14 && plen == 6) { /* qca_set_bdaddr: MSB first */
		for (int k = 0; k < 6; k++)
			c_addr[k] = p[5 - k];
		u8 v[] = { 0xff, 3, 0x14, 0xfc, 0 };
		out_ev(v, 5);
		u8 e[] = { 0x0e, 4, 1, 0x14, 0xfc, 0 };
		out_ev(e, 6);
		return;
	}
	if (MODE == 5 && op == 0x1002) { /* btd 13 bench: Write_Loopback_Mode announced (octet 16 bit 1) */
		u8 e[6 + 64];
		memset(e, 0, sizeof e);
		e[0] = 0x0e, e[1] = 4 + 64, e[2] = 1, e[3] = 0x02, e[4] = 0x10, e[5] = 0, e[6 + 16] = 0x02;
		out_ev(e, sizeof e);
		return;
	}
	if (MODE == 5 && op == 0x1005) { /* 1024 x 7 ACL, 60 x 8 SCO, as the WCN3990 */
		u8 e[] = { 0x0e, 11, 1, 0x05, 0x10, 0, 0x00, 0x04, 0x3c, 0x07, 0x00, 0x08, 0x00 };
		out_ev(e, sizeof e);
		return;
	}
	if (MODE == 5 && op == 0x1802) { /* local loopback: 1 ACL + 2 SCO connections, as the WCN3990 did in bt12 */
		u8 e[] = { 0x0e, 4, 1, 0x02, 0x18, 0 };
		out_ev(e, 6);
		c_loop = p[0];
		for (int k = 0; k < 3; k++) {
			if (p[0]) {
				u8 c[] = { 0x03, 11, 0, (u8)(1 + k), 0, 0, 0, 0, 0, 0, 0, (u8)(k ? 0 : 1), 0 };
				out_ev(c, sizeof c);
			} else {
				u8 d[] = { 0x05, 4, 0, (u8)(1 + k), 0, 0x16 };
				out_ev(d, 6);
			}
		}
		return;
	}
	if ((op >> 10) == 0x3f) {
		printf("SIM chip: ERREUR commande fabricant %04x recue (le relais devait la simuler)\n", op);
		sim_err++;
		return;
	}
	if (op == 0x2074) { /* unknown to a 5.1 chip */
		u8 e[] = { 0x0e, 4, 1, 0x74, 0x20, 0x01 };
		out_ev(e, 6);
		return;
	}
	if (op == 0x200c) {
		u8 e[] = { 0x0e, 4, 1, 0x0c, 0x20, 0 };
		out_ev(e, 6);
		if (p[0]) {
			u8 a[] = { 0x3e, 12, 0x02, 1, 0, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0, 0xc5 };
			out_ev(a, sizeof a);
			dbg_acl(40);
		}
		return;
	}
	if (op) {
		u8 e[] = { 0x0e, 4, 1, (u8)op, (u8)(op >> 8), 0 };
		out_ev(e, 6);
		return;
	}
	printf("SIM chip: commande inconnue %04x\n", op);
}
static void chip_rx(u8 b)
{
	u32 hb = host_baud();
	if (hb == 2400 && b == 0xC0) { c_on = 0; c_baud = 0; inn = 0; qh = qt; return; }
	if (hb == 115200 && b == 0xFC && !c_on) { c_on = 1; c_baud = 115200; inn = 0; patch_total = patch_got = 0; in_patch = 1; return; }
	if (!c_on || hb != c_baud)
		return; /* garbled */
	in[inn++] = b;
	if (in[0] == 2 && MODE == 5) { /* btd 13 bench: ACL from the host, looped back with a NOCP when in loopback */
		if (inn >= 5 && inn == 5u + (in[3] | (u32)in[4] << 8)) {
			c_acl_in++;
			if (c_loop) {
				out(in, inn);
				u8 n[] = { 0x13, 5, 1, in[1], (u8)(in[2] & 0x0f), 1, 0 };
				out_ev(n, 7);
			}
			inn = 0;
		}
		return;
	}
	if (in[0] != 1) { inn = 0; return; }
	if (inn >= 4 && inn == 4u + in[3]) {
		chip_cmd(in[1] | in[2] << 8, in + 4, in[3]);
		inn = 0;
	}
}
/* ---- MMIO ---- */
static u32 rxw_avail(u32 *lastbytes)
{
	if (delayed_kind && now_us() >= delayed_at) {
		u8 e[] = { 0xff, 3, 0, 4, 0 };
		out_ev(e, 5);
		delayed_kind = 0;
	}
	if (h_rfr_manual) /* our RTS not ready: the chip holds its bytes */
		return *lastbytes = 0, 0;
	u32 n = qt - qh, wc = n / 4, rem = n % 4;
	*lastbytes = 0;
	if (wc >= 32)
		return 32;
	if (rem)
		*lastbytes = rem, wc++;
	return wc;
}
static u32 sim_rd(u64 pa)
{
	if (pa >= SE && pa < SE + 0x4000) {
		u32 o = (u32)(pa - SE), lb;
		switch (o) {
		case GENI_FW_REVISION_RO: return 0x020c;
		case SE_HW_PARAM_0: return 16u << 16;
		case SE_HW_PARAM_1: return 32u << 16;
		case SE_GENI_STATUS: return h_sactive ? (1u << 12) : 0;
		case SE_GENI_TX_FIFO_STATUS: return 0;
		case SE_GENI_RX_FIFO_STATUS: {
			u32 wc = rxw_avail(&lb);
			return wc | (lb ? (1u << 31) | (lb << 28) : 0);
		}
		case SE_GENI_RX_FIFO: {
			u32 w = 0, hb = host_baud();
			for (int k = 0; k < 4 && qh < qt; k++, qh++) {
				u8 b = q[qh];
				if (qb[qh] != hb)
					b = (u8)(0x55 ^ qh); /* wrong speed: garbage */
				w |= (u32)b << (8 * k);
			}
			return w;
		}
		case SE_GENI_IOS: return 0;
		}
		return 0;
	}
	if (pa == QUP0_HW_VER) return 0x20000000;
	if (pa == GCC_S3_RCG + 0x14) return 0x8020;
	return 0;
}
static void sim_wr(u64 pa, u32 v)
{
	if (pa == GCC_S3_RCG + 8) { h_rcg_m = v; return; }
	if (pa >= SE && pa < SE + 0x4000) {
		u32 o = (u32)(pa - SE);
		switch (o) {
		case GENI_SER_M_CLK_CFG: h_div = (v >> 4) & 0xfff; break;
		case SE_UART_MANUAL_RFR: h_rfr_manual = (v & (1u << 31)) && (v & 2); break;
		case SE_UART_TX_TRANS_LEN: h_txlen = v; break;
		case SE_GENI_S_CMD0: h_sactive = 1; break;
		case SE_GENI_S_CMD_CTRL: h_sactive = 0; break;
		case SE_GENI_TX_FIFO:
			for (int k = 0; k < 4 && h_txlen; k++, h_txlen--)
				chip_rx((u8)(v >> (8 * k)));
			break;
		}
	}
}
static int fwfd[16];
static long RV(long r) { return r < 0 ? (errno == EAGAIN ? -35 : -errno) : r; }
static const char *runpath(const char *p)
{
	static char b[4][300];
	static int k;
	if (strncmp(p, "/private/var/run/", 17))
		return p;
	k = (k + 1) & 3;
	snprintf(b[k], sizeof b[k], "%s/%s", getenv("SIMRUN") ? getenv("SIMRUN") : "/tmp", p + 17);
	return b[k];
}
long sc6(long n, long a, long b, long c, long d, long e, long f)
{
	(void)f;
	switch (n) {
	case SYS_write: return RV(write(a, (void *)b, c));
	case SYS_open: {
		const char *p = (const char *)a;
		if (!strcmp(p, "/dev/pmem")) return 100;
		if (!strncmp(p, "/private/var/run/", 17))
			return RV(open(runpath(p), (int)b, (int)c));
		if (!strncmp(p, "/private/var/local/fw/bt/", 25)) {
			char path[256];
			snprintf(path, sizeof path, "%s/%s", getenv("FWDIR"), p + 25);
			int fd = open(path, O_RDONLY);
			return fd < 0 ? -2 : fd;
		}
		return -2;
	}
	case SYS_read: return RV(read(a, (void *)b, c));
	case SYS_close: return RV(close(a));
	case SYS_socket: return RV(socket((int)a, (int)b, (int)c));
	case SYS_unlink: return RV(unlink(runpath((const char *)a)));
	case SYS_chmod: return RV(chmod(runpath((const char *)a), (mode_t)b));
	case SYS_listen: return RV(listen((int)a, (int)b));
	case SYS_accept: return RV(accept((int)a, 0, 0));
	case SYS_getsockopt: *(u32 *)d = 4242; return 0;
	case SYS_bind: {
		struct sockaddr_un u;
		memset(&u, 0, sizeof u);
		u.sun_family = AF_UNIX;
		strncpy(u.sun_path, runpath(((const char *)b) + 2), sizeof u.sun_path - 1);
		return RV(bind((int)a, (struct sockaddr *)&u, sizeof u));
	}
	case SYS_pread: *(u32 *)b = sim_rd((u64)d); return 4;
	case SYS_pwrite: sim_wr((u64)d, *(u32 *)b); return 4;
	case SYS_ioctl: return 0;
	case SYS_select: return RV(select((int)a, (fd_set *)b, (fd_set *)c, (fd_set *)d, (struct timeval *)e));
	case SYS_sysctlbyname:
		if (!strcmp((const char *)a, "kern.exec_inject")) {
			if (c) {
				strcpy((char *)c, sim_inject);
				*(size_t *)d = strlen(sim_inject) + 1;
			}
			if (e) {
				snprintf(sim_inject, sizeof sim_inject, "%s", (const char *)e);
				printf("SIM: kern.exec_inject <- \"%s\"\n", sim_inject);
			}
			return 0;
		}
		strcpy((char *)c, getenv("BOOTARGS") ? getenv("BOOTARGS") : MODE == 4 ? "davincibtdelay=0 davincibtaddr=aa:bb:cc:11:22:33" : "davincibtdelay=0 davincibtrelay=0");
		return 0;
	case SYS_gettimeofday: { struct timeval tv; gettimeofday(&tv, 0); ((long *)a)[0] = tv.tv_sec; ((int *)a)[2] = tv.tv_usec; return 0; }
	case MACH_swtch_pri: sched_yield(); return 0;
	}
	printf("SIM: syscall %ld inconnu\n", n);
	return -78;
}

/* ---- mode 4: two clients against the relay (btd in a child process) ---- */
static int cl_connect(void)
{
	struct sockaddr_un u;
	memset(&u, 0, sizeof u);
	u.sun_family = AF_UNIX;
	strncpy(u.sun_path, runpath("/private/var/run/btd-hci.sock"), sizeof u.sun_path - 1);
	for (int i = 0; i < 200; i++) {
		int s = socket(AF_UNIX, SOCK_STREAM, 0);
		if (connect(s, (struct sockaddr *)&u, sizeof u) == 0)
			return s;
		close(s);
		usleep(50000);
	}
	return -1;
}
/* read one H4 packet (event or ACL) within 2 s; returns its length or -1 */
static int cl_read(int s, u8 *b)
{
	unsigned n = 0, need = 3;
	for (int t = 0; t < 400; t++) {
		fd_set f;
		FD_ZERO(&f);
		FD_SET(s, &f);
		struct timeval tv = { 0, 5000 };
		if (select(s + 1, &f, 0, 0, &tv) <= 0)
			continue;
		if (read(s, b + n, 1) != 1)
			return -1;
		n++;
		if (b[0] == 4 && n == 3)
			need = 3u + b[2];
		if (b[0] == 2 && n == 5)
			need = 5u + (b[3] | b[4] << 8);
		if (b[0] == 2 && n < 5)
			need = 5;
		if (n >= need)
			return (int)n;
	}
	return -1;
}
static int expect_cc(int s, const char *what, u16 op, int status, const u8 *ret, unsigned rn)
{
	u8 b[300];
	for (int k = 0; k < 4; k++) {
		int n = cl_read(s, b);
		if (n < 0)
			break;
		if (b[0] == 4 && b[1] == 0x0e && (b[4] | b[5] << 8) == op) {
			int ok = b[6] == status && (!rn || !memcmp(b + 7, ret, rn));
			printf("BANC %s : CC %04x statut %02x %s\n", what, op, b[6], ok ? "OK" : "FAUX");
			return ok ? 0 : 1;
		}
		printf("BANC %s : paquet %02x %02x (%d o) avant la reponse\n", what, b[0], b[1], n);
	}
	printf("BANC %s : PAS DE CC %04x\n", what, op);
	return 1;
}
static int relay_bench(void)
{
	char d[] = "/tmp/simrunXXXXXX";
	setenv("SIMRUN", mkdtemp(d), 1);
	pid_t pid = fork();
	if (pid == 0) {
		btd_main(0, 0);
		_exit(0);
	}
	int bad = 0, c1 = cl_connect();
	if (c1 < 0) {
		printf("BANC: relais injoignable\n");
		kill(pid, SIGKILL);
		return 1;
	}
	usleep(200000);
	u8 wba[] = { 1, 0x01, 0xfc, 6, 0x33, 0x22, 0x11, 0xcc, 0xbb, 0xaa };   /* BCM Write_BD_ADDR */
	write(c1, wba, sizeof wba);
	bad += expect_cc(c1, "c1 BCM Write_BD_ADDR (simulee)", 0xfc01, 0, 0, 0);
	u8 dl[] = { 1, 0x2e, 0xfc, 0 }; /* BCM download minidriver */
	write(c1, dl, sizeof dl);
	bad += expect_cc(c1, "c1 BCM Download_Minidriver (simulee)", 0xfc2e, 0, 0, 0);
	u8 rst[] = { 1, 0x03, 0x0c, 0 };
	write(c1, rst, sizeof rst);
	bad += expect_cc(c1, "c1 HCI_Reset (puce, journal ACL 0x2edc filtre)", 0x0c03, 0, 0, 0);
	u8 ver[] = { 1, 0x01, 0x10, 0 };
	write(c1, ver, sizeof ver);
	u8 vr[] = { 0x0a, 0x00, 0x00, 0x0a, 0x1d, 0x00 };
	bad += expect_cc(c1, "c1 Read_Local_Version", 0x1001, 0, vr, sizeof vr);
	u8 rba[] = { 1, 0x09, 0x10, 0 };
	write(c1, rba, sizeof rba);
	u8 ad[] = { 0x33, 0x22, 0x11, 0xcc, 0xbb, 0xaa };
	bad += expect_cc(c1, "c1 Read_BD_ADDR (= davincibtaddr posee par 0xFC14)", 0x1009, 0, ad, 6);
	u8 hf[] = { 1, 0x74, 0x20, 2, 0x20, 1 };
	write(c1, hf, sizeof hf);
	bad += expect_cc(c1, "c1 LE_Set_Host_Feature (0x01 reecrit en 0x00)", 0x2074, 0, 0, 0);
	int c2 = cl_connect();
	usleep(100000);
	write(c2, ver, sizeof ver);
	bad += expect_cc(c2, "c2 Read_Local_Version (2e client)", 0x1001, 0, vr, sizeof vr);
	u8 sc[] = { 1, 0x0c, 0x20, 2, 1, 0 };
	write(c1, sc, sizeof sc);
	bad += expect_cc(c1, "c1 LE_Set_Scan_Enable (reponse a c1 malgre c2 plus recent)", 0x200c, 0, 0, 0);
	u8 b[300];
	int n = cl_read(c2, b);
	if (n > 0 && b[0] == 4 && b[1] == 0x3e)
		printf("BANC c2 : rapport LE (evenement spontane) recu par le client le plus recent OK\n");
	else
		printf("BANC c2 : rapport LE ABSENT\n"), bad++;
	close(c2);
	usleep(100000);
	write(c1, rba, sizeof rba);
	bad += expect_cc(c1, "c1 apres fermeture de c2", 0x1009, 0, ad, 6);
	u8 acl[] = { 2, 0x40, 0x00, 4, 0, 4, 0, 0x04, 0x00 };
	write(c1, acl, sizeof acl);
	usleep(100000);
	kill(pid, SIGKILL);
	waitpid(pid, 0, 0);
	bad += sim_err;
	printf(bad ? "BANC_RELAIS_ECHEC (%d)\n" : "BANC_RELAIS_OK\n", bad);
	return bad != 0;
}
int main(int argc, char **argv)
{
	MODE = argc > 1 ? atoi(argv[1]) : 0;
	(void)fwfd;
	if (MODE == 4)
		return relay_bench();
	int r = btd_main(0, 0);
	printf("SIM: fin %d, NVM recu %u o, file chip restante %u o\n", r, nvm_seen, qt - qh);
	return 0;
}
