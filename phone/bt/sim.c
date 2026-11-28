/* Offline harness for btd v2 (Linux host): simulated GENI SE3 + WCN3990 as seen in the bt1 journal (28/11/2026).
 * gcc -O1 -U_FORTIFY_SOURCE -D_FORTIFY_SOURCE=0 -DBTD_SIM -fno-builtin -w sim.c -o sim
 * FWDIR=<dir with crbtfw21.tlv + crnv21.bin> ./sim [mode]   mode: 0 normal, 1 chip refuses the speed change,
 * 2 CC before VSE everywhere + IBS noise, 3 slow last-segment ack (220 ms) */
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
		u8 e[] = { 0x0e, 10, 1, 0x09, 0x10, 0, 0x00, 0x07, 0x74, 0x21, 0x90, 0x39 };
		out_ev(e, sizeof e);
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
long sc6(long n, long a, long b, long c, long d, long e, long f)
{
	(void)f;
	switch (n) {
	case SYS_write: return write(1, (void *)b, c);
	case SYS_open: {
		const char *p = (const char *)a;
		if (!strcmp(p, "/dev/pmem")) return 100;
		if (!strncmp(p, "/private/var/local/fw/bt/", 25)) {
			char path[256];
			snprintf(path, sizeof path, "%s/%s", getenv("FWDIR"), p + 25);
			int fd = open(path, O_RDONLY);
			return fd < 0 ? -2 : fd;
		}
		return -2;
	}
	case SYS_read: return read(a, (void *)b, c);
	case SYS_close: return close(a);
	case SYS_pread: *(u32 *)b = sim_rd((u64)d); return 4;
	case SYS_pwrite: sim_wr((u64)d, *(u32 *)b); return 4;
	case SYS_ioctl: return 0;
	case SYS_select: { struct timeval *tv = (void *)e; usleep(tv->tv_sec * 1000000 + tv->tv_usec); return 0; }
	case SYS_sysctlbyname: strcpy((char *)c, getenv("BOOTARGS") ? getenv("BOOTARGS") : "davincibtdelay=0"); return 0;
	case SYS_gettimeofday: { struct timeval tv; gettimeofday(&tv, 0); ((long *)a)[0] = tv.tv_sec; ((int *)a)[2] = tv.tv_usec; return 0; }
	case MACH_swtch_pri: sched_yield(); return 0;
	}
	printf("SIM: syscall %ld inconnu\n", n);
	return -78;
}
int main(int argc, char **argv)
{
	MODE = argc > 1 ? atoi(argv[1]) : 0;
	(void)fwfd;
	int r = btd_main(0, 0);
	printf("SIM: fin %d, NVM recu %u o, file chip restante %u o\n", r, nvm_seen, qt - qh);
	return 0;
}
