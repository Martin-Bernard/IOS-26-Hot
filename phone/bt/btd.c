/*
 * btd — first step of Bluetooth on the Xiaomi Mi 9T "davinci" (SM7150 + WCN3990), userland, like wland.
 *
 * What it does, once per boot (launchd job org.iosonpixel.btd, KeepAlive false), every step logged as a
 * "BT: ..." line on /dev/console (kernel journal, disk journal, netlog) and on stdout (/var/local/btd.log):
 *   1. RPMh votes for the 4 WCN3990 BT rails of the ROM's DT (bt_wcn3990: vdd-io ldoa10, vdd-core ldoc2,
 *      vdd-pa ldoc10, vdd-xtal ldoc1 ; ldoc1/2/10 carry the same values as wland's WLAN votes);
 *   2. GCC votes for QUPv3 wrapper 0 + SE3 clocks (0x15200c bits 6,7,8,9,13), DFS table of the SE3 RCG read;
 *   3. TLMM gpio38..41 to function qup03 (CTS, RTS, TX, RX), as the DT's qupv3_se3_4uart pins;
 *   4. GENI SE3 (0x88c000) as a UART in FIFO mode, polled (no IRQ line, no DMA), 8N1;
 *   5. WCN3990 power pulses (0xC0 at 2400 Bd, then 0xFC at 115200 Bd, flow control off), as hci_qca.c;
 *   6. HCI H4 at 115200: vendor "get SoC version" (0xFC00 / 0x19), optional rampatch + NVM download from
 *      /private/var/local/fw/bt/crbtfwXX.tlv + crnvXX.bin (skipped when absent), HCI_Reset,
 *      Read_Local_Version_Information, Read_BD_ADDR.
 *
 * Constants: davinci-miui.dts (ROM V12.1.4.0) + msm-4.14 sdmmagpie sources + Linux btqca/hci_qca/qcom_geni_serial
 * (periph/bt/CONSTANTES-BT.md on Martin's PC, every value with its source line).
 *
 * Imports NOTHING from libSystem (raw syscalls, no writable initialised data, no pointer tables): first written
 * to fit the ~28 KB left in the boot image, but any iOS arm64 executable from this toolchain is >= 32 KB, so btd is
 * delivered in the cust partition (SWEETPOV overlay, kernel 0162) with the firmware; the boot image only adds the
 * launchd job org.iosonpixel.btd (/private/var/local/bin/btd).
 * Boot-args: davincibt=0 (do nothing), davincibtdelay=N (seconds before starting, default 30),
 * davincibtfw=0 (never download the firmware), davincibtflow=0 (CTS ignored for HCI too).
 */
#include <stdint.h>
#include <stddef.h>
#include <fcntl.h>
#include <sys/ioccom.h>
#include <sys/time.h>

typedef uint32_t u32;
typedef uint64_t u64;
typedef uint8_t u8;
typedef uint16_t u16;

/* ---------- raw syscalls (XNU arm64: number in x16, svc 0x80, carry set = error, x0 = errno) ---------- */
#define SYS_exit 1
#define SYS_read 3
#define SYS_write 4
#define SYS_open 5
#define SYS_close 6
#define SYS_ioctl 54
#define SYS_select 93
#define SYS_pread 153
#define SYS_pwrite 154
#define SYS_sysctlbyname 274

__attribute__((noinline)) static long sc6(long n, long a, long b, long c, long d, long e, long f)
{
	register long x0 __asm__("x0") = a;
	register long x1 __asm__("x1") = b;
	register long x2 __asm__("x2") = c;
	register long x3 __asm__("x3") = d;
	register long x4 __asm__("x4") = e;
	register long x5 __asm__("x5") = f;
	register long x16 __asm__("x16") = n;
	__asm__ volatile("svc #0x80\n\tb.cc 1f\n\tneg x0, x0\n1:"
			 : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x16)
			 :
			 : "memory", "cc", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x17");
	return x0;
}

/* The compiler may still emit these for struct copies / zeroing: local definitions, so nothing is imported. */
void *memset(void *d, int c, size_t n)
{
	volatile u8 *p = d;
	while (n--)
		*p++ = (u8)c;
	return d;
}
void bzero(void *d, size_t n)
{
	memset(d, 0, n);
}
void *memcpy(void *d, const void *s, size_t n)
{
	volatile u8 *p = d;
	const u8 *q = s;
	while (n--)
		*p++ = *q++;
	return d;
}

static size_t slen(const char *s)
{
	size_t n = 0;
	while (s[n])
		n++;
	return n;
}

static void sleep_us(long us)
{
	struct timeval tv;
	tv.tv_sec = us / 1000000;
	tv.tv_usec = (int)(us % 1000000);
	sc6(SYS_select, 0, 0, 0, 0, (long)&tv, 0);
}
static void sleep_ms(long ms)
{
	sleep_us(ms * 1000);
}

/* ---------- log: one line buffer, flushed to stdout (launchd -> /var/local/btd.log) and /dev/console ---------- */
static char g_line[512];
static unsigned g_len;
static long g_cons; /* console fd + 1 (bss: no initialised data) */

static void ls(const char *s)
{
	while (*s && g_len < sizeof(g_line) - 2)
		g_line[g_len++] = *s++;
}
static void lx(u64 v, int digits)
{
	char t[17];
	int n = 0;
	do {
		u32 d = v & 0xf;
		t[n++] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
		v >>= 4;
	} while ((v || n < digits) && n < 16);
	ls("0x");
	while (n && g_len < sizeof(g_line) - 2)
		g_line[g_len++] = t[--n];
}
static void lh(u32 v, int digits) /* hex without 0x */
{
	char t[9];
	int n = 0;
	do {
		u32 d = v & 0xf;
		t[n++] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
		v >>= 4;
	} while ((v || n < digits) && n < 8);
	while (n && g_len < sizeof(g_line) - 2)
		g_line[g_len++] = t[--n];
}
static void ld(long v)
{
	char t[21];
	int n = 0;
	u64 u = v < 0 ? (u64)(-v) : (u64)v;
	if (v < 0)
		ls("-");
	do {
		t[n++] = (char)('0' + u % 10);
		u /= 10;
	} while (u);
	while (n && g_len < sizeof(g_line) - 2)
		g_line[g_len++] = t[--n];
}
static void lbytes(const u8 *b, unsigned n) /* " 04 0e ..." up to 40 bytes */
{
	for (unsigned i = 0; i < n && i < 40; i++) {
		ls(" ");
		lh(b[i], 2);
	}
	if (n > 40)
		ls(" ...");
}
static void lbegin(void)
{
	g_len = 0;
	ls("BT: ");
}
static void lend(void)
{
	g_line[g_len++] = '\n';
	sc6(SYS_write, 1, (long)g_line, g_len, 0, 0, 0);
	if (g_cons > 0)
		sc6(SYS_write, g_cons - 1, (long)g_line, g_len, 0, 0, 0);
	g_len = 0;
}
static void say(const char *s)
{
	lbegin();
	ls(s);
	lend();
}

/* ---------- /dev/pmem (kernel 0094 sweet_pmem.c: pread/pwrite at a physical address, 32-bit MMIO) ---------- */
static long g_pm;
static u32 rd(u64 pa)
{
	u32 v = 0xdeadbeef;
	if (sc6(SYS_pread, g_pm, (long)&v, 4, (long)pa, 0, 0) != 4)
		return 0xdeadbeef;
	return v;
}
static void wr(u64 pa, u32 v)
{
	sc6(SYS_pwrite, g_pm, (long)&v, 4, (long)pa, 0, 0);
}

struct pmem_rpmh {
	char res[16];
	u32 n;
	u32 offset[4];
	u32 value[4];
};
#define PMEM_RPMH _IOW('P', 5, struct pmem_rpmh)

static long rpmh_ldo(const char *res, u32 mv)
{
	struct pmem_rpmh r;
	memset(&r, 0, sizeof(r));
	for (unsigned i = 0; res[i] && i < 15; i++)
		r.res[i] = res[i];
	/* same request as wland.c wlan power: voltage (mV) at 0, mode 7 at 8, enable at 4 */
	r.n = 3;
	r.offset[0] = 0, r.value[0] = mv;
	r.offset[1] = 8, r.value[1] = 7;
	r.offset[2] = 4, r.value[2] = 1;
	return sc6(SYS_ioctl, g_pm, (long)PMEM_RPMH, (long)&r, 0, 0, 0);
}

/* ---------- hardware addresses ---------- */
#define GCC_VOTE1 0x0015200CULL     /* APCS branch vote: bits 6 m_ahb, 7 s_ahb, 8 core, 9 core2x, 13 s3 */
#define GCC_S3_CBCR 0x001173C0ULL
#define GCC_S3_RCG 0x001173C4ULL    /* CMD_RCGR; CFG +4, M +8, N +0xc, D +0x10, DFSR +0x14 */
#define TLMM_GPIO(n) (0x03D00000ULL + 0x1000ULL * (n)) /* SOUTH tile: 0x03400000 + 0x900000 */
#define QUP0_HW_VER 0x008C0004ULL
#define SE 0x0088C000ULL

#define GENI_FORCE_DEFAULT 0x020
#define GENI_OUTPUT_CTRL 0x024
#define GENI_CGC_CTRL 0x028
#define SE_GENI_STATUS 0x040
#define GENI_SER_M_CLK_CFG 0x048
#define GENI_SER_S_CLK_CFG 0x04C
#define GENI_FW_REVISION_RO 0x068
#define SE_GENI_CLK_SEL 0x07C
#define SE_UART_LOOPBACK_CFG 0x22C
#define SE_GENI_BYTE_GRAN 0x254
#define SE_GENI_DMA_MODE_EN 0x258
#define SE_UART_TX_TRANS_CFG 0x25C
#define SE_GENI_TX_PACKING_CFG0 0x260
#define SE_GENI_TX_PACKING_CFG1 0x264
#define SE_UART_TX_WORD_LEN 0x268
#define SE_UART_TX_STOP_BIT_LEN 0x26C
#define SE_UART_TX_TRANS_LEN 0x270
#define SE_UART_RX_TRANS_CFG 0x280
#define SE_GENI_RX_PACKING_CFG0 0x284
#define SE_GENI_RX_PACKING_CFG1 0x288
#define SE_UART_RX_WORD_LEN 0x28C
#define SE_UART_RX_STALE_CNT 0x294
#define SE_UART_TX_PARITY_CFG 0x2A4
#define SE_UART_RX_PARITY_CFG 0x2A8
#define SE_UART_MANUAL_RFR 0x2AC
#define SE_GENI_M_CMD0 0x600
#define SE_GENI_M_CMD_CTRL 0x604
#define SE_GENI_M_IRQ_STATUS 0x610
#define SE_GENI_M_IRQ_EN 0x614
#define SE_GENI_M_IRQ_CLEAR 0x618
#define SE_GENI_S_CMD0 0x630
#define SE_GENI_S_CMD_CTRL 0x634
#define SE_GENI_S_IRQ_STATUS 0x640
#define SE_GENI_S_IRQ_EN 0x644
#define SE_GENI_S_IRQ_CLEAR 0x648
#define SE_GENI_TX_FIFO 0x700
#define SE_GENI_RX_FIFO 0x780
#define SE_GENI_TX_FIFO_STATUS 0x800
#define SE_GENI_RX_FIFO_STATUS 0x804
#define SE_GENI_TX_WATERMARK 0x80C
#define SE_GENI_RX_WATERMARK 0x810
#define SE_GENI_RX_RFR_WATERMARK 0x814
#define SE_GENI_IOS 0x908
#define SE_DMA_TX_IRQ_CLR 0xC44
#define SE_DMA_RX_IRQ_CLR 0xD44
#define SE_GSI_EVENT_EN 0xE18
#define SE_IRQ_EN 0xE1C
#define SE_HW_PARAM_0 0xE24
#define SE_HW_PARAM_1 0xE28
#define SE_DMA_GENERAL_CFG 0xE30

#define R(o) rd(SE + (o))
#define W(o, v) wr(SE + (o), (v))

/* ---------- state (bss only: no file bytes) ---------- */
static u32 g_dfs_hz[8];
static int g_dfs;          /* 1 = RCG in DFS mode (levels selected by SE_GENI_CLK_SEL) */
static u32 g_os;      /* UART oversampling: 32, or 16 when the QUP is >= 2.5 (set in geni_init) */
static u32 g_txdepth; /* words (set in geni_init) */
static u32 g_noise;   /* bytes outside an event packet */
static int g_flow;         /* 1 = CTS honoured */
static u8 g_rx[1024];      /* received bytes not yet consumed */
static unsigned g_rxn;
static u8 g_nvm[8192];
static u8 g_seg[256 + 8];
static u8 g_nvmbd[7];      /* tag 2 of the NVM, [6] = 1 when seen */

static int wait_clr(u64 pa, u32 mask, long ms)
{
	for (long i = 0; i < ms * 10; i++) {
		if (!(rd(pa) & mask))
			return 0;
		sleep_us(100);
	}
	return -1;
}

/* ---------- clocks ---------- */
static void clocks_on(void)
{
	u32 v0 = rd(GCC_VOTE1);
	wr(GCC_VOTE1, v0 | (1u << 6) | (1u << 7) | (1u << 8) | (1u << 9) | (1u << 13));
	static const u32 cb[5] = { 0x001173C0, 0x00117004, 0x00117008, 0x0011700C, 0x00117014 };
	int bad = 0;
	for (int i = 0; i < 5; i++)
		bad |= wait_clr(cb[i], 1u << 31, 50) ? (1 << i) : 0;
	lbegin();
	ls("horloges QUP0/SE3 : vote 0x5200c ");
	lx(v0, 8);
	ls(" -> ");
	lx(rd(GCC_VOTE1), 8);
	ls(" ; CBCR s3 ");
	lx(rd(cb[0]), 8);
	ls(" m_ahb ");
	lx(rd(cb[1]), 8);
	ls(" s_ahb ");
	lx(rd(cb[2]), 8);
	ls(" core ");
	lx(rd(cb[3]), 8);
	ls(" core2x ");
	lx(rd(cb[4]), 8);
	ls(bad ? " : ARRETEE(S) (bit31)" : " : toutes en marche");
	lend();

	u32 dfsr = rd(GCC_S3_RCG + 0x14);
	g_dfs = (dfsr & 1) && dfsr != 0xdeadbeef;
	lbegin();
	ls("RCG SE3 : CMD ");
	lx(rd(GCC_S3_RCG), 8);
	ls(" CFG ");
	lx(rd(GCC_S3_RCG + 4), 8);
	ls(" DFSR ");
	lx(dfsr, 8);
	ls(g_dfs ? " (DFS)" : " (sans DFS)");
	if (g_dfs) {
		ls(" niveaux :");
		for (int l = 0; l < 8; l++) {
			u32 cfg = rd(GCC_S3_RCG + 0x1c + 4 * l);
			u32 src = (cfg >> 8) & 7, div = cfg & 0x1f, mode = (cfg >> 12) & 3;
			u64 hz = src == 0 ? 19200000ULL : src == 1 ? 600000000ULL : src == 6 ? 300000000ULL : 0;
			if (div)
				hz = hz * 2 / (div + 1);
			if (mode) {
				u32 m = rd(GCC_S3_RCG + 0x5c + 4 * l) & 0xffff;
				u32 n = (~rd(GCC_S3_RCG + 0x9c + 4 * l) & 0xffff) + m;
				hz = n ? hz * m / n : 0;
			}
			g_dfs_hz[l] = (u32)hz;
			ls(" ");
			ld(l);
			ls(":");
			ld((long)hz);
		}
	}
	lend();
	if (!g_dfs) {
		/* program 7.3728 MHz (GPLL0_OUT_EVEN 300 MHz * 384/15625, ftbl_gcc_qupv3_wrap0_s0_clk_src) */
		wr(GCC_S3_RCG + 4, 0x2601);
		wr(GCC_S3_RCG + 8, 0x0180);
		wr(GCC_S3_RCG + 0xc, 0xC476);
		wr(GCC_S3_RCG + 0x10, 0xC2F6);
		wr(GCC_S3_RCG, rd(GCC_S3_RCG) | 1);
		int t = wait_clr(GCC_S3_RCG, 1, 5);
		g_dfs_hz[0] = 7372800;
		lbegin();
		ls("RCG SE3 programme a 7372800 Hz : UPDATE ");
		ls(t ? "PAS ACQUITTE" : "ok");
		lend();
	}
}

/* ---------- pins ---------- */
static void pins_qup03(void)
{
	/* FUNC_SEL [5:2] = 1 (qup03), 2 mA, pulls of the DT: 38 CTS none, 39 RTS down, 40 TX up, 41 RX none */
	static const u32 cfg[4] = { 0x004, 0x005, 0x007, 0x004 };
	u32 before[4];
	for (int i = 0; i < 4; i++) {
		before[i] = rd(TLMM_GPIO(38 + i));
		wr(TLMM_GPIO(38 + i), cfg[i]);
	}
	lbegin();
	ls("broches gpio38-41 (CTS RTS TX RX) : avant");
	for (int i = 0; i < 4; i++) {
		ls(" ");
		lx(before[i], 3);
	}
	ls(" apres");
	for (int i = 0; i < 4; i++) {
		ls(" ");
		lx(rd(TLMM_GPIO(38 + i)), 3);
	}
	ls(" niveaux");
	for (int i = 0; i < 4; i++) {
		ls(" ");
		ld(rd(TLMM_GPIO(38 + i) + 4) & 1);
	}
	lend();
}

/* ---------- GENI UART ---------- */
static int set_baud(u32 baud)
{
	u32 want = baud * g_os;
	int best = -1;
	u32 bdiv = 0, berr = 0xffffffff;
	int nlev = g_dfs ? 8 : 1;
	for (int l = 0; l < nlev; l++) {
		u32 hz = g_dfs_hz[l];
		if (!hz || hz < want)
			continue;
		u32 div = (hz + want / 2) / want;
		if (div < 1 || div > 4095)
			continue;
		u32 got = hz / div;
		u32 err = got > baud * g_os ? got - want : want - got;
		err = (u32)((u64)err * 10000 / want); /* 1/100 % */
		if (err < berr) {
			berr = err, best = l, bdiv = div;
			if (!err)
				break;
		}
	}
	lbegin();
	ls("debit ");
	ld(baud);
	if (best < 0 || berr > 200) {
		ls(" : aucun niveau d horloge ne convient (meilleure erreur ");
		ld(berr);
		ls(" / 10000)");
		lend();
		return -1;
	}
	W(SE_GENI_CLK_SEL, (u32)best & 7);
	u32 v = 1u | (bdiv << 4);
	W(GENI_SER_M_CLK_CFG, v);
	W(GENI_SER_S_CLK_CFG, v);
	ls(" : niveau ");
	ld(best);
	ls(" (");
	ld(g_dfs_hz[best]);
	ls(" Hz) div ");
	ld(bdiv);
	ls(" sur-ech ");
	ld(g_os);
	ls(" erreur ");
	ld(berr);
	ls("/10000");
	lend();
	return 0;
}

static void flow(int on)
{
	if (on) {
		W(SE_UART_TX_TRANS_CFG, 0); /* CTS honoured */
		W(SE_UART_MANUAL_RFR, 0);   /* RFR (our RTS) by hardware */
	} else {
		W(SE_UART_TX_TRANS_CFG, 1u << 1); /* UART_CTS_MASK: CTS ignored */
		W(SE_UART_MANUAL_RFR, 1u << 31);
		sleep_us(10);
		W(SE_UART_MANUAL_RFR, (1u << 31) | (1u << 1)); /* RTS not ready */
	}
	g_flow = on;
}

static void rx_start(void)
{
	if (!(R(SE_GENI_STATUS) & (1u << 12)))
		W(SE_GENI_S_CMD0, 1u << 27); /* UART_START_READ */
}

static void rx_stop(void)
{
	if (R(SE_GENI_STATUS) & (1u << 12)) {
		W(SE_GENI_S_CMD_CTRL, 1u << 2); /* cancel */
		wait_clr(SE + SE_GENI_STATUS, 1u << 12, 20);
		if (R(SE_GENI_STATUS) & (1u << 12)) {
			W(SE_GENI_S_CMD_CTRL, 1u << 1); /* abort */
			wait_clr(SE + SE_GENI_S_CMD_CTRL, 1u << 1, 20);
			W(SE_GENI_S_IRQ_CLEAR, (1u << 0) | (1u << 5));
			W(GENI_FORCE_DEFAULT, 1);
		}
	}
	/* drop what is left in the RX FIFO */
	for (int i = 0; i < 64 && (R(SE_GENI_RX_FIFO_STATUS) & 0x1ffffff); i++)
		(void)R(SE_GENI_RX_FIFO);
	W(SE_GENI_S_IRQ_CLEAR, 0xffffffff);
}

static int geni_init(void)
{
	u32 fw = R(GENI_FW_REVISION_RO), ver = rd(QUP0_HW_VER);
	u32 p0 = R(SE_HW_PARAM_0), p1 = R(SE_HW_PARAM_1), st = R(SE_GENI_STATUS);
	u32 proto = (fw >> 8) & 0xff;
	g_os = 32, g_txdepth = 16;
	if (ver != 0xdeadbeef && ver >= 0x20050000)
		g_os = 16;
	u32 txd = (p0 >> 16) & 0x3f, rxd = (p1 >> 16) & 0x3f;
	if (txd >= 4)
		g_txdepth = txd;
	lbegin();
	ls("SE3 0x88c000 : fw ");
	lx(fw, 4);
	ls(" proto ");
	ld(proto);
	ls(proto == 2 ? " (UART)" : " (PAS UART)");
	ls(" ; QUP0 version ");
	lx(ver, 8);
	ls(" -> sur-echantillonnage ");
	ld(g_os);
	ls(" ; FIFO tx ");
	ld(txd);
	ls(" rx ");
	ld(rxd);
	ls(" mots ; statut ");
	lx(st, 8);
	lend();
	if (proto != 2 || fw == 0xdeadbeef)
		return -1;

	if (st & 1u) { /* an M command left running */
		W(SE_GENI_M_CMD_CTRL, 1u << 1);
		wait_clr(SE + SE_GENI_STATUS, 1u, 20);
	}
	rx_stop();
	/* geni_se_init(rx_wm 2, rx_rfr depth-2), FIFO mode; the SE's IRQ line stays OFF (SE_IRQ_EN 0): polled */
	W(SE_GSI_EVENT_EN, 0);
	W(SE_GENI_M_IRQ_CLEAR, 0xffffffff);
	W(SE_GENI_S_IRQ_CLEAR, 0xffffffff);
	W(SE_DMA_TX_IRQ_CLR, 0xffffffff);
	W(SE_DMA_RX_IRQ_CLR, 0xffffffff);
	W(SE_IRQ_EN, 0);
	W(GENI_CGC_CTRL, R(GENI_CGC_CTRL) | 0x7f);
	W(SE_DMA_GENERAL_CFG, R(SE_DMA_GENERAL_CFG) | 0xf);
	W(GENI_OUTPUT_CTRL, 0x7f);
	W(GENI_FORCE_DEFAULT, 1);
	W(SE_GENI_DMA_MODE_EN, R(SE_GENI_DMA_MODE_EN) & ~1u);
	W(SE_GENI_RX_WATERMARK, 2);
	W(SE_GENI_RX_RFR_WATERMARK, (rxd >= 4 ? rxd : 16) - 2);
	W(SE_GENI_M_IRQ_EN, R(SE_GENI_M_IRQ_EN) | 0x33C0007E);
	W(SE_GENI_S_IRQ_EN, R(SE_GENI_S_IRQ_EN) | 0x03003E3E);
	/* packing: 8 bits x 4 per FIFO word, LSB first (geni_se_config_packing(8, 4, false)) */
	W(SE_GENI_TX_PACKING_CFG0, 0x0004380E);
	W(SE_GENI_TX_PACKING_CFG1, 0x000C3E0E);
	W(SE_GENI_RX_PACKING_CFG0, 0x0004380E);
	W(SE_GENI_RX_PACKING_CFG1, 0x000C3E0E);
	W(SE_GENI_BYTE_GRAN, 0);
	/* 8N1, no loopback, stale = 16 characters of 10 bits */
	W(SE_UART_LOOPBACK_CFG, 0);
	W(SE_UART_RX_TRANS_CFG, 0);
	W(SE_UART_TX_PARITY_CFG, 0);
	W(SE_UART_RX_PARITY_CFG, 0);
	W(SE_UART_TX_WORD_LEN, 8);
	W(SE_UART_RX_WORD_LEN, 8);
	W(SE_UART_TX_STOP_BIT_LEN, 0);
	W(SE_UART_RX_STALE_CNT, 160);
	W(SE_GENI_TX_WATERMARK, 0);
	flow(0);
	return 0;
}

/* send n bytes; 0 = sent, -1 = stuck (logged) */
static int tx(const u8 *b, unsigned n, long ms)
{
	if (wait_clr(SE + SE_GENI_STATUS, 1u, 50)) {
		W(SE_GENI_M_CMD_CTRL, 1u << 1);
		wait_clr(SE + SE_GENI_STATUS, 1u, 20);
	}
	W(SE_GENI_M_IRQ_CLEAR, 0xffffffff);
	W(SE_UART_TX_TRANS_LEN, n);
	W(SE_GENI_M_CMD0, 1u << 27); /* UART_START_TX */
	unsigned i = 0;
	long spin = 0, lim = ms * 10;
	while (i < n) {
		u32 wc = R(SE_GENI_TX_FIFO_STATUS) & 0x0fffffff;
		if (wc + 1 < g_txdepth) {
			u32 w = 0;
			for (unsigned k = 0; k < 4 && i + k < n; k++)
				w |= (u32)b[i + k] << (8 * k);
			W(SE_GENI_TX_FIFO, w);
			i += 4;
			continue;
		}
		if (++spin > lim)
			break;
		sleep_us(100);
	}
	while (i >= n && (R(SE_GENI_STATUS) & 1u) && ++spin <= lim)
		sleep_us(100);
	if (spin > lim) {
		lbegin();
		ls("emission bloquee (");
		ld(n);
		ls(" o, flux ");
		ls(g_flow ? "CTS" : "libre");
		ls(") : statut ");
		lx(R(SE_GENI_STATUS), 8);
		ls(" TX_FIFO ");
		lx(R(SE_GENI_TX_FIFO_STATUS), 8);
		ls(" M_IRQ ");
		lx(R(SE_GENI_M_IRQ_STATUS), 8);
		ls(" IOS ");
		lx(R(SE_GENI_IOS), 2);
		ls(" (bit1 = CTS haut = puce pas prete)");
		lend();
		W(SE_GENI_M_CMD_CTRL, 1u << 1);
		wait_clr(SE + SE_GENI_STATUS, 1u, 20);
		W(SE_GENI_M_IRQ_CLEAR, 0xffffffff);
		return -1;
	}
	W(SE_GENI_M_IRQ_CLEAR, 0xffffffff);
	return 0;
}

/* pull whatever the RX FIFO holds into g_rx */
static void rx_poll(void)
{
	rx_start();
	u32 st = R(SE_GENI_RX_FIFO_STATUS);
	if (st == 0xdeadbeef)
		return;
	u32 wc = st & 0x1ffffff;
	if (!wc)
		return;
	u32 lbv = (st >> 28) & 7;
	for (u32 i = 0; i < wc; i++) {
		u32 w = R(SE_GENI_RX_FIFO);
		u32 nb = 4;
		if (i == wc - 1 && (st & (1u << 31)) && lbv)
			nb = lbv;
		for (u32 k = 0; k < nb; k++)
			if (g_rxn < sizeof(g_rx))
				g_rx[g_rxn++] = (u8)(w >> (8 * k));
	}
	W(SE_GENI_S_IRQ_CLEAR, R(SE_GENI_S_IRQ_STATUS));
}

static void rx_drop(unsigned n)
{
	if (n >= g_rxn) {
		g_rxn = 0;
		return;
	}
	for (unsigned i = n; i < g_rxn; i++)
		g_rx[i - n] = g_rx[i];
	g_rxn -= n;
}

/* one H4 event: ev[0] = code, ev[1] = length, ev[2..] = parameters. 0 = ok, -1 = timeout */
static int read_event(u8 *ev, long ms)
{
	for (long t = 0; t <= ms * 5; t++) {
		rx_poll();
		/* skip anything that is not an event packet indicator (IBS bytes 0xfc/0xfd/0xfe, noise) */
		while (g_rxn && g_rx[0] != 0x04) {
			if (g_noise++ < 12) {
				lbegin();
				ls("octet hors paquet ");
				lx(g_rx[0], 2);
				lend();
			}
			rx_drop(1);
		}
		if (g_rxn >= 3 && g_rxn >= 3u + g_rx[2]) {
			unsigned len = g_rx[2];
			for (unsigned i = 0; i < 2u + len; i++)
				ev[i] = g_rx[1 + i];
			rx_drop(3 + len);
			return 0;
		}
		sleep_us(200);
	}
	return -1;
}

static int cmd(u16 op, const u8 *p, unsigned plen)
{
	u8 *b = g_seg;
	b[0] = 0x01, b[1] = (u8)op, b[2] = (u8)(op >> 8), b[3] = (u8)plen;
	for (unsigned i = 0; i < plen; i++)
		b[4 + i] = p[i];
	return tx(b, 4 + plen, 500);
}

/* send a command, wait for its Command Complete (or any event when want_vse) */
static int cmd_cc(u16 op, const u8 *p, unsigned plen, u8 *ev, long ms, const char *what, int vse_ok)
{
	if (cmd(op, p, plen)) {
		lbegin();
		ls(what);
		ls(" : commande non envoyee");
		lend();
		return -1;
	}
	for (int k = 0; k < 4; k++) {
		if (read_event(ev, ms)) {
			lbegin();
			ls(what);
			ls(" : AUCUNE REPONSE en ");
			ld(ms);
			ls(" ms (IOS ");
			lx(R(SE_GENI_IOS), 2);
			ls(", RX_FIFO ");
			lx(R(SE_GENI_RX_FIFO_STATUS), 8);
			ls(")");
			lend();
			return -1;
		}
		lbegin();
		ls(what);
		ls(" <-");
		lbytes(ev, 2u + ev[1]);
		lend();
		if (ev[0] == 0x0e && ev[1] >= 3 && ev[3] == (u8)op && ev[4] == (u8)(op >> 8))
			return 0;
		if (ev[0] == 0x0f && ev[1] >= 4 && ev[4] == (u8)op && ev[5] == (u8)(op >> 8) && ev[2] != 0)
			return -1; /* Command Status with an error */
		if (ev[0] == 0xff && vse_ok) /* vendor event (WCN3990 answers 0xFC00 with it) */
			return 1;
	}
	return -1;
}

/* ---------- boot-args ---------- */
static char g_args[1024];
static int same(const char *a, const char *b, size_t n)
{
	for (size_t i = 0; i < n; i++)
		if (a[i] != b[i])
			return 0;
	return 1;
}
static long arg_num(const char *key, long def)
{
	size_t kl = slen(key);
	for (size_t i = 0; g_args[i]; i++) {
		if ((i == 0 || g_args[i - 1] == ' ') && same(g_args + i, key, kl) && g_args[i + kl] == '=') {
			long v = 0;
			const char *s = g_args + i + kl + 1;
			if (*s < '0' || *s > '9')
				return def;
			while (*s >= '0' && *s <= '9')
				v = v * 10 + (*s++ - '0');
			return v;
		}
	}
	return def;
}

/* ---------- firmware (rampatch TLV + NVM), streamed in segments of <= 243 bytes as btqca.c ---------- */
static long fw_open(const char *path)
{
	return sc6(SYS_open, (long)path, O_RDONLY, 0, 0, 0, 0);
}

static int seg_send(const u8 *d, unsigned n, int wait_vse, int wait_cc, const char *what, unsigned idx)
{
	u8 p[2 + 243], ev[260];
	p[0] = 0x1E, p[1] = (u8)n;
	for (unsigned i = 0; i < n; i++)
		p[2 + i] = d[i];
	if (cmd(0xFC00, p, 2 + n))
		return -1;
	int got_vse = !wait_vse, got_cc = !wait_cc;
	while (!got_vse || !got_cc) {
		if (read_event(ev, got_vse ? 100 : 2000)) {
			if (got_vse) /* the CC did not come: btqca waits for the VSE only */
				return 0;
			lbegin();
			ls(what);
			ls(" segment ");
			ld(idx);
			ls(" : pas d acquittement");
			lend();
			return -1;
		}
		if (ev[0] == 0xff && ev[1] >= 3 && ev[2] == 0x00 && ev[3] == 0x04) {
			if (ev[4] != 0) {
				lbegin();
				ls(what);
				ls(" segment ");
				ld(idx);
				ls(" refuse : code ");
				lx(ev[4], 2);
				lend();
				return -1;
			}
			got_vse = 1;
		} else if (ev[0] == 0x0e && ev[1] >= 4 && ev[3] == 0x00 && ev[4] == 0xFC) {
			got_cc = 1;
		} else {
			lbegin();
			ls(what);
			ls(" evenement inattendu");
			lbytes(ev, 2u + ev[1]);
			lend();
		}
	}
	return 0;
}

static int send_patch(const char *path)
{
	long fd = fw_open(path);
	if (fd < 0) {
		lbegin();
		ls("firmware absent : ");
		ls(path);
		ls(" (telechargement saute, la puce reste sur sa ROM)");
		lend();
		return 1;
	}
	u8 hdr[16];
	long n = sc6(SYS_read, fd, (long)hdr, 16, 0, 0, 0);
	if (n != 16 || hdr[0] != 1) {
		say("rampatch : en-tete TLV illisible (type != 1)");
		sc6(SYS_close, fd, 0, 0, 0, 0, 0);
		return -1;
	}
	u32 total = (u32)hdr[1] | (u32)hdr[2] << 8 | (u32)hdr[3] << 16;
	u32 mode = hdr[14]; /* tlv_type_patch.download_mode */
	int vse = !(mode == 1 || mode == 3), cc = !(mode == 2 || mode == 3);
	lbegin();
	ls("rampatch ");
	ls(path);
	ls(" : ");
	ld(total + 4);
	ls(" o, mode d acquittement ");
	ld(mode);
	lend();
	/* rewind: btqca sends the whole file, header included */
	sc6(SYS_close, fd, 0, 0, 0, 0, 0);
	fd = fw_open(path);
	unsigned idx = 0, sent = 0, size = total + 4;
	while (sent < size) {
		unsigned want = size - sent > 243 ? 243 : size - sent;
		long r = sc6(SYS_read, fd, (long)g_seg + 8, want, 0, 0, 0);
		if (r != (long)want) {
			say("rampatch : lecture courte");
			sc6(SYS_close, fd, 0, 0, 0, 0, 0);
			return -1;
		}
		u8 d[243];
		for (unsigned i = 0; i < want; i++)
			d[i] = g_seg[8 + i];
		int last = sent + want >= size;
		if (seg_send(d, want, vse || last, cc && !last ? cc : 0, "rampatch", idx)) {
			sc6(SYS_close, fd, 0, 0, 0, 0, 0);
			return -1;
		}
		sent += want, idx++;
	}
	sc6(SYS_close, fd, 0, 0, 0, 0, 0);
	lbegin();
	ls("rampatch envoye : ");
	ld(idx);
	ls(" segments");
	lend();
	return 0;
}

static int send_nvm(const char *path)
{
	long fd = fw_open(path);
	if (fd < 0) {
		lbegin();
		ls("NVM absent : ");
		ls(path);
		lend();
		return 1;
	}
	long n = sc6(SYS_read, fd, (long)g_nvm, sizeof(g_nvm), 0, 0, 0);
	sc6(SYS_close, fd, 0, 0, 0, 0, 0);
	if (n < 8 || (g_nvm[0] != 2 && g_nvm[0] != 4)) {
		say("NVM : en-tete TLV illisible (type ni 2 ni 4)");
		return -1;
	}
	/* btqca qca_tlv_check_data: a type 4 header encloses several tag sets (crnv21.bin of the ROM: set type 2 of
	 * 3627 o with tags 2/17/27, then set type 3 of 1071 o); the whole file is sent, tags are patched in place.
	 * Tag 17 (HCI): byte 0 bit 7 = software in-band sleep (0x82 in the file), which this daemon does not answer ->
	 * OFF; byte 2 = UART speed after the download (0x11 = 3.2 Mbit/s in the file) -> 115200 (code 0), the speed we
	 * stay at. Tag 27 bit 0 = deep sleep (on in the file) -> OFF for this first step. Tag 2 = BD address. */
	u32 o = 4, oend = 4 + ((u32)g_nvm[1] | (u32)g_nvm[2] << 8 | (u32)g_nvm[3] << 16);
	if (oend > (u32)n)
		oend = (u32)n;
	if (g_nvm[0] == 2)
		o = 0; /* a single set: the file header is the set header */
	while (o + 4 <= oend) {
		u32 st = g_nvm[o], sl = (u32)g_nvm[o + 1] | (u32)g_nvm[o + 2] << 8 | (u32)g_nvm[o + 3] << 16;
		u32 i = o + 4, end = o + 4 + sl;
		if (end > oend)
			end = oend;
		lbegin();
		ls("NVM jeu type ");
		ld(st);
		ls(" : ");
		ld(sl);
		ls(" o");
		lend();
		while (i + 12 <= end) {
			u32 tag = g_nvm[i] | (u32)g_nvm[i + 1] << 8, tl = g_nvm[i + 2] | (u32)g_nvm[i + 3] << 8;
			u8 *d = g_nvm + i + 12;
			if (i + 12 + tl > end)
				break;
			if (tag == 17 && tl >= 3) {
				lbegin();
				ls("NVM tag 17 (HCI) : ");
				lx(d[0], 2);
				ls(" ");
				lx(d[2], 2);
				d[0] &= 0x7f;
				d[2] = 0x00;
				ls(" -> ");
				lx(d[0], 2);
				ls(" ");
				lx(d[2], 2);
				ls(" (IBS coupe, 115200 apres chargement)");
				lend();
			} else if (tag == 27 && tl >= 1) {
				lbegin();
				ls("NVM tag 27 (sommeil profond) : ");
				lx(d[0], 2);
				d[0] &= 0xfe;
				ls(" -> ");
				lx(d[0], 2);
				lend();
			} else if (tag == 2 && tl >= 6) {
				for (int k = 0; k < 6; k++)
					g_nvmbd[k] = d[k];
				g_nvmbd[6] = 1;
				lbegin();
				ls("NVM tag 2 (adresse BD par defaut) :");
				lbytes(d, 6);
				lend();
			}
			i += 12 + tl;
		}
		o = o + 4 + sl;
	}
	unsigned idx = 0;
	for (long s = 0; s < n; s += 243, idx++) {
		unsigned want = n - s > 243 ? 243 : (unsigned)(n - s);
		if (seg_send(g_nvm + s, want, 1, 1, "NVM", idx))
			return -1;
	}
	lbegin();
	ls("NVM envoye : ");
	ld(n);
	ls(" o, ");
	ld(idx);
	ls(" segments");
	lend();
	return 0;
}

/* ---------- main ---------- */
int main(int argc, char **argv)
{
	(void)argc, (void)argv;
	long cfd = sc6(SYS_open, (long)"/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK, 0, 0, 0, 0);
	g_cons = cfd >= 0 ? cfd + 1 : 0;
	size_t al = sizeof(g_args) - 1;
	if (sc6(SYS_sysctlbyname, (long)"kern.bootargs", 13, (long)g_args, (long)&al, 0, 0) < 0)
		g_args[0] = 0;
	long en = arg_num("davincibt", 1), delay = arg_num("davincibtdelay", 30);
	long usefw = arg_num("davincibtfw", 1), hciflow = arg_num("davincibtflow", 1);
	lbegin();
	ls("btd davinci 1 (WCN3990 par UART QUP0 SE3) : davincibt=");
	ld(en);
	ls(", depart dans ");
	ld(delay);
	ls(" s");
	lend();
	if (!en)
		return 0;
	if (delay > 0)
		sleep_ms(delay * 1000);

	g_pm = sc6(SYS_open, (long)"/dev/pmem", O_RDWR, 0, 0, 0, 0);
	if (g_pm < 0) {
		lbegin();
		ls("/dev/pmem : erreur ");
		ld(-g_pm);
		ls(" (sweetpmem=1, root) : ETAPE 1 ECHEC");
		lend();
		return 1;
	}

	/* 1. rails (bt_wcn3990 of davinci-miui.dts): io ldoa10 1.70-1.90 V (rail 1.72-1.832 V), core ldoc2
	 *    1.245-1.35 V (wland: 1304 mV), pa ldoc10 3.2-3.4 V (wland: 3304 mV), xtal ldoc1 1.7-1.9 V (wland: 1800) */
	{
		static const char names[4][8] = { "ldoa10", "ldoc1", "ldoc2", "ldoc10" };
		static const u32 mv[4] = { 1800, 1800, 1304, 3304 };
		lbegin();
		ls("alimentations :");
		for (int i = 0; i < 4; i++) {
			long rc = rpmh_ldo(names[i], mv[i]);
			ls(" ");
			ls(names[i]);
			ls(" ");
			ld(mv[i]);
			ls(" mV -> ");
			ld(rc);
		}
		lend();
		sleep_ms(20);
	}
	/* 2-3. clocks, pins */
	clocks_on();
	pins_qup03();
	/* 4. UART */
	if (geni_init()) {
		say("SE3 n est pas un UART utilisable : ETAPE 1 ECHEC (UART)");
		return 1;
	}
	/* 5. power pulses (hci_qca.c qca_regulator_init: off pulse 0xC0 at 2400, on pulse 0xFC at 115200,
	 *    flow control off while sending, 100 ms for the controller to boot) */
	{
		u8 off = 0xC0, on = 0xFC;
		lbegin();
		ls("avant impulsions : IOS ");
		lx(R(SE_GENI_IOS), 2);
		lend();
		if (set_baud(2400) || tx(&off, 1, 100)) {
			say("impulsion d arret 0xC0 @2400 : ECHEC");
		} else {
			say("impulsion d arret 0xC0 @2400 envoyee");
		}
		sleep_ms(10);
		if (set_baud(115200) || tx(&on, 1, 100)) {
			say("impulsion de marche 0xFC @115200 : ECHEC : ETAPE 1 ECHEC (UART)");
			return 1;
		}
		sleep_ms(100);
		lbegin();
		ls("impulsion de marche 0xFC @115200 envoyee ; IOS ");
		lx(R(SE_GENI_IOS), 2);
		ls(" (bit1 = CTS : 0 = la puce accepte)");
		lend();
	}
	rx_stop();
	flow(hciflow ? 1 : 0);
	g_rxn = 0;
	rx_start();

	/* 6a. SoC version (btqca qca_read_soc_version: 0xFC00 / EDL_PATCH_VER_REQ_CMD 0x19 -> vendor event) */
	u8 ev[260];
	u8 vreq = 0x19;
	int r = cmd_cc(0xFC00, &vreq, 1, ev, 1000, "version SoC", 1);
	if (r < 0 && g_flow) {
		say("nouvel essai CTS ignore");
		flow(0);
		g_rxn = 0;
		r = cmd_cc(0xFC00, &vreq, 1, ev, 1000, "version SoC", 1);
	}
	u32 rom = 0;
	if (r == 1 && ev[1] >= 14 && ev[2] == 0x00 && ev[3] == 0x02) {
		u8 *v = ev + 4;
		u32 prod = v[0] | v[1] << 8 | (u32)v[2] << 16 | (u32)v[3] << 24;
		u32 patch = v[4] | v[5] << 8;
		rom = v[6] | v[7] << 8;
		u32 soc = v[8] | v[9] << 8 | (u32)v[10] << 16 | (u32)v[11] << 24;
		u32 sv = (soc << 16) | rom;
		u32 fv = ((sv & 0xf00) >> 4) | (sv & 0xf);
		rom = fv;
		lbegin();
		ls("PUCE REPOND : produit ");
		lx(prod, 8);
		ls(" patch ");
		lx(patch, 4);
		ls(" ROM ");
		lx(v[6] | v[7] << 8, 4);
		ls(" SoC ");
		lx(soc, 8);
		ls(" -> fichiers crbtfw");
		lh(fv, 2);
		ls(".tlv / crnv");
		lh(fv, 2);
		ls(".bin");
		lend();
	} else if (r < 0) {
		say("la puce ne repond pas a la demande de version : ETAPE 1 ECHEC (HCI)");
		return 1;
	}

	/* 6b. firmware, when Martin's files are there */
	if (usefw && rom) {
		char p1[64], p2[64];
		const char *base = "/private/var/local/fw/bt/crbtfw";
		unsigned k = 0;
		for (; base[k]; k++)
			p1[k] = base[k];
		p1[k++] = "0123456789abcdef"[(rom >> 4) & 0xf];
		p1[k++] = "0123456789abcdef"[rom & 0xf];
		p1[k++] = '.', p1[k++] = 't', p1[k++] = 'l', p1[k++] = 'v', p1[k] = 0;
		base = "/private/var/local/fw/bt/crnv";
		for (k = 0; base[k]; k++)
			p2[k] = base[k];
		p2[k++] = "0123456789abcdef"[(rom >> 4) & 0xf];
		p2[k++] = "0123456789abcdef"[rom & 0xf];
		p2[k++] = '.', p2[k++] = 'b', p2[k++] = 'i', p2[k++] = 'n', p2[k] = 0;
		int pr = send_patch(p1);
		if (pr == 0) {
			sleep_ms(10);
			if (send_nvm(p2) < 0)
				say("NVM : ECHEC (on continue sur la ROM + rampatch)");
			sleep_ms(10);
		} else if (pr < 0) {
			say("rampatch : ECHEC (on continue sur la ROM)");
		}
	}

	/* 6c. HCI_Reset, Read_Local_Version_Information, Read_BD_ADDR */
	int ok = 1;
	g_rxn = 0;
	if (cmd_cc(0x0C03, 0, 0, ev, 2000, "HCI_Reset", 0) != 0 || ev[5] != 0) {
		say("HCI_Reset sans Command Complete OK");
		ok = 0;
	} else {
		say("HCI_Reset : OK (statut 0x00)");
	}
	if (cmd_cc(0x1001, 0, 0, ev, 1000, "version locale", 0) == 0 && ev[1] >= 12 && ev[5] == 0) {
		lbegin();
		ls("VERSION LOCALE : HCI ");
		ld(ev[6]);
		ls(" rev ");
		lx(ev[7] | ev[8] << 8, 4);
		ls(" LMP ");
		ld(ev[9]);
		ls(" fabricant ");
		lx(ev[10] | ev[11] << 8, 4);
		ls(ev[10] == 0x1d && ev[11] == 0 ? " (Qualcomm)" : "");
		ls(" sous-version ");
		lx(ev[12] | ev[13] << 8, 4);
		lend();
	} else {
		ok = 0;
	}
	if (cmd_cc(0x1009, 0, 0, ev, 1000, "adresse BD", 0) == 0 && ev[1] >= 10 && ev[5] == 0) {
		lbegin();
		ls("BD_ADDR ");
		for (int i = 5; i >= 0; i--) {
			lh(ev[6 + i], 2);
			if (i)
				ls(":");
		}
		int same_nvm = g_nvmbd[6];
		for (int k = 0; k < 6; k++)
			if (ev[6 + k] != g_nvmbd[k])
				same_nvm = 0;
		ls(same_nvm ? " (= adresse par defaut du NVM : la vraie est dans persist, a poser par 0xFC14 plus tard)" : "");
		lend();
	} else {
		ok = 0;
	}
	say(ok ? "ETAPE 1 OK : puce alimentee, UART, HCI_Reset, version et adresse lues (la puce reste allumee)"
	       : "ETAPE 1 PARTIELLE : la puce repond mais une commande HCI a echoue (voir lignes ci-dessus)");
	return 0;
}
