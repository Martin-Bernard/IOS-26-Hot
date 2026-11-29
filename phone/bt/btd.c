/*
 * btd — Bluetooth on the Xiaomi Mi 9T "davinci" (SM7150 + WCN3990), userland, like wland. Version 9.
 *
 * What it does, once per boot (launchd job org.iosonpixel.btd, KeepAlive false), every step logged as a
 * "BT: ..." line on /dev/console (kernel journal, disk journal, netlog) and on stdout (/var/local/btd.log):
 *   1. RPMh votes for the 4 WCN3990 BT rails of the ROM's DT (bt_wcn3990: vdd-io ldoa10, vdd-core ldoc2,
 *      vdd-pa ldoc10, vdd-xtal ldoc1 ; ldoc1/2/10 carry the same values as wland's WLAN votes);
 *   2. GCC votes for QUPv3 wrapper 0 + SE3 clocks (0x15200c bits 6,7,8,9,13), SE3 RCG programmed per speed;
 *   3. TLMM gpio38..41 to function qup03 (CTS, RTS, TX, RX), as the DT's qupv3_se3_4uart pins;
 *   4. GENI SE3 (0x88c000) as a UART in FIFO mode, polled (no IRQ line, no DMA), 8N1;
 *   5. WCN3990 power pulses (0xC0 at 2400 Bd, then 0xFC at 115200 Bd, flow control off), as hci_qca.c;
 *   6. HCI H4, in the order of Linux hci_qca.c qca_setup() for the WCN3990:
 *      SoC version (0xFC00/0x19, vendor event 0xFF) at 115200; operating speed (0xFC48, default 3 Mbit/s: RTS
 *      held, command, host switched, RTS released, the vendor event of the change dropped); rampatch
 *      crbtfwXX.tlv then NVM crnvXX.bin in segments of 243 bytes (0xFC00/0x1E) acknowledged as btqca.c does
 *      (download mode of the TLV header; an acknowledged segment = vendor event ff 03 00 04 <result> plus a
 *      Command Complete carrying a credit, opcode 0x0000 or 0xFC00); HCI_Reset; Read_Local_Version; Read_BD_ADDR.
 *      Incoming bytes go through an H4 framer (events 0x04, ACL 0x02 = the chip's debug log on handle 0x2EDC,
 *      SCO 0x03, ISO 0x05, IBS bytes 0xFC/0xFD/0xFE): nothing is parsed out of the middle of a packet.
 *   All timeouts are real time (gettimeofday), nothing sleeps in the transfer paths (a 100 us select() sleep
 *   lasted ~6 ms for this launchd job in the bt1 test: 100 ms timeouts took 3.3 s).
 *
 * Constants: davinci-miui.dts (ROM V12.1.4.0) + msm-4.14 sdmmagpie sources + Linux btqca/hci_qca/qcom_geni_serial
 * (periph/bt/CONSTANTES-BT.md on Martin's PC, every value with its source line).
 *
 * Imports NOTHING from libSystem (raw syscalls, no writable initialised data, no pointer tables); delivered in the
 * cust partition (SWEETPOV overlay, kernel 0162) with the firmware; the boot image only adds the launchd job.
 *   7. (version 3) stays alive as the HCI relay for Apple's bluetoothd: real BD_ADDR by 0xFC14, H4 served on
 *      /private/var/run/btd-hci.sock, libbtshim inserted into bluetoothd and BlueTool through kern.exec_inject
 *      (see "7. relay" below and phone/bt/btshim.c).
 *   8. (version 7) answers bluetoothd's Broadcom vendor commands WITH return parameters (vsc_retlen): a bare status
 *      made 0xFDDA's parser assert (abort, bt6); and restarts libbtshim's launch counter at every boot.
 *   9. (version 8) echoes the sub-opcode first in the answers to LE Meta 0xFCE9 / LE Meta 2 0xFD23 (bluetoothd's
 *      _BCM_SubOpcodeChecker drops the answer otherwise: BD_VSC_LE_META_ENA_FEATURES timed out, _exit(1), bt7), and
 *      keeps libbtshim's launch counter itself (number of relay clients), bluetoothd's sandbox cannot write it.
 *  10. (version 9) echoes the sub-opcode of 0xFE2C (match tables / adv buffers) and 0xFE6E (SCO buffer size) too, whose
 *      parsers read it first and want their own one back (bt8: "SubOpcode Incorrect 00000000!", status 0x65, "Failed
 *      to create Proximity Pairing Match Table"); and TRANSLATES bluetoothd's Broadcom LE scan (0xFE37 scan parameters
 *      multi-core, 0xFE29 scan enable, still answered here) into the standard LE_Set_Ext_Scan_Parameters /
 *      LE_Set_Ext_Scan_Enable sent to the chip by btd itself: bluetoothd never sends the standard ones on a "mura"
 *      chip ("Scan With New Vsc : enabled"), so the WCN3990 never scanned (bt8: 0 LE advertising reports).
 *  11. (version 10) also inserts libbtshim into Preferences (Settings): there libbtshim 10 only answers
 *      -[NRPairedDeviceRegistry isPaired] (nanoregistryd is not in our launchd.plist, the Bluetooth pane waited for
 *      it forever on the main thread: bt9) and serves the absent "bluetooth" IOService for BluetoothManager.
 *  12. (version 12) checks the ACL data path before the relay (controller local loopback, Write_Loopback_Mode: 6
 *      packets one by one then 6 in a burst, 1000 and 27 bytes, compared byte for byte, then HCI_Reset): bt11 never
 *      carried ACL data, and pairing, L2CAP, SDP and A2DP all ride on it. Connection and pairing events and commands
 *      are logged by name (CONNEXION / APPAIRAGE lines, ACL bytes, NOCP, SSP, keys, encryption in the 10 s summary)
 *      WITHOUT the peer's BD address, name, link key, PIN, passkey or numeric value (par_policy, pair_event); the
 *      Remote_Name_Request parameters and Remote_Name_Request_Complete are no longer dumped either.
 *  13. (version 13) FULL DUPLEX on the polled UART: bt12's loopback lost 1 of 6 packets sent in a burst (5/6, 1153 ms
 *      for 4 KB that take 14 ms on the wire) although the burst stayed within the chip's free ACL credits (7 x 1024,
 *      6 completed). tx() never read the RX FIFO while it sent: the looped data filled it (128 bytes), RFR held the
 *      chip, whose own buffers and CTS then stalled for ~300 ms and one looped packet never came back. tx() now drains
 *      the RX FIFO whenever the TX FIFO is full and while the last word goes out (as an IRQ/DMA driver would), counts
 *      RX FIFO overruns (S_IRQ bit 25), bytes lost by a full framing buffer and TX stalls (time beyond the wire time).
 *      The loopback check proves it in ONE boot: burst B full duplex, then a 60-packet stream that sends only on the
 *      chip's credits (Read_Buffer_Size minus packets not yet completed, given back by Number_Of_Completed_Packets,
 *      as a host does with a Broadcom), then burst A half duplex = bt12's way, last. In the relay: per-handle credit
 *      accounting of bluetoothd's ACL against Read_Buffer_Size / LE_Read_Buffer_Size (over-credit counted and logged,
 *      never seen from a correct host), and the L2CAP signalling channel decoded by name (channel requests by PSM:
 *      SDP, RFCOMM, AVDTP, AVCTP..., results), which shows where a connection stops after pairing. No address, name,
 *      key or code is logged.
 * Boot-args: davincibt=0 (do nothing), davincibtdelay=N (seconds before starting, default 30), davincibtlb=0 (no
 * ACL loopback check), davincibtfdx=0 (relay without the full duplex transmit, as btd 12),
 * davincibtrelay=0 (stop after stage 1, as btd 2), davincibtaddr=aa:bb:cc:dd:ee:ff (BD_ADDR to set),
 * davincibtfw=0 (never download the firmware), davincibtflow=0 (CTS ignored, stays at 115200),
 * davincibtbaud=N (operating speed: 115200, 921600, 1000000, 2000000, 3000000 = default, 3200000).
 */
#include <stdint.h>
#include <stddef.h>
#include <fcntl.h>
#ifdef BTD_SIM
#include <sys/ioctl.h>
#else
#include <sys/ioccom.h>
#endif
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
#define SYS_gettimeofday 116
#define SYS_sysctlbyname 274
#define MACH_swtch_pri (-59)

#ifdef BTD_SIM /* offline test harness (periph/bt/sim on Martin's PC): syscalls and MMIO simulated */
long sc6(long n, long a, long b, long c, long d, long e, long f);
#else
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
#endif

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

/* ---------- real time (gettimeofday copies out a user64_timeval; a jump of the wall clock is ignored) ---------- */
static u64 g_mono, g_last;
static u64 now_us(void)
{
	struct {
		long sec;
		int usec;
		int pad;
	} tv;
	tv.sec = 0, tv.usec = 0;
	sc6(SYS_gettimeofday, (long)&tv, 0, 0, 0, 0, 0);
	u64 t = (u64)tv.sec * 1000000ULL + (u64)tv.usec;
	if (g_last && t > g_last && t - g_last < 2000000ULL)
		g_mono += t - g_last;
	g_last = t;
	return g_mono;
}
static void yield(void)
{
	sc6(MACH_swtch_pri, 0, 0, 0, 0, 0, 0);
}
static void spin_us(long us) /* busy wait, real time (select() sleeps last >= ~6 ms for this job) */
{
	u64 end = now_us() + (u64)us;
	while (now_us() < end)
		;
}

/* ---------- state (bss only: no file bytes) ---------- */
static u32 g_dfs_hz[8];
static int g_dfs;          /* 1 = RCG in DFS mode (levels selected by SE_GENI_CLK_SEL) */
static u32 g_rcg_hz;       /* frequency programmed in the SE3 RCG (non-DFS) */
static u32 g_os;           /* UART oversampling: 32, or 16 when the QUP is >= 2.5 (set in geni_init) */
static u32 g_txdepth;      /* words (set in geni_init) */
static u32 g_rxdepth;
static u32 g_baud;         /* current host speed */
static int g_flow;         /* 1 = CTS honoured */
static u8 g_rx[8192];      /* received bytes not yet framed (btd 13: 8 KB, full duplex fills it while sending) */
static unsigned g_rxn;
static u32 g_skip;         /* payload bytes of an ACL/SCO/ISO packet still to drop */
static u32 g_noise, g_acl, g_aclbytes, g_dbg, g_ibs, g_nop, g_unexp;
static u8 g_nvm[8192];
static u8 g_tx[256 + 16];
/* btd 13: full duplex transmit (RX drained while sending), RX overruns, framing buffer losses, TX stalls */
static u32 g_fdx;          /* 0 until the firmware is in (stage 1 as btd 12), then davincibtfdx (default 1) */
static u32 g_rxovr, g_rxlost, g_txst_n, g_txst_max, g_txfdx_words;
static unsigned rx_poll(void);
static u8 g_nvmbd[7];      /* tag 2 of the NVM, [6] = 1 when seen */

static int wait_clr(u64 pa, u32 mask, long ms)
{
	u64 end = now_us() + (u64)ms * 1000;
	for (;;) {
		if (!(rd(pa) & mask))
			return 0;
		if (now_us() > end)
			return -1;
	}
}

/* ---------- clocks ---------- */
/* SE3 RCG frequencies used (ftbl_gcc_qupv3_wrap0_s0_clk_src, GPLL0_OUT_EVEN = 300 MHz, pre-div 1) */
static const u32 k_hz[6] = { 7372800, 29491200, 32000000, 64000000, 96000000, 102400000 };
static const u16 k_m[6] = { 384, 1536, 8, 16, 8, 128 };
static const u16 k_n[6] = { 15625, 15625, 75, 75, 25, 375 };

static int rcg_set(u32 hz)
{
	int k = -1;
	for (int i = 0; i < 6; i++)
		if (k_hz[i] == hz)
			k = i;
	if (k < 0)
		return -1;
	if (g_rcg_hz == hz)
		return 0;
	u32 m = k_m[k], n = k_n[k], d = n;
	if (d > 2 * (n - m))
		d = 2 * (n - m);
	if (d < m)
		d = m;
	/* CFG: SRC_SEL 6 (GPLL0_OUT_EVEN) [10:8], SRC_DIV 2*1-1 [4:0], MODE dual edge [13:12]; MND as clk-rcg2.c */
	wr(GCC_S3_RCG + 4, (6u << 8) | 1u | (2u << 12));
	wr(GCC_S3_RCG + 8, m);
	wr(GCC_S3_RCG + 0xc, ~(n - m) & 0xffff);
	wr(GCC_S3_RCG + 0x10, ~d & 0xffff);
	wr(GCC_S3_RCG, rd(GCC_S3_RCG) | 1);
	int t = wait_clr(GCC_S3_RCG, 1, 5);
	g_rcg_hz = hz;
	g_dfs_hz[0] = hz;
	if (t) {
		lbegin();
		ls("RCG SE3 ");
		ld(hz);
		ls(" Hz : UPDATE PAS ACQUITTE");
		lend();
	}
	return t;
}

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
	ls(" core ");
	lx(rd(cb[3]), 8);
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
	ls(g_dfs ? " (DFS)" : " (sans DFS : programme par btd selon le debit)");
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
	lend();
}

/* ---------- GENI UART ---------- */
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

static void rx_flush(void)
{
	rx_stop();
	g_rxn = 0, g_skip = 0;
	rx_start();
}

/* host speed: RCG frequency (non-DFS: first table entry that is an exact multiple of baud*oversampling, as
 * msm_geni_serial get_clk_cfg; DFS: closest level), SE clock divider. */
static int set_baud(u32 baud, int quiet)
{
	u32 want = baud * g_os, hz = 0, div = 0;
	int lev = 0;
	if (g_dfs) {
		u32 berr = 0xffffffff;
		for (int l = 0; l < 8; l++) {
			u32 h = g_dfs_hz[l];
			if (!h || h < want)
				continue;
			u32 dv = (h + want / 2) / want, got = h / dv;
			u32 err = got > want ? got - want : want - got;
			err = (u32)((u64)err * 10000 / want);
			if (dv >= 1 && dv <= 4095 && err < berr && err <= 200)
				berr = err, lev = l, hz = h, div = dv;
		}
	} else {
		for (int i = 0; i < 6; i++)
			if (k_hz[i] % want == 0 && k_hz[i] / want <= 4095) {
				hz = k_hz[i], div = k_hz[i] / want;
				break;
			}
	}
	if (!hz) {
		lbegin();
		ls("debit ");
		ld(baud);
		ls(" : aucune horloge ne convient");
		lend();
		return -1;
	}
	if (!g_dfs && rcg_set(hz))
		return -1;
	W(SE_GENI_CLK_SEL, (u32)lev & 7);
	u32 v = 1u | (div << 4);
	W(GENI_SER_M_CLK_CFG, v);
	W(GENI_SER_S_CLK_CFG, v);
	g_baud = baud;
	if (!quiet) {
		lbegin();
		ls("debit ");
		ld(baud);
		ls(" : horloge ");
		ld(hz);
		ls(" Hz");
		if (g_dfs) {
			ls(" (niveau DFS ");
			ld(lev);
			ls(")");
		}
		ls(" div ");
		ld(div);
		ls(" sur-ech ");
		ld(g_os);
		lend();
	}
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
		spin_us(10);
		W(SE_UART_MANUAL_RFR, (1u << 31) | (1u << 1)); /* RTS not ready */
	}
	g_flow = on;
}

static int geni_init(void)
{
	u32 fw = R(GENI_FW_REVISION_RO), ver = rd(QUP0_HW_VER);
	u32 p0 = R(SE_HW_PARAM_0), p1 = R(SE_HW_PARAM_1), st = R(SE_GENI_STATUS);
	u32 proto = (fw >> 8) & 0xff;
	g_os = 32, g_txdepth = 16, g_rxdepth = 16;
	if (ver != 0xdeadbeef && ver >= 0x20050000)
		g_os = 16;
	u32 txd = (p0 >> 16) & 0x3f, rxd = (p1 >> 16) & 0x3f;
	if (txd >= 4)
		g_txdepth = txd;
	if (rxd >= 4)
		g_rxdepth = rxd;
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
	W(SE_GENI_RX_RFR_WATERMARK, g_rxdepth - 2);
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

/* send n bytes, busy-polling the TX FIFO (no sleep: at 3 Mbit/s the 64-byte FIFO drains in 0.2 ms);
 * btd 13: with g_fdx, the RX FIFO is drained into g_rx whenever the TX FIFO is full and while the last words go out
 * (full duplex: the chip is never held by our RFR while we send, as with an IRQ/DMA UART driver);
 * 0 = sent, -1 = stuck (logged) */
static int tx(const u8 *b, unsigned n, long ms)
{
	u64 t0 = now_us();
	u64 end = t0 + (u64)ms * 1000;
	if (R(SE_GENI_STATUS) & 1u) {
		if (wait_clr(SE + SE_GENI_STATUS, 1u, ms)) {
			W(SE_GENI_M_CMD_CTRL, 1u << 1);
			wait_clr(SE + SE_GENI_STATUS, 1u, 20);
		}
	}
	W(SE_GENI_M_IRQ_CLEAR, 0xffffffff);
	W(SE_UART_TX_TRANS_LEN, n);
	W(SE_GENI_M_CMD0, 1u << 27); /* UART_START_TX */
	unsigned i = 0;
	int stuck = 0;
	while (i < n) {
		u32 wc = R(SE_GENI_TX_FIFO_STATUS) & 0x0fffffff;
		u32 room = wc + 1 < g_txdepth ? g_txdepth - 1 - wc : 0;
		if (!room) {
			if (g_fdx && (R(SE_GENI_RX_FIFO_STATUS) & 0x1ffffff)) {
				g_txfdx_words++;
				rx_poll();
			}
			if (now_us() > end) {
				stuck = 1;
				break;
			}
			continue;
		}
		while (room-- && i < n) {
			u32 w = 0;
			for (unsigned k = 0; k < 4 && i + k < n; k++)
				w |= (u32)b[i + k] << (8 * k);
			W(SE_GENI_TX_FIFO, w);
			i += 4;
		}
	}
	while (!stuck && (R(SE_GENI_STATUS) & 1u)) {
		if (g_fdx && (R(SE_GENI_RX_FIFO_STATUS) & 0x1ffffff))
			rx_poll();
		if (now_us() > end)
			stuck = 1;
	}
	if (!stuck && g_baud) { /* TX stall = time beyond the wire time (10 bits per byte) + 1 ms */
		u64 dt = now_us() - t0, wire = (u64)n * 10000000ull / g_baud;
		if (dt > wire + 1000) {
			g_txst_n++;
			if (dt - wire > g_txst_max)
				g_txst_max = (u32)(dt - wire);
		}
	}
	if (stuck) {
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

/* pull whatever the RX FIFO holds into g_rx; returns the number of bytes added */
static unsigned rx_poll(void)
{
	u32 st = R(SE_GENI_RX_FIFO_STATUS);
	if (st == 0xdeadbeef)
		return 0;
	u32 wc = st & 0x1ffffff;
	if (!wc) {
		rx_start();
		return 0;
	}
	unsigned before = g_rxn;
	u32 lbv = (st >> 28) & 7;
	for (u32 i = 0; i < wc; i++) {
		u32 w = R(SE_GENI_RX_FIFO);
		u32 nb = 4;
		if (i == wc - 1 && (st & (1u << 31)) && lbv)
			nb = lbv;
		for (u32 k = 0; k < nb; k++) {
			if (g_skip) { /* payload of a packet we drop: never stored */
				g_skip--;
				continue;
			}
			if (g_rxn < sizeof(g_rx))
				g_rx[g_rxn++] = (u8)(w >> (8 * k));
			else
				g_rxlost++; /* btd 13: counted (framing buffer full) */
		}
	}
	u32 sirq = R(SE_GENI_S_IRQ_STATUS);
	if (sirq & (1u << 25)) /* btd 13: S_RX_FIFO_WR_ERR = RX FIFO overrun (bytes lost before we read them) */
		g_rxovr++;
	W(SE_GENI_S_IRQ_CLEAR, sirq);
	rx_start();
	return g_rxn - before + 1;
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

/* btd 12: ACL path check (controller local loopback, before the relay): looped packets counted and compared */
static u16 g_lb_h;                 /* ACL handle of the loopback connection while the check runs, else 0 */
static u32 g_lb_rx, g_lb_bad, g_lb_bytes;
static u8 g_lbp[5 + 1000];
static u8 g_lb_got[84];            /* btd 13 */
static u32 g_lb_sent;              /* btd 13: packets given to the controller (credits = buffers - (sent - NOCP)) */

static u32 g_lb_big = 1000; /* min(1000, controller ACL data length) */
/* btd 13: packet numbers 0..23 = one by one + bursts (4 big + 2 x 27 bytes per 6), 24..83 = stream (all big) */
static u32 lb_len(u8 i)
{
	return i >= 24 ? g_lb_big : (i % 6) < 4 ? g_lb_big : 27u;
}

static void lb_check(const u8 *p, u32 len)
{
	g_lb_rx++;
	g_lb_bytes += len;
	if (!len || p[0] > 83 || len != lb_len(p[0])) {
		g_lb_bad++;
		return;
	}
	for (u32 k = 1; k < len; k++)
		if (p[k] != (u8)(p[0] * 7u + k)) {
			g_lb_bad++;
			return;
		}
	if (g_lb_got[p[0]] < 255)
		g_lb_got[p[0]]++; /* btd 13: intact copies per packet number */
}

/* H4 framer: 1 = one event in ev (ev[0] = code, ev[1] = length, ev[2..] = parameters), 0 = nothing complete.
 * ACL (0x02: handle 2, length 2), SCO (0x03: handle 2, length 1) and ISO (0x05) packets are skipped whole:
 * after HCI_Reset the WCN3990 sends its debug log as ACL packets on handle 0x2EDC (hci_qca.c QCA_DEBUG_HANDLE).
 * IBS bytes (0xFD wake, 0xFE sleep, 0xFC wake ack) are counted; a wake indication is acknowledged. */
static int h4_next(u8 *ev)
{
	for (;;) {
		if (!g_rxn)
			return 0;
		u8 t = g_rx[0];
		if (t == 0x04) {
			if (g_rxn < 3)
				return 0;
			unsigned need = 3u + g_rx[2];
			if (g_rxn < need)
				return 0;
			for (unsigned i = 0; i < need - 1; i++)
				ev[i] = g_rx[1 + i];
			rx_drop(need);
			return 1;
		}
		if (t == 0x02 || t == 0x05) {
			if (g_rxn < 5)
				return 0;
			u32 h = g_rx[1] | (u32)g_rx[2] << 8, len = g_rx[3] | (u32)g_rx[4] << 8;
			if (t == 0x05)
				len &= 0x3fff;
			/* btd 12: during the loopback check, the looped ACL packets are kept whole and compared */
			if (t == 0x02 && g_lb_h && (h & 0x0fff) == g_lb_h && 5 + len <= sizeof(g_rx)) {
				if (g_rxn < 5 + len)
					return 0;
				lb_check(g_rx + 5, len);
				rx_drop(5 + len);
				continue;
			}
			if ((h & 0x0fff) == 0x0edc) {
				if (!g_dbg) {
					lbegin();
					ls("journal de la puce (ACL 0x2edc, ignore) : 1er paquet ");
					ld(len);
					ls(" o :");
					lbytes(g_rx + 5, g_rxn - 5 < len ? g_rxn - 5 : len);
					lend();
				}
				g_dbg++;
			}
			g_acl++, g_aclbytes += len;
			rx_drop(5);
			if (len <= g_rxn)
				rx_drop(len);
			else {
				g_skip = len - g_rxn;
				g_rxn = 0;
			}
			continue;
		} else if (t == 0x03) {
			if (g_rxn < 4)
				return 0;
			u32 len = g_rx[3];
			g_acl++, g_aclbytes += len;
			rx_drop(4);
			if (len <= g_rxn)
				rx_drop(len);
			else {
				g_skip = len - g_rxn;
				g_rxn = 0;
			}
			continue;
		} else if (t == 0xfd || t == 0xfe || t == 0xfc) {
			g_ibs++;
			rx_drop(1);
			if (t == 0xfd) {
				u8 ack = 0xfc;
				tx(&ack, 1, 50);
			}
			continue;
		} else {
			if (g_noise++ < 8) {
				lbegin();
				ls("octet hors paquet ");
				lx(t, 2);
				lend();
			}
			rx_drop(1);
			continue;
		}
	}
}

/* one event within ms (real time). 0 = ok, -1 = timeout */
static int read_event(u8 *ev, long ms)
{
	u64 end = now_us() + (u64)ms * 1000;
	for (;;) {
		if (h4_next(ev))
			return 0;
		if (!rx_poll()) {
			if (now_us() > end)
				return h4_next(ev) ? 0 : -1;
			yield();
		}
	}
}

static int cmd(u16 op, const u8 *p, unsigned plen)
{
	u8 *b = g_tx;
	b[0] = 0x01, b[1] = (u8)op, b[2] = (u8)(op >> 8), b[3] = (u8)plen;
	for (unsigned i = 0; i < plen; i++)
		b[4 + i] = p[i];
	return tx(b, 4 + plen, 500);
}

static void log_unexp(const char *what, const u8 *ev)
{
	if (g_unexp++ < 12) {
		lbegin();
		ls(what);
		ls(" : evenement inattendu");
		lbytes(ev, 2u + ev[1]);
		lend();
	}
}

/* Command Complete with opcode 0x0000 = NOP: the controller only gives a command credit (ready again). */
static int is_nop_cc(const u8 *ev)
{
	return ev[0] == 0x0e && ev[1] >= 3 && ev[3] == 0 && ev[4] == 0;
}

/* send a command, wait (real time) for its Command Complete, skipping NOP credits and unrelated events.
 * vse_ok: a vendor event 0xFF answers it (WCN3990 answers 0xFC00/0x19 this way) -> returns 1. */
static int cmd_cc(u16 op, const u8 *p, unsigned plen, u8 *ev, long ms, const char *what, int vse_ok, int logev)
{
	if (cmd(op, p, plen)) {
		lbegin();
		ls(what);
		ls(" : commande non envoyee");
		lend();
		return -1;
	}
	u64 end = now_us() + (u64)ms * 1000;
	for (;;) {
		u64 t = now_us();
		if (t > end || read_event(ev, (long)((end - t) / 1000) + 1)) {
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
		if (is_nop_cc(ev)) {
			g_nop++;
			continue;
		}
		if (logev) {
			lbegin();
			ls(what);
			ls(" <-");
			lbytes(ev, 2u + ev[1]);
			lend();
		}
		if (ev[0] == 0x0e && ev[1] >= 3 && ev[3] == (u8)op && ev[4] == (u8)(op >> 8))
			return 0;
		if (ev[0] == 0x0f && ev[1] >= 4 && ev[4] == (u8)op && ev[5] == (u8)(op >> 8) && ev[2] != 0)
			return -1; /* Command Status with an error */
		if (ev[0] == 0xff && vse_ok)
			return 1;
		if (!logev)
			log_unexp(what, ev);
	}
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

/* ---------- power pulses, SoC version, speed ---------- */
static u32 g_romfv; /* rom version of the file names (0x21 -> crbtfw21.tlv) */

static int power_pulses(void)
{
	/* hci_qca.c qca_regulator_init: off pulse 0xC0 at 2400, on pulse 0xFC at 115200, flow control off while
	 * sending, 100 ms for the controller to boot */
	u8 off = 0xC0, on = 0xFC;
	flow(0);
	rx_stop();
	if (set_baud(2400, 0) || tx(&off, 1, 100))
		say("impulsion d arret 0xC0 @2400 : ECHEC");
	else
		say("impulsion d arret 0xC0 @2400 envoyee");
	spin_us(10000);
	if (set_baud(115200, 0) || tx(&on, 1, 100)) {
		say("impulsion de marche 0xFC @115200 : ECHEC : ETAPE 1 ECHEC (UART)");
		return -1;
	}
	spin_us(100000);
	lbegin();
	ls("impulsion de marche 0xFC @115200 envoyee ; IOS ");
	lx(R(SE_GENI_IOS), 2);
	ls(" (bit1 = CTS : 0 = la puce accepte)");
	lend();
	return 0;
}

/* btqca qca_read_soc_version: 0xFC00 / EDL_PATCH_VER_REQ_CMD 0x19 -> vendor event ff 0e 00 02 <12 bytes> */
static int soc_version(int hciflow, int quiet)
{
	u8 ev[260];
	u8 vreq = 0x19;
	rx_flush();
	flow(hciflow ? 1 : 0);
	int r = cmd_cc(0xFC00, &vreq, 1, ev, 300, "version SoC", 1, !quiet);
	if (r < 0 && g_flow) {
		say("nouvel essai CTS ignore");
		flow(0);
		rx_flush();
		r = cmd_cc(0xFC00, &vreq, 1, ev, 300, "version SoC", 1, !quiet);
	}
	if (r != 1 || ev[1] < 14 || ev[2] != 0x00 || ev[3] != 0x02)
		return -1;
	u8 *v = ev + 4;
	u32 prod = v[0] | v[1] << 8 | (u32)v[2] << 16 | (u32)v[3] << 24;
	u32 patch = v[4] | v[5] << 8;
	u32 rom = v[6] | v[7] << 8;
	u32 soc = v[8] | v[9] << 8 | (u32)v[10] << 16 | (u32)v[11] << 24;
	u32 sv = (soc << 16) | rom;
	g_romfv = ((sv & 0xf00) >> 4) | (sv & 0xf);
	/* a NOP Command Complete may follow the vendor event: take it now (short wait, real time) */
	u64 end = now_us() + 20000;
	while (now_us() < end) {
		if (h4_next(ev)) {
			if (is_nop_cc(ev) || (ev[0] == 0x0e && ev[3] == 0x00 && ev[4] == 0xfc))
				g_nop++;
			else
				log_unexp("version SoC", ev);
			break;
		}
		rx_poll();
	}
	if (quiet)
		return 0;
	lbegin();
	ls("PUCE REPOND : produit ");
	lx(prod, 8);
	ls(" patch ");
	lx(patch, 4);
	ls(" ROM ");
	lx(rom, 4);
	ls(" SoC ");
	lx(soc, 8);
	ls(" -> fichiers crbtfw");
	lh(g_romfv, 2);
	ls(".tlv / crnv");
	lh(g_romfv, 2);
	ls(".bin");
	lend();
	return 0;
}

static int baud_code(u32 baud)
{
	switch (baud) {
	case 115200: return 0x00;
	case 921600: return 0x0A;
	case 1000000: return 0x0B;
	case 2000000: return 0x0D;
	case 3000000: return 0x0E;
	case 3200000: return 0x11;
	}
	return -1;
}

/* hci_qca.c qca_set_speed(QCA_OPER_SPEED) for the WCN3990: RTS held (flow off), 01 48 FC 01 <code> sent at the old
 * speed, 1-10 ms, host switched, flow on, then the controller sends a vendor event at the NEW speed (the driver
 * drops it, QCA_DROP_VENDOR_EVENT, and fails after 100 ms without it). Then the SoC version is read again at the
 * new speed to prove the link. */
static int oper_speed(u32 baud)
{
	int code = baud_code(baud);
	if (code < 0)
		return -1;
	u64 t0 = now_us();
	flow(0);
	u8 c[5] = { 0x01, 0x48, 0xFC, 0x01, (u8)code };
	if (tx(c, 5, 100))
		return -1;
	spin_us(5000);
	rx_stop();
	if (set_baud(baud, 0))
		return -1;
	g_rxn = 0, g_skip = 0;
	rx_start();
	flow(1);
	u8 ev[260];
	int got = 0;
	u64 end = now_us() + 300000;
	while (!got && now_us() < end) {
		if (read_event(ev, 10))
			continue;
		if (ev[0] == 0xff) {
			got = 1;
			lbegin();
			ls("changement de debit 0xFC48 code ");
			lx((u32)code, 2);
			ls(" : evenement fabricant au nouveau debit <-");
			lbytes(ev, 2u + ev[1]);
			ls(" (");
			ld((long)((now_us() - t0) / 1000));
			ls(" ms)");
			lend();
		} else if (is_nop_cc(ev)) {
			g_nop++;
		} else {
			log_unexp("changement de debit", ev);
		}
	}
	if (!got) {
		lbegin();
		ls("changement de debit ");
		ld(baud);
		ls(" : pas d evenement fabricant en 300 ms");
		lend();
	}
	if (soc_version(1, 1)) {
		lbegin();
		ls("version SoC @");
		ld(baud);
		ls(" : PAS DE REPONSE");
		lend();
		return -1;
	}
	lbegin();
	ls("version SoC relue @");
	ld(baud);
	ls(" : OK, lien au nouveau debit prouve");
	lend();
	return 0;
}

/* ---------- firmware (rampatch TLV + NVM), segments of <= 243 bytes as btqca.c qca_download_firmware ---------- */
static long fw_open(const char *path)
{
	return sc6(SYS_open, (long)path, O_RDONLY, 0, 0, 0, 0);
}

/* After an acknowledged segment the WCN3990 sends the vendor event ff 03 00 04 <result> (EDL_TVL_DNLD_RES_EVT,
 * what btqca waits for) and a Command Complete giving the command credit back: opcode 0x0000 (NOP, seen in bt1)
 * or 0xFC00. Order free; the credit is waited for at most 100 ms after the vendor event. */
static u32 g_seg_vse, g_seg_cc;
static int seg_ack(int want_vse, int want_cc, const char *what, unsigned idx, long ms)
{
	u8 ev[260];
	int got_vse = !want_vse, got_cc = !want_cc;
	u64 end = now_us() + (u64)ms * 1000, cc_end = 0;
	while (!got_vse || !got_cc) {
		u64 t = now_us();
		if (got_vse) {
			if (!cc_end)
				cc_end = t + 100000;
			if (t > cc_end)
				break;
		} else if (t > end) {
			lbegin();
			ls(what);
			ls(" segment ");
			ld(idx);
			ls(" : pas d acquittement en ");
			ld(ms);
			ls(" ms");
			lend();
			return -1;
		}
		if (!h4_next(ev)) {
			if (!rx_poll())
				yield();
			continue;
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
			got_vse = 1, g_seg_vse++;
		} else if (is_nop_cc(ev)) {
			got_cc = 1, g_seg_cc++;
		} else if (ev[0] == 0x0e && ev[1] >= 3 && ev[3] == 0x00 && ev[4] == 0xFC) {
			if (ev[1] >= 4 && ev[5] != 0) {
				lbegin();
				ls(what);
				ls(" segment ");
				ld(idx);
				ls(" : Command Complete statut ");
				lx(ev[5], 2);
				lend();
				return -1;
			}
			got_cc = 1, g_seg_cc++;
		} else {
			log_unexp(what, ev);
		}
	}
	return 0;
}

static int seg_send(const u8 *d, unsigned n, int want_vse, int want_cc, const char *what, unsigned idx, long ms)
{
	u8 p[2 + 243];
	p[0] = 0x1E, p[1] = (u8)n;
	for (unsigned i = 0; i < n; i++)
		p[2 + i] = d[i];
	if (cmd(0xFC00, p, 2 + n)) {
		lbegin();
		ls(what);
		ls(" segment ");
		ld(idx);
		ls(" : emission impossible");
		lend();
		return -1;
	}
	if (!want_vse && !want_cc) {
		/* not acknowledged: only look at what may have come (an error would be a vendor event) */
		u8 ev[260];
		rx_poll();
		while (h4_next(ev)) {
			if (ev[0] == 0xff && ev[1] >= 3 && ev[2] == 0x00 && ev[3] == 0x04 && ev[4] != 0) {
				lbegin();
				ls(what);
				ls(" segment ");
				ld(idx);
				ls(" refuse : code ");
				lx(ev[4], 2);
				lend();
				return -1;
			}
			if (is_nop_cc(ev))
				g_nop++;
			else
				log_unexp(what, ev);
		}
		return 0;
	}
	return seg_ack(want_vse, want_cc, what, idx, ms);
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
	u32 mode = hdr[14]; /* tlv_type_patch.download_mode: 0 none skipped, 1 skip VSE, 2 skip CC, 3 skip both */
	int vse = !(mode == 1 || mode == 3), cc = !(mode == 2 || mode == 3);
	lbegin();
	ls("rampatch ");
	ls(path);
	ls(" : ");
	ld(total + 4);
	ls(" o, mode d acquittement ");
	ld(mode);
	ls(" @");
	ld(g_baud);
	lend();
	/* rewind: btqca sends the whole file, header included */
	sc6(SYS_close, fd, 0, 0, 0, 0, 0);
	fd = fw_open(path);
	u64 t0 = now_us();
	g_seg_vse = g_seg_cc = 0;
	unsigned idx = 0, sent = 0, size = total + 4;
	while (sent < size) {
		unsigned want = size - sent > 243 ? 243 : size - sent;
		u8 d[243];
		long r = sc6(SYS_read, fd, (long)d, want, 0, 0, 0);
		if (r != (long)want) {
			say("rampatch : lecture courte");
			sc6(SYS_close, fd, 0, 0, 0, 0, 0);
			return -1;
		}
		/* btqca: "the last segment is always acked regardless download mode" -> mode NONE for it (VSE + CC) */
		int last = sent + want >= size || want < 243;
		if (seg_send(d, want, vse || last, cc || last, "rampatch", idx, last ? 3000 : 2000)) {
			sc6(SYS_close, fd, 0, 0, 0, 0, 0);
			return -1;
		}
		sent += want, idx++;
	}
	sc6(SYS_close, fd, 0, 0, 0, 0, 0);
	lbegin();
	ls("rampatch envoye : ");
	ld(idx);
	ls(" segments en ");
	ld((long)((now_us() - t0) / 1000));
	ls(" ms (acquittements : ");
	ld(g_seg_vse);
	ls(" VSE, ");
	ld(g_seg_cc);
	ls(" CC)");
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
	 * OFF; byte 2 = UART speed after the download -> the operating speed already in use (btqca writes
	 * config->user_baud_rate there). Tag 27 bit 0 = deep sleep -> OFF for this step. Tag 2 = BD address. */
	int code = baud_code(g_baud);
	if (code < 0)
		code = 0;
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
		while (st == 2 && i + 12 <= end) {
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
				d[2] = (u8)code;
				ls(" -> ");
				lx(d[0], 2);
				ls(" ");
				lx(d[2], 2);
				ls(" (IBS coupe, debit garde ");
				ld(g_baud);
				ls(")");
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
	/* NVM download: no download mode in its header -> every segment acknowledged (VSE + CC) */
	u64 t0 = now_us();
	g_seg_vse = g_seg_cc = 0;
	unsigned idx = 0;
	for (long s = 0; s < n; s += 243, idx++) {
		unsigned want = n - s > 243 ? 243 : (unsigned)(n - s);
		if (seg_send(g_nvm + s, want, 1, 1, "NVM", idx, 2000))
			return -1;
	}
	lbegin();
	ls("NVM envoye : ");
	ld(n);
	ls(" o, ");
	ld(idx);
	ls(" segments en ");
	ld((long)((now_us() - t0) / 1000));
	ls(" ms (acquittements : ");
	ld(g_seg_vse);
	ls(" VSE, ");
	ld(g_seg_cc);
	ls(" CC)");
	lend();
	return 0;
}

/* ---------- 7. relay for Apple's bluetoothd (btd 3) ----------
 * bluetoothd (and BlueTool's built-in "boot") talk H4 through a PF_SYSTEM kernel control ("com.apple.uart.bluetooth"
 * with BT_HCI_TRANSPORT=H4:POSIX:...), which our kernel does not publish and a user process cannot register. btd 3
 * serves the H4 stream on the UNIX socket /private/var/run/btd-hci.sock (0666: bluetoothd and BlueTool run as mobile)
 * and appends "libbtshim.dylib bluetoothd BlueTool" to kern.exec_inject: the kernel inserts the library at their next
 * exec, and it turns their kernel-control socket into a connection here (phone/bt/btshim.c).
 * Chip -> host: every H4 packet (events, ACL, SCO, ISO) goes to the client that sent the matching command (Command
 * Complete / Status) or else to the newest client; the chip's debug log (ACL 0x2EDC) is dropped.
 * Host -> chip: commands are forwarded, except vendor ones (OGF 0x3F: Broadcom's Write_BD_ADDR, firmware download,
 * baud rate, sleep... meaningless to a WCN3990), answered here with Command Complete status 0. "Unknown HCI command"
 * (0x01) for status-only commands newer than the chip (Bluetooth 5.2+) is rewritten to status 0.
 * Every command and answer is logged (6 per opcode, then a 10 s summary): "BT: HCI <- c1 ..." / "BT: HCI -> c1 ...". */
#define SYS_unlink 10
#define SYS_chmod 15
#define SYS_accept 30
#define SYS_socket 97
#define SYS_bind 104
#define SYS_listen 106
#define SYS_getsockopt 118

#define RELAY_SOCK "/private/var/run/btd-hci.sock"
#define RELAY_ADDRFILE "/private/var/run/btd-hci.addr"
#define SHIM_LIB "/private/var/local/lib/libbtshim.dylib"
#define NCLI 4

static long g_lfd;                 /* listening socket */
static long g_cfd[NCLI];           /* client fd + 1, 0 = free */
static u32 g_cseq[NCLI], g_seq;    /* connection order: the newest open client gets the unsolicited traffic */
static u32 g_cpid[NCLI];
static u8 g_cb[NCLI][1100];        /* partial H4 packet from each client */
static unsigned g_cbn[NCLI];
static u16 g_pop[16];              /* commands forwarded to the chip, waiting for their answer */
static u8 g_pcli[16];
static unsigned g_pn;
static u8 g_pkt[4200];
static u16 g_seen_op[96];          /* per-opcode log budget */
static u8 g_seen_n[96];
static u32 g_n_cmd, g_n_fake, g_n_fwd, g_n_evt, g_n_aclin, g_n_aclout, g_n_drop, g_n_rew;
/* btd 6: Supported_Commands octet 18 as the chip gave it (-1 = not seen yet). bluetoothd 26.5.2's HCI init chain
 * (table 0x100ad4618) ends with Write_Default_Erroneous_Data_Reporting (0x0C5B, step 0x100250810) sent through
 * OI_HCI_SendCommand (0x1000187d8), which refuses at once (0x274) a command whose bit is clear (descriptor 0x7c:
 * octet 18 mask 0x08); the step then fails the whole chain -> "HCI initialization failed" -> fatal restart: the
 * WCN3990 leaves that bit clear, hence bluetoothd dying 13-27 ms after Set_Ctrl_To_Host_Flow_Control, every 10 s.
 * The relay sets the bit in the Read_Local_Supported_Commands answer and answers 0x0C5B itself. */
static int g_sc18 = -1;
static u32 g_n_inq, g_n_inqres, g_n_lescan, g_n_leadv, g_n_conn;
static u32 g_b_aclin, g_b_aclout, g_n_nocp, g_n_pairev, g_n_disc, g_n_encon, g_n_spok, g_n_lkey; /* btd 12 */
static u8 g_scan_on;

static int log_budget(u16 op)
{
	for (unsigned i = 0; i < 96; i++) {
		if (g_seen_n[i] && g_seen_op[i] == op)
			return g_seen_n[i] < 6 ? ++g_seen_n[i] : 0;
		if (!g_seen_n[i]) {
			g_seen_op[i] = op;
			g_seen_n[i] = 1;
			return 1;
		}
	}
	return 0;
}

struct opname {
	u16 op;
	char n[32];
};
static const struct opname k_ops[] = {
	{ 0x0401, "Inquiry" },
	{ 0x0402, "Inquiry_Cancel" },
	{ 0x0405, "Create_Connection" },
	{ 0x0406, "Disconnect" },
	{ 0x0408, "Create_Connection_Cancel" },
	{ 0x0409, "Accept_Connection_Request" },
	{ 0x040a, "Reject_Connection_Request" },
	{ 0x040b, "Link_Key_Request_Reply" },
	{ 0x040c, "Link_Key_Request_Neg_Reply" },
	{ 0x040d, "PIN_Code_Request_Reply" },
	{ 0x040e, "PIN_Code_Request_Neg_Reply" },
	{ 0x0411, "Authentication_Requested" },
	{ 0x0413, "Set_Connection_Encryption" },
	{ 0x0419, "Remote_Name_Request" },
	{ 0x041b, "Read_Remote_Features" },
	{ 0x041c, "Read_Remote_Ext_Features" },
	{ 0x041d, "Read_Remote_Version" },
	{ 0x0428, "Setup_Synchronous_Connection" },
	{ 0x0429, "Accept_Synchronous_Connection" },
	{ 0x042b, "IO_Capability_Request_Reply" },
	{ 0x042c, "User_Confirmation_Reply" },
	{ 0x042d, "User_Confirmation_Neg_Reply" },
	{ 0x0434, "IO_Capability_Request_Neg_Reply" },
	{ 0x0803, "Sniff_Mode" },
	{ 0x0804, "Exit_Sniff_Mode" },
	{ 0x080b, "Switch_Role" },
	{ 0x080d, "Write_Link_Policy_Settings" },
	{ 0x080f, "Write_Default_Link_Policy" },
	{ 0x0811, "Sniff_Subrating" },
	{ 0x0c0d, "Read_Stored_Link_Key" },
	{ 0x0c12, "Delete_Stored_Link_Key" },
	{ 0x0c37, "Write_Link_Supervision_Timeout" },
	{ 0x1802, "Write_Loopback_Mode" },
	{ 0x200d, "LE_Create_Connection" },
	{ 0x2019, "LE_Enable_Encryption" },
	{ 0x201a, "LE_LTK_Request_Reply" },
	{ 0x2043, "LE_Ext_Create_Connection" },
	{ 0x0c01, "Set_Event_Mask" },
	{ 0x0c03, "HCI_Reset" },
	{ 0x0c05, "Set_Event_Filter" },
	{ 0x0c13, "Write_Local_Name" },
	{ 0x0c14, "Read_Local_Name" },
	{ 0x0c18, "Write_Page_Timeout" },
	{ 0x0c1a, "Write_Scan_Enable" },
	{ 0x0c1e, "Write_Inquiry_Scan_Activity" },
	{ 0x0c24, "Write_Class_Of_Device" },
	{ 0x0c31, "Set_Ctrl_To_Host_Flow_Control" },
	{ 0x0c33, "Host_Buffer_Size" },
	{ 0x0c45, "Write_Inquiry_Mode" },
	{ 0x0c52, "Write_Extended_Inquiry_Response" },
	{ 0x0c56, "Write_Simple_Pairing_Mode" },
	{ 0x0c5b, "Write_Default_Errn_Data_Report" },
	{ 0x0c63, "Set_Event_Mask_Page_2" },
	{ 0x0c6d, "Write_LE_Host_Supported" },
	{ 0x0c7a, "Write_Secure_Connections_Host" },
	{ 0x1001, "Read_Local_Version" },
	{ 0x1002, "Read_Local_Supported_Commands" },
	{ 0x1003, "Read_Local_Supported_Features" },
	{ 0x1004, "Read_Local_Extended_Features" },
	{ 0x1005, "Read_Buffer_Size" },
	{ 0x1009, "Read_BD_ADDR" },
	{ 0x2001, "LE_Set_Event_Mask" },
	{ 0x2002, "LE_Read_Buffer_Size" },
	{ 0x2003, "LE_Read_Local_Features" },
	{ 0x2005, "LE_Set_Random_Address" },
	{ 0x2006, "LE_Set_Adv_Parameters" },
	{ 0x200a, "LE_Set_Adv_Enable" },
	{ 0x200b, "LE_Set_Scan_Parameters" },
	{ 0x200c, "LE_Set_Scan_Enable" },
	{ 0x200f, "LE_Read_Accept_List_Size" },
	{ 0x2018, "LE_Rand" },
	{ 0x201c, "LE_Read_Supported_States" },
	{ 0x202f, "LE_Read_Maximum_Data_Length" },
	{ 0x2041, "LE_Set_Ext_Scan_Parameters" },
	{ 0x2042, "LE_Set_Ext_Scan_Enable" },
	{ 0x204a, "LE_Read_Periodic_Adv_List_Size" },
	{ 0x2060, "LE_Read_Buffer_Size_v2" },
	{ 0x2074, "LE_Set_Host_Feature" },
	{ 0x207d, "LE_Set_Default_Subrate" },
};

/* btd 12: what a command log may show of its parameters. 2 = nothing (keys, PIN, passkey, OOB data, peer addresses of
 * LE connections and lists), 1 = the first 6 bytes (a peer BD address) masked, 0 = as is. No address, name or key of a
 * device around the phone goes to the journal. */
static int par_policy(u16 op)
{
	if (op == 0x040b || op == 0x040d || op == 0x042e || op == 0x0430 || op == 0x0c11 || op == 0x2019 || op == 0x201a ||
	    op == 0x200d || op == 0x2043 || op == 0x2011 || op == 0x2012 || op == 0x2027 || op == 0x2028 || op == 0x205d ||
	    op == 0x2044 || op == 0x2045)
		return 2;
	if ((op >= 0x0405 && op <= 0x040a) || op == 0x040c || op == 0x040e || op == 0x0419 || op == 0x041a ||
	    op == 0x0429 || op == 0x042a || op == 0x042b || op == 0x042c || op == 0x042d || op == 0x042f || op == 0x0433 ||
	    op == 0x0434 || op == 0x0c0d || op == 0x0c12)
		return op == 0x0406 ? 0 : 1; /* Disconnect = handle + reason */
	return 0;
}

static void lpar(const u8 *par, unsigned plen, u16 op)
{
	int pol = par_policy(op);
	if (pol == 2) {
		ls(" : masque");
		return;
	}
	ls(" :");
	unsigned k = 0;
	if (pol == 1) {
		ls(" [adresse masquee]");
		k = plen < 6 ? plen : 6;
	}
	unsigned n = plen < 12 ? plen : 12;
	if (k < n)
		lbytes(par + k, n - k);
}

static u16 g_pev_code[48];
static u8 g_pev_n[48];
static int pair_budget(u8 code)
{
	for (unsigned i = 0; i < 48; i++) {
		if (g_pev_n[i] && g_pev_code[i] == code)
			return g_pev_n[i] < 24 ? ++g_pev_n[i] : 0;
		if (!g_pev_n[i]) {
			g_pev_code[i] = code;
			g_pev_n[i] = 1;
			return 1;
		}
	}
	return 0;
}

static void lop(u16 op)
{
	lx(op, 4);
	for (unsigned i = 0; i < sizeof(k_ops) / sizeof(k_ops[0]); i++)
		if (k_ops[i].op == op) {
			ls(" ");
			ls(k_ops[i].n);
			return;
		}
	if ((op >> 10) == 0x3f)
		ls(" (fabricant)");
}

/* status-only commands newer than the WCN3990 (HCI 10 = 5.1): "unknown command" rewritten to success */
static int status_only_new(u16 op)
{
	return op == 0x2074 || op == 0x207d || op == 0x0c5b || op == 0x0c63 || op == 0x0c31 || op == 0x0c33 ||
	       op == 0x2079 || op == 0x2085 || op == 0x2086;
}

/* btd 7: return parameters of the Broadcom vendor commands. bluetoothd 26.5.2 sends them through OI_HCI_VendorCmd
 * (0x10001ff20) from its BCM vendor table (0x100ad4ed0, copied to 0x100b4b930 for a vendor id 1..1999), each with an
 * event parser that reads its return parameters from a byte stream. bt6 answered every VSC with a bare status:
 * the 3rd one, 0xFDDA _BCM_ReadProprietaryLocalFeatures, has _BCM_ProprietaryLocalFeaturesEventParser (0x10025d5e0)
 * assert "ByteStream_NumReadBytesAvail(*pBs) >= 4" (AssertFail 0x1000fb708 -> abort: the CRASH sig 6 of bt6).
 * Every BCM parser checks ">= N" (never "=="), the status-only parser 0x100022948 ignores extra bytes, the byte-stream
 * parser 0x10008ca54 wants >= 2, and the longest parser outside two diagnostics reads 16 bytes: so each VSC gets
 * status 0 + 16 zero bytes, except the lengths below. Zero = "feature absent", true for this chip. */
static u8 g_advinst;
static unsigned vsc_retlen(u16 op, const u8 *par, unsigned plen, u8 *ret)
{
	/* if-chain rather than a switch: no jump table (btd keeps no pointer tables) */
	if (op == 0xfdda) /* ReadProprietaryLocalFeatures: u32 HDR features = 0 ("Proprietary (HDR) Local Read Features=0") */
		return 4;
	if (op == 0xfe3b) /* LEMeta GetLPCoreStatistics (_BCM_LowPowerCoreStatsEventParser: 212 bytes) */
		return 212;
	if (op == 0xfdf0) /* Olympic ReadEnhancedProfilingStats (197 bytes) */
		return 197;
	if (op == 0xfc4d) { /* ReadControllerRam(u32 address, u8 length): the requested length, >= 2 (byte-stream parser) */
		unsigned l = plen >= 5 ? par[4] : 16;
		return l < 2 ? 2 : l > 240 ? 240 : l;
	}
	if (op == 0xfd48) { /* CreateMultipleAdvInstance: u8 instance handle, 1..15 like a real controller */
		g_advinst = (u8)(g_advinst % 15 + 1);
		ret[0] = g_advinst;
		return 1;
	}
	/* btd 8: LE Meta (0xFCE9) and LE Meta 2 (0xFD23) multiplex sub-commands behind their 1st parameter byte, and
	 * bluetoothd 26.5.2 matches their Command Complete on it: handle_CommandComplete (0x100004e8c) reads the status,
	 * then its pending-command search (0x1000220e8) calls _BCM_SubOpcodeChecker (0x10002220c, registered at
	 * 0x100b4b0f0) for these two opcodes only; it reads the NEXT return byte and wants the sub-opcode the command
	 * was sent with. bt7 answered 16 zero bytes: sub-opcode 0 != 1 for _BCM_LEMetaEnableFeatures (01 + u32), the
	 * answer matched no pending command, its callback (0x10008b0e4 -> VSC complete 0x1000225c8, id 0xe4) never ran,
	 * and waitForVSC (0x100021a60, 15 s) logged "BD_VSC_LE_META_ENA_FEATURES timedout waiting for controller" then
	 * "VSC stall detected" -> _exit(1), relaunched every ~17 s. So: sub-opcode echoed, then 16 zero bytes for the
	 * sub-command's own parser (the checker consumes the echo). */
	/* btd 9: 0xFE2C and 0xFE6E have no generic checker, but each of their parsers reads the sub-opcode first and wants
	 * its own one back, else status 0x65 (bluetoothd 26.5.2, string "SubOpcode Incorrect %!" / "%x!"): 0xFE2C
	 * AdvBufConfig 01 (0x10025d9b8), AdvBufReadCommand 02 (0x10025dd24), MatchTableConfig 03 (0x1000ca764),
	 * MatchTableParams 04 (0x1000ca4f0), MatchBufferConfig 05 (0x10025e0d8), MatchBufferRead 06 (0x10025e238),
	 * AdvBufMatchControl 07 (0x1000cb544), MatchTableExtFilterConfig(V2) 0c (0x1000d3bd8), AdvBufExtFilterConfig 0d
	 * (0x10025db18); 0xFE6E SCOBufferSizeControl (0x10025e4e8). The command's 1st parameter byte is that sub-opcode
	 * (bt8: "0c 00 01 01 bf ..." -> 0x65 with 16 zero bytes). */
	if (op == 0xfce9 || op == 0xfd23 || op == 0xfe2c || op == 0xfe6e) {
		ret[0] = plen ? par[0] : 0;
		return 17;
	}
	return 16;
}

/* btd 9: LE scanning. bluetoothd 26.5.2 believes it drives a Broadcom "mura" chip ("BT chip support for Scan With New
 * Vsc : enabled", "LowPowerCore Scan : enabled") and scans ONLY with Broadcom's Olympic vendor commands, simulated here
 * since btd 7: the WCN3990 never scanned (bt8: "LE scan arrete, 0 annonces LE" while bluetoothd scanned in 5 s cycles).
 *   0xFE37 _BCM_OlympicLESetScanParametersMultiCore (builder 0x10008ccac, table slot 0x110): own address type, filter
 *          policy, PHYs, (a6 | a9 << 2), core mask (1, 2, 4 or 8), then for each PHY bit of (PHYs & 7): scan type,
 *          interval u16, window u16, u16 (bt8: "01 00 01 02 01 | 00 e0 01 30 00 1e 00" = core 1, passive, 300 ms,
 *          30 ms; then the same for core 2 with a 27 ms window);
 *   0xFE29 _BCM_OlympicLESetScanEnable (builder 0x10008c644, slot 0x108, wrapper 0x100083c88 checks a1 <= 2, a4 <= 15):
 *          enable, filter duplicates (0..2), u8, u8, core mask, duration u16, period u16 (bt8: "01 02 01 02 03 ..." on,
 *          "00 02 01 02 03 ..." off, "01 02 01 02 01 ..." core 1 only).
 * Both stay answered here (status 0 + 16 bytes) and are ALSO translated for the chip: the chip scans while bluetoothd
 * keeps any core enabled, with the parameters of core 1 (else the last ones), through LE_Set_Ext_Scan_Parameters
 * (0x2041) then LE_Set_Ext_Scan_Enable (0x2042): extended commands, as bluetoothd already uses extended advertising
 * (0x2035) and a controller refuses legacy and extended mixed. btd sends them ONE AT A TIME and keeps their Command
 * Complete (g_pcli = ICLI): bluetoothd never sees them. The chip's LE (extended) advertising reports reach bluetoothd
 * as every other event. Filter duplicates 2 ("reset each period") becomes 1: period 0 would make 2 invalid. */
#define ICLI 0xff
static u8 g_sp[3 + 2 * 5];         /* LE_Set_Ext_Scan_Parameters parameters (own, filter, PHYs, per PHY type/int/win) */
static u8 g_spn, g_spcore;         /* their length (0 = none yet), the core mask they came from */
static u8 g_cores, g_chipscan, g_fdup; /* cores enabled by bluetoothd, chip scanning, filter duplicates */
static u8 g_iq[4][4 + 16];         /* ring of internal commands waiting (H4), sent one at a time */
static u8 g_iql[4];
static unsigned g_iqh, g_iqn;      /* ring head, count (no shifting: btd links no memmove) */
static u8 g_ibusy;
static u64 g_isent;
static u32 g_n_iscan, g_n_ifail;

static void iq_kick(void)
{
	if (g_ibusy && now_us() - g_isent > 2000000) { /* no answer in 2 s: give the command up */
		g_ibusy = 0;
		g_n_ifail++;
		for (unsigned k = 0; k < g_pn; k++)
			if (g_pcli[k] == ICLI) {
				for (unsigned j = k + 1; j < g_pn; j++)
					g_pop[j - 1] = g_pop[j], g_pcli[j - 1] = g_pcli[j];
				g_pn--;
				break;
			}
		if (g_iqn)
			g_iqh = (g_iqh + 1) & 3, g_iqn--;
		say("SCAN : commande interne sans reponse de la puce en 2 s, abandonnee");
	}
	if (g_ibusy || !g_iqn)
		return;
	if (g_pn == 16) {
		for (unsigned j = 1; j < 16; j++)
			g_pop[j - 1] = g_pop[j], g_pcli[j - 1] = g_pcli[j];
		g_pn--;
	}
	const u8 *c = g_iq[g_iqh];
	g_pop[g_pn] = (u16)(c[1] | (u16)c[2] << 8), g_pcli[g_pn] = ICLI, g_pn++;
	g_ibusy = 1;
	g_isent = now_us();
	if (tx(c, g_iql[g_iqh], 500))
		say("SCAN : commande interne non envoyee a la puce");
}

static void iq_push(u16 op, const u8 *par, unsigned plen)
{
	if (g_iqn == 4 || plen > 16)
		return;
	unsigned t = (g_iqh + g_iqn) & 3;
	u8 *c = g_iq[t];
	c[0] = 0x01, c[1] = (u8)op, c[2] = (u8)(op >> 8), c[3] = (u8)plen;
	for (unsigned k = 0; k < plen; k++)
		c[4 + k] = par[k];
	g_iql[t] = (u8)(4 + plen);
	g_iqn++;
	iq_kick();
}

/* the Command Complete of the internal command in flight: logged (first ones and failures), next one sent */
static void iq_done(u16 op, u8 st)
{
	g_ibusy = 0;
	if (g_iqn)
		g_iqh = (g_iqh + 1) & 3, g_iqn--;
	if (st)
		g_n_ifail++;
	if (st || g_n_iscan++ < 12) {
		lbegin();
		ls("SCAN : ");
		lop(op);
		ls(" envoyee par btd (traduction du scan Broadcom de bluetoothd) -> statut puce ");
		lx(st, 2);
		ls(st ? " (REFUS)" : " (ok)");
		lend();
	}
	iq_kick();
}

static void scan_params_send(void)
{
	if (!g_spn) { /* no 0xFE37 seen: public address, accept all, 1M, passive, 60 ms / 30 ms */
		g_sp[0] = 0x00, g_sp[1] = 0x00, g_sp[2] = 0x01;
		g_sp[3] = 0x00, g_sp[4] = 0x60, g_sp[5] = 0x00, g_sp[6] = 0x30, g_sp[7] = 0x00;
		g_spn = 8;
	}
	iq_push(0x2041, g_sp, g_spn);
}

static void scan_enable_send(u8 on)
{
	u8 p[6] = { 0 };
	p[0] = on;
	p[1] = on ? g_fdup : 0;
	iq_push(0x2042, p, 6);
}

static void scan_vsc(u16 op, const u8 *par, unsigned plen)
{
	if (op == 0xfe37 && plen >= 5) {
		u8 phys = par[2] & 7, cores = par[4];
		unsigned cnt = (phys & 1u) + (phys >> 1 & 1u) + (phys >> 2 & 1u);
		if (!cnt || plen < 5 + 7 * cnt || !(phys & 5))
			return;
		if (g_spn && (g_spcore & 1) && !(cores & 1)) /* core 1 parameters win */
			return;
		unsigned k = 3, e = 5;
		g_sp[0] = par[0], g_sp[1] = par[1], g_sp[2] = phys & 5; /* the 2M PHY cannot scan */
		for (unsigned b = 0; b < 3; b++) {
			if (!(phys >> b & 1u))
				continue;
			if (b != 1)
				for (unsigned j = 0; j < 5; j++)
					g_sp[k++] = par[e + j];
			e += 7;
		}
		g_spn = (u8)k, g_spcore = cores;
		if (g_n_iscan < 12) {
			lbegin();
			ls("SCAN : 0xFE37 (parametres de scan Broadcom, coeurs ");
			lx(cores, 2);
			ls(") -> LE_Set_Ext_Scan_Parameters :");
			lbytes(g_sp, g_spn);
			lend();
		}
		if (g_chipscan) { /* parameters cannot change while scanning */
			scan_enable_send(0);
			scan_params_send();
			scan_enable_send(1);
		}
		return;
	}
	if (op == 0xfe29 && plen >= 5) {
		u8 on = par[0] ? 1 : 0, cores = par[4] & 15;
		g_fdup = par[1] > 1 ? 1 : par[1];
		g_cores = on ? (u8)(g_cores | cores) : (u8)(g_cores & ~cores);
		if (g_cores && !g_chipscan) {
			g_chipscan = 1;
			scan_params_send();
			scan_enable_send(1);
		} else if (!g_cores && g_chipscan) {
			g_chipscan = 0;
			scan_enable_send(0);
		} else {
			return;
		}
		if (g_chipscan != g_scan_on) {
			g_scan_on = g_chipscan;
			g_n_lescan += g_chipscan;
			say(g_chipscan ? "SCAN : scan LE ACTIVE sur la puce (0xFE29 de bluetoothd traduit par btd)"
				       : "SCAN : scan LE arrete sur la puce (0xFE29 de bluetoothd traduit par btd)");
		}
	}
}

/* per (opcode, first parameter byte) log budget for simulated VSCs: 0xFCE2/0xFCE9/0xFD23/0xFE2C/0xFFF2 multiplex
 * many commands behind their first parameter byte */
static u32 g_vlog_key[64];
static u8 g_vlog_n[64];
static int vsc_log_budget(u16 op, u8 sub)
{
	u32 key = (u32)op << 8 | sub;
	for (unsigned k = 0; k < 64; k++) {
		if (g_vlog_n[k] && g_vlog_key[k] == key)
			return g_vlog_n[k] < 3 ? ++g_vlog_n[k] : 0;
		if (!g_vlog_n[k]) {
			g_vlog_key[k] = key;
			g_vlog_n[k] = 1;
			return 1;
		}
	}
	return 0;
}

static void cli_close(int i, const char *why)
{
	lbegin();
	ls("client c");
	ld(i + 1);
	ls(" (pid ");
	ld(g_cpid[i]);
	ls(") ferme : ");
	ls(why);
	lend();
	sc6(SYS_close, g_cfd[i] - 1, 0, 0, 0, 0, 0);
	g_cfd[i] = 0;
	g_cbn[i] = 0;
}

static int cli_active(void)
{
	int best = -1;
	for (int i = 0; i < NCLI; i++)
		if (g_cfd[i] && (best < 0 || g_cseq[i] > g_cseq[best]))
			best = i;
	return best;
}

static void cli_send(int i, const u8 *b, unsigned n)
{
	if (i < 0 || !g_cfd[i]) {
		g_n_drop++;
		return;
	}
	unsigned off = 0;
	u64 end = now_us() + 2000000;
	while (off < n) {
		long w = sc6(SYS_write, g_cfd[i] - 1, (long)(b + off), n - off, 0, 0, 0);
		if (w > 0) {
			off += (unsigned)w;
			continue;
		}
		if (w == -35 /* EAGAIN */ && now_us() < end) {
			yield();
			continue;
		}
		cli_close(i, w == 0 ? "ecriture nulle" : "ecriture refusee");
		return;
	}
}

/* chip -> host framer: 1 = one complete packet (H4 type byte first) in g_pkt, *n = its length */
static int relay_next(unsigned *n)
{
	for (;;) {
		if (!g_rxn)
			return 0;
		u8 t = g_rx[0];
		unsigned need;
		if (t == 0x04) {
			if (g_rxn < 3)
				return 0;
			need = 3u + g_rx[2];
		} else if (t == 0x02 || t == 0x05) {
			if (g_rxn < 5)
				return 0;
			u32 len = g_rx[3] | (u32)g_rx[4] << 8;
			if (t == 0x05)
				len &= 0x3fff;
			need = 5u + len;
			if (need > sizeof(g_pkt)) {
				g_noise++;
				rx_drop(1);
				continue;
			}
			if (t == 0x02 && ((g_rx[1] | (u32)g_rx[2] << 8) & 0x0fff) == 0x0edc) {
				if (g_rxn < need)
					return 0;
				g_dbg++;
				rx_drop(need);
				continue;
			}
		} else if (t == 0x03) {
			if (g_rxn < 4)
				return 0;
			need = 4u + g_rx[3];
		} else if (t == 0xfd || t == 0xfe || t == 0xfc) {
			g_ibs++;
			rx_drop(1);
			if (t == 0xfd) {
				u8 ack = 0xfc;
				tx(&ack, 1, 50);
			}
			continue;
		} else {
			if (g_noise++ < 8) {
				lbegin();
				ls("relais : octet hors paquet ");
				lx(t, 2);
				lend();
			}
			rx_drop(1);
			continue;
		}
		if (g_rxn < need)
			return 0;
		memcpy(g_pkt, g_rx, need);
		*n = need;
		rx_drop(need);
		return 1;
	}
}

/* btd 12: connection and pairing events, named, without the peer's address, name, key or numeric value */
static const char *hci_err(u8 st)
{
	return st == 0x00 ? "ok" : st == 0x04 ? "page timeout : appareil absent ou pas en appairage" : st == 0x05 ? "echec d authentification" :
	       st == 0x06 ? "cle absente (PIN or key missing)" : st == 0x08 ? "delai de connexion depasse" : st == 0x0b ? "connexion deja la" :
	       st == 0x0c ? "commande refusee" : st == 0x0d ? "refus : ressources" : st == 0x0e ? "refus : securite" :
	       st == 0x0f ? "refus : adresse" : st == 0x13 ? "fin par l autre appareil" : st == 0x16 ? "fin par l hote" :
	       st == 0x18 ? "appairage refuse" : st == 0x1a ? "fonction distante absente" : st == 0x22 ? "delai LMP depasse" :
	       st == 0x23 ? "transaction LMP en collision" : st == 0x25 ? "chiffrement refuse" : st == 0x29 ? "appairage avec cle d unite refuse" :
	       st == 0x2f ? "securite insuffisante" : st == 0x3d ? "echec de controle d integrite (MIC)" : "voir la table des erreurs HCI";
}

static void pair_line(const char *what, int st, int h)
{
	lbegin();
	ls(what);
	if (h >= 0) {
		ls(" poignee ");
		lx((u32)h, 4);
	}
	if (st >= 0) {
		ls(" statut ");
		lx((u32)st, 2);
		ls(" (");
		ls(hci_err((u8)st));
		ls(")");
	}
	lend();
}

/* 1 = event handled here (logged or counted), 0 = not a connection / pairing event */
static int pair_event(const u8 *p, unsigned n)
{
	u8 code = p[1];
	const u8 *e = p + 3; /* parameters */
	unsigned el = n > 3 ? n - 3 : 0;
	int hd = el >= 3 ? (int)((e[1] | (u32)e[2] << 8) & 0x0fff) : -1;
	if (code == 0x13) { /* Number Of Completed Packets: counted only */
		for (unsigned k = 0; el >= 1 && k < e[0] && 1 + 4 * k + 3 < el; k++)
			g_n_nocp += e[1 + 4 * k + 2] | (u32)e[1 + 4 * k + 3] << 8;
		return 1;
	}
	if (code != 0x03 && code != 0x04 && code != 0x05 && code != 0x06 && code != 0x07 && code != 0x08 && code != 0x0b &&
	    code != 0x0c && code != 0x12 && code != 0x14 && code != 0x16 && code != 0x17 && code != 0x18 && code != 0x23 &&
	    code != 0x2c && code != 0x30 && code != 0x31 && code != 0x32 && code != 0x33 && code != 0x34 && code != 0x36 &&
	    code != 0x3d && code != 0x59 && code != 0x15 && code != 0x20 && code != 0x35 && code != 0x3b && code != 0x3c &&
	    !(code == 0x3e && el >= 1 && (e[0] == 0x01 || e[0] == 0x0a || e[0] == 0x05)))
		return 0;
	g_n_pairev++;
	if (code == 0x03 && el >= 11) {
		g_n_conn++;
	} else if (code == 0x05) {
		g_n_disc++;
	} else if ((code == 0x08 || code == 0x59) && el >= 4 && !e[0] && e[3]) {
		g_n_encon++;
	} else if (code == 0x36 && el >= 1 && !e[0]) {
		g_n_spok++;
	} else if (code == 0x18) {
		g_n_lkey++;
	}
	if (!pair_budget(code))
		return 1;
	if (code == 0x03 && el >= 11) {
		lbegin();
		ls(e[0] ? "CONNEXION : connexion classique ECHOUEE" : "CONNEXION : connexion classique etablie");
		ls(" (poignee ");
		lx(hd, 4);
		ls(e[9] == 1 ? ", ACL" : e[9] == 0 ? ", SCO" : ", lien ?");
		ls(", chiffrement ");
		ld(e[10]);
		ls(") statut ");
		lx(e[0], 2);
		ls(" (");
		ls(hci_err(e[0]));
		ls(")");
		lend();
	} else if (code == 0x04 && el >= 10) {
		lbegin();
		ls("CONNEXION : demande entrante d un appareil (classe ");
		lx(e[6] | (u32)e[7] << 8 | (u32)e[8] << 16, 6);
		ls(e[9] == 1 ? ", ACL)" : ", synchrone)");
		lend();
	} else if (code == 0x05 && el >= 4) {
		lbegin();
		ls("CONNEXION : deconnexion poignee ");
		lx(hd, 4);
		ls(" statut ");
		lx(e[0], 2);
		ls(" raison ");
		lx(e[3], 2);
		ls(" (");
		ls(hci_err(e[3]));
		ls(")");
		lend();
	} else if (code == 0x06) {
		pair_line("APPAIRAGE : authentification terminee", el ? e[0] : -1, hd);
	} else if (code == 0x07) {
		pair_line("CONNEXION : nom distant recu (non journalise)", el ? e[0] : -1, -1);
	} else if (code == 0x08 || code == 0x59) {
		lbegin();
		ls("APPAIRAGE : chiffrement ");
		ls(el >= 4 && e[3] ? "ACTIF" : "coupe");
		ls(" poignee ");
		lx(hd, 4);
		ls(" statut ");
		lx(el ? e[0] : 0xff, 2);
		if (code == 0x59 && el >= 5) {
			ls(" taille de cle ");
			ld(e[4]);
		}
		lend();
	} else if (code == 0x0b) {
		pair_line("CONNEXION : fonctions distantes lues", el ? e[0] : -1, hd);
	} else if (code == 0x0c) {
		pair_line("CONNEXION : version distante lue", el ? e[0] : -1, hd);
	} else if (code == 0x12 && el >= 8) {
		lbegin();
		ls("CONNEXION : changement de role -> ");
		ls(e[7] ? "esclave (peripherique)" : "maitre (central)");
		ls(" statut ");
		lx(e[0], 2);
		lend();
	} else if (code == 0x14 && el >= 6) {
		lbegin();
		ls("CONNEXION : mode poignee ");
		lx(hd, 4);
		ls(e[3] == 0 ? " actif" : e[3] == 2 ? " veille (sniff)" : " autre");
		ls(" statut ");
		lx(e[0], 2);
		lend();
	} else if (code == 0x16) {
		say("APPAIRAGE : code PIN demande (appareil sans appairage simple)");
	} else if (code == 0x17) {
		say("APPAIRAGE : cle de lien demandee par la puce (bluetoothd repond : cle connue ou non)");
	} else if (code == 0x18) {
		lbegin();
		ls("APPAIRAGE : CLE DE LIEN RECUE (type ");
		ld(el >= 23 ? e[22] : -1);
		ls(", cle non journalisee) : appareil appaire");
		lend();
	} else if (code == 0x23) {
		pair_line("CONNEXION : fonctions etendues distantes lues", el ? e[0] : -1, hd);
	} else if (code == 0x2c) {
		pair_line("CONNEXION : liaison audio synchrone (SCO/eSCO)", el ? e[0] : -1, hd);
	} else if (code == 0x30) {
		pair_line("APPAIRAGE : cle de chiffrement renouvelee", el ? e[0] : -1, hd);
	} else if (code == 0x31) {
		say("APPAIRAGE : capacites d entree/sortie demandees (appairage simple SSP commence)");
	} else if (code == 0x32 && el >= 9) {
		lbegin();
		ls("APPAIRAGE : capacites de l autre appareil : E/S ");
		ld(e[6]);
		ls(e[6] == 0 ? " (affichage seul)" : e[6] == 1 ? " (affichage oui/non)" : e[6] == 2 ? " (clavier)" : e[6] == 3 ? " (rien : Just Works)" : "");
		ls(", OOB ");
		ld(e[7]);
		ls(", exigences ");
		lx(e[8], 2);
		lend();
	} else if (code == 0x33) {
		say("APPAIRAGE : confirmation demandee (valeur a 6 chiffres non journalisee ; Just Works = acceptee par bluetoothd)");
	} else if (code == 0x34) {
		say("APPAIRAGE : code a saisir demande (clavier)");
	} else if (code == 0x36) {
		pair_line("APPAIRAGE : appairage simple termine", el ? e[0] : -1, -1);
	} else if (code == 0x3d) {
		say("CONNEXION : fonctions de l hote distant recues");
	} else if (code == 0x15) {
		say("APPAIRAGE : cles stockees renvoyees par la puce (non journalisees)");
	} else if (code == 0x3b || code == 0x3c) {
		say("APPAIRAGE : code a afficher / touche frappee sur l autre appareil (non journalise)");
	} else if (code == 0x35) {
		say("APPAIRAGE : donnees OOB demandees");
	} else if (code == 0x20) {
		/* page scan repetition mode change: peer address only */
	} else if (code == 0x3e) {
		if (e[0] == 0x05)
			pair_line("APPAIRAGE LE : cle LTK demandee", -1, el >= 3 ? hd : -1);
		else
			pair_line(el >= 2 && e[1] ? "LE : connexion ECHOUEE" : "LE : connexion etablie", el >= 2 ? e[1] : -1,
				  el >= 4 ? (int)((e[2] | (u32)e[3] << 8) & 0x0fff) : -1);
	}
	return 1;
}

/* ---- btd 13: credits of bluetoothd's ACL against the controller's buffers (Read_Buffer_Size / LE_Read_Buffer_Size,
 * given back per handle by Number_Of_Completed_Packets, all of a handle's freed by its Disconnection_Complete), and the
 * L2CAP signalling channel by name. Counted and logged only: a correct host never goes over. ---- */
static u32 g_cr_acl, g_cr_le;          /* controller buffers (0 = not read yet; LE 0 = shares the ACL ones) */
static u16 g_cr_h[8];                  /* handle + 1, 0 = free */
static u8 g_cr_le_h[8];
static u32 g_cr_out[8];
static u32 g_cr_max_acl, g_cr_max_le, g_cr_over, g_cr_unk;
static u32 g_l2_req, g_l2_ok, g_l2_ko;

static int cr_slot(u16 h, int make)
{
	for (int k = 0; k < 8; k++)
		if (g_cr_h[k] == h + 1)
			return k;
	if (!make)
		return -1;
	for (int k = 0; k < 8; k++)
		if (!g_cr_h[k]) {
			g_cr_h[k] = (u16)(h + 1), g_cr_le_h[k] = 0, g_cr_out[k] = 0;
			return k;
		}
	return -1;
}
static u32 cr_sum(int le)
{
	u32 s = 0;
	for (int k = 0; k < 8; k++)
		if (g_cr_h[k] && (g_cr_le && g_cr_le_h[k]) == le)
			s += g_cr_out[k];
	return s;
}
static void cr_sent(u16 h)
{
	int k = cr_slot(h, 1);
	if (k < 0) {
		g_cr_unk++;
		return;
	}
	g_cr_out[k]++;
	int le = g_cr_le && g_cr_le_h[k];
	u32 s = cr_sum(le), lim = le ? g_cr_le : g_cr_acl;
	if (le && s > g_cr_max_le)
		g_cr_max_le = s;
	if (!le && s > g_cr_max_acl)
		g_cr_max_acl = s;
	if (lim && s > lim && g_cr_over++ < 5) {
		lbegin();
		ls("FLUX ACL : bluetoothd envoie au-dela des credits de la puce (");
		ld(s);
		ls(" paquets en vol pour ");
		ld(lim);
		ls(le ? " tampons LE" : " tampons ACL");
		ls(", poignee ");
		lx(h, 4);
		ls(")");
		lend();
	}
}
static void cr_event(const u8 *p, unsigned n)
{
	u8 code = p[1];
	if (code == 0x0e && n >= 12 && p[4] == 0x05 && p[5] == 0x10 && p[6] == 0) /* Read_Buffer_Size */
		g_cr_acl = p[10] | (u32)p[11] << 8;
	else if (code == 0x0e && n >= 10 && p[4] == 0x02 && p[5] == 0x20 && p[6] == 0) /* LE_Read_Buffer_Size */
		g_cr_le = p[9];
	else if (code == 0x03 && n >= 6 && p[3] == 0) { /* Connection_Complete */
		int k = cr_slot((u16)((p[4] | (u32)p[5] << 8) & 0x0fff), 1);
		if (k >= 0)
			g_cr_le_h[k] = 0, g_cr_out[k] = 0;
	} else if (code == 0x3e && n >= 7 && (p[3] == 0x01 || p[3] == 0x0a) && p[4] == 0) { /* LE (enhanced) conn. */
		int k = cr_slot((u16)((p[5] | (u32)p[6] << 8) & 0x0fff), 1);
		if (k >= 0)
			g_cr_le_h[k] = 1, g_cr_out[k] = 0;
	} else if (code == 0x05 && n >= 6 && p[3] == 0) { /* Disconnection_Complete: its packets are flushed */
		int k = cr_slot((u16)((p[4] | (u32)p[5] << 8) & 0x0fff), 0);
		if (k >= 0)
			g_cr_h[k] = 0, g_cr_out[k] = 0;
	} else if (code == 0x13 && n >= 4) { /* Number_Of_Completed_Packets */
		for (unsigned j = 0; j < p[3] && 4 + 4 * j + 3 < n; j++) {
			int k = cr_slot((u16)((p[4 + 4 * j] | (u32)p[5 + 4 * j] << 8) & 0x0fff), 0);
			u32 c = p[6 + 4 * j] | (u32)p[7 + 4 * j] << 8;
			if (k >= 0)
				g_cr_out[k] = g_cr_out[k] > c ? g_cr_out[k] - c : 0;
		}
	}
}
static const char *psm_name(u32 psm)
{
	return psm == 0x0001 ? "SDP, liste des services" : psm == 0x0003 ? "RFCOMM, kit mains libres HFP" :
	       psm == 0x0017 ? "AVCTP, telecommande AVRCP" : psm == 0x0019 ? "AVDTP, son A2DP" :
	       psm == 0x001b ? "AVCTP navigation" : psm == 0x0011 || psm == 0x0013 ? "HID, clavier/souris" :
	       psm == 0x000f ? "BNEP, reseau" : psm >= 0x1001 ? "dynamique (Apple / iAP2 ?)" : "autre";
}
static void l2_sig(int out, const u8 *p, unsigned n)
{
	if (n < 5 + 4 + 4)
		return;
	u8 pb = (p[2] >> 4) & 3;
	if ((pb != 0 && pb != 2) || (p[7] | (u32)p[8] << 8) != 0x0001)
		return;
	const u8 *c = p + 9, *d = p + 13;
	unsigned dl = n - 13;
	u8 code = c[0];
	int log = 0;
	u32 res = 0xffff;
	if (code == 0x02 && dl >= 4)
		g_l2_req++, log = 1;
	else if (code == 0x03 && dl >= 8) {
		res = d[4] | (u32)d[5] << 8;
		if (res == 0)
			g_l2_ok++;
		else if (res != 1)
			g_l2_ko++;
		log = res != 1;
	} else if (code == 0x01 || code == 0x06 || (code == 0x05 && dl >= 6 && (d[4] | d[5]))) {
		log = 1;
	}
	if (!log || !pair_budget((u8)(0xc0 | code)))
		return;
	lbegin();
	ls(out ? "L2CAP iPhone -> appareil : " : "L2CAP appareil -> iPhone : ");
	if (code == 0x02) {
		u32 psm = d[0] | (u32)d[1] << 8;
		ls("demande de canal PSM ");
		lx(psm, 4);
		ls(" (");
		ls(psm_name(psm));
		ls(")");
	} else if (code == 0x03) {
		ls("reponse de canal, resultat ");
		lx(res, 4);
		ls(res == 0 ? " (accepte)" : res == 2 ? " (PSM refuse)" : res == 3 ? " (refus : securite)" :
		   res == 4 ? " (refus : ressources)" : " (refus)");
	} else if (code == 0x01) {
		ls("commande rejetee, raison ");
		lx(dl >= 2 ? d[0] | (u32)d[1] << 8 : 0xffff, 4);
	} else if (code == 0x06) {
		ls("fermeture de canal demandee");
	} else {
		ls("configuration refusee, resultat ");
		lx(d[4] | (u32)d[5] << 8, 4);
	}
	lend();
}

static void chip_packet(u8 *p, unsigned n)
{
	int to = cli_active();
	if (p[0] == 0x04)
		cr_event(p, n); /* btd 13: buffer sizes, connections, NOCP -> credits */
	else if (p[0] == 0x02)
		l2_sig(0, p, n);
	if (p[0] == 0x04) {
		g_n_evt++;
		u8 code = p[1];
		u16 op = 0;
		int is_ans = 0;
		if (code == 0x0e && n >= 6) {
			op = p[4] | (u16)p[5] << 8;
			is_ans = 1;
		} else if (code == 0x0f && n >= 7) {
			op = p[5] | (u16)p[6] << 8;
			is_ans = 1;
		}
		if (is_ans && op) {
			for (unsigned k = 0; k < g_pn; k++)
				if (g_pop[k] == op) {
					u8 c = g_pcli[k];
					for (unsigned j = k + 1; j < g_pn; j++)
						g_pop[j - 1] = g_pop[j], g_pcli[j - 1] = g_pcli[j];
					g_pn--;
					if (c == ICLI) { /* btd 9: answer to btd's own command (scan translation): kept here */
						iq_done(op, code == 0x0e ? (n >= 7 ? p[6] : 0) : p[3]);
						return;
					}
					if (g_cfd[c])
						to = c;
					break;
				}
			u8 *st = code == 0x0e ? (n >= 7 ? &p[6] : 0) : &p[3];
			int rew = 0;
			if (code == 0x0e && op == 0x1002 && n >= 7 + 19 && p[6] == 0x00) {
				int first = g_sc18 < 0;
				g_sc18 = p[7 + 18];
				if (!(p[7 + 18] & 0x08)) {
					p[7 + 18] |= 0x08;
					if (first) {
						lbegin();
						ls("Supported_Commands : octet 18 = ");
						lx((u32)g_sc18, 2);
						ls(" (puce) -> ");
						lx(p[7 + 18], 2);
						ls(" vers bluetoothd : Write_Default_Erroneous_Data_Reporting 0x0C5B annoncee, simulee ici");
						ls(" (sans ce bit, bluetoothd 26.5.2 rate sa derniere commande d init et redemarre)");
						lend();
					}
				}
			}
			if (st && *st == 0x01 && status_only_new(op)) {
				*st = 0x00;
				rew = 1;
				g_n_rew++;
			}
			if (log_budget(op | 0x8000u) || rew || (st && *st)) {
				lbegin();
				ls("HCI -> c");
				ld(to + 1);
				ls(code == 0x0e ? " : CC " : " : CS ");
				lop(op);
				ls(" statut ");
				lx(st ? *st : 0, 2);
				if (rew)
					ls(" (0x01 commande inconnue de la puce, reecrit en 0x00)");
				if (code == 0x0e && n > 7) {
					ls(" :");
					lbytes(p + 7, n - 7 < 16 ? n - 7 : 16);
				}
				lend();
			}
		} else if (code == 0x02 || code == 0x22 || code == 0x2f) {
			if (!g_n_inqres++)
				say("SCAN : 1er resultat d inquiry (appareil classique vu)");
		} else if (code == 0x01) {
			say("SCAN : inquiry terminee (evenement 0x01)");
		} else if (code == 0x3e && n >= 4 && (p[3] == 0x02 || p[3] == 0x0d)) {
			if (!g_n_leadv++)
				say("SCAN : 1er rapport d annonce LE (appareil BLE vu)");
		} else if (pair_event(p, n)) {
			/* btd 12: connection / pairing event logged without address, name, key or code */
		} else if (code == 0x3e) {
			/* other LE sub-events: not logged (some carry peer addresses) */
		} else if (log_budget(0x7f00u | code)) {
			lbegin();
			ls("HCI -> c");
			ld(to + 1);
			ls(" : evenement ");
			lx(code, 2);
			lbytes(p + 3, n - 3 < 16 ? n - 3 : 16);
			lend();
		}
	} else {
		g_n_aclin++;
		if (p[0] == 0x02 && n >= 5)
			g_b_aclin += n - 5;
	}
	cli_send(to, p, n);
}

static void host_packet(int i, u8 *p, unsigned n)
{
	if (p[0] != 0x01) {
		g_n_aclout++;
		if (p[0] == 0x02 && n >= 5) {
			g_b_aclout += n - 5;
			cr_sent((u16)((p[1] | (u32)p[2] << 8) & 0x0fff)); /* btd 13 */
			l2_sig(1, p, n);
		}
		if (tx(p, n, 200))
			say("relais : paquet ACL/SCO non envoye a la puce");
		return;
	}
	u16 op = p[1] | (u16)p[2] << 8;
	g_n_cmd++;
	int vendor = (op >> 10) == 0x3f;
	if (op == 0x200c || op == 0x2042) {
		u8 on = n > 4 ? p[4] : 0;
		if (on != g_scan_on) {
			g_scan_on = on;
			g_n_lescan += on;
			say(on ? "SCAN : scan LE ACTIVE par bluetoothd" : "SCAN : scan LE arrete par bluetoothd");
		}
	}
	if (op == 0x0401) {
		g_n_inq++;
		say("SCAN : INQUIRY demandee par bluetoothd (recherche d appareils classiques)");
	}
	if (!vendor && log_budget(op)) {
		lbegin();
		ls("HCI <- c");
		ld(i + 1);
		ls(" : ");
		lop(op);
		ls(" (");
		ld(p[3]);
		ls(" o");
		if (p[3])
			lpar(p + 4, n - 4 < p[3] ? n - 4 : p[3], op);
		ls(") -> puce");
		lend();
	}
	if (op == 0x0c5b && g_sc18 >= 0 && !(g_sc18 & 0x08)) {
		u8 cc[7] = { 0x04, 0x0e, 0x04, 0x01, 0x5b, 0x0c, 0x00 };
		g_n_fake++;
		say("HCI : 0x0c5b Write_Default_Erroneous_Data_Reporting -> SIMULE ici (CC statut 0, la puce ne la connait pas)");
		cli_send(i, cc, 7);
		return;
	}
	if (vendor) {
		u8 cc[7 + 248];
		unsigned plen = n > 4 ? (n - 4 < p[3] ? n - 4 : p[3]) : 0;
		for (unsigned k = 0; k < sizeof(cc); k++)
			cc[k] = 0;
		unsigned rl = vsc_retlen(op, p + 4, plen, cc + 7);
		scan_vsc(op, p + 4, plen); /* btd 9: Broadcom LE scan -> standard LE scan on the chip */
		cc[0] = 0x04, cc[1] = 0x0e, cc[2] = (u8)(4 + rl), cc[3] = 0x01, cc[4] = (u8)op, cc[5] = (u8)(op >> 8), cc[6] = 0x00;
		g_n_fake++;
		if (vsc_log_budget(op, plen ? p[4] : 0)) {
			lbegin();
			ls("HCI <- c");
			ld(i + 1);
			ls(" : ");
			lop(op);
			ls(" (");
			ld(p[3]);
			ls(" o");
			if (p[3]) {
				ls(" :");
				lbytes(p + 4, p[3] < 12 ? p[3] : 12);
			}
			ls(") -> SIMULE ici : CC statut 0 + ");
			ld(rl);
			ls(" o de retour");
			if (rl && cc[7])
				ls(" (non nuls)");
			lend();
		}
		cli_send(i, cc, 7 + rl);
		return;
	}
	if (g_pn == 16) { /* answers lost: forget the oldest */
		for (unsigned j = 1; j < 16; j++)
			g_pop[j - 1] = g_pop[j], g_pcli[j - 1] = g_pcli[j];
		g_pn--;
	}
	g_pop[g_pn] = op, g_pcli[g_pn] = (u8)i, g_pn++;
	g_n_fwd++;
	if (tx(p, n, 500))
		say("relais : commande non envoyee a la puce");
}

/* bytes from client i: complete H4 packets go to host_packet */
static void host_bytes(int i)
{
	long r = sc6(SYS_read, g_cfd[i] - 1, (long)(g_cb[i] + g_cbn[i]), sizeof(g_cb[i]) - g_cbn[i], 0, 0, 0);
	if (r <= 0) {
		if (r != -35)
			cli_close(i, r == 0 ? "fin de connexion (processus termine ?)" : "lecture refusee");
		return;
	}
	g_cbn[i] += (unsigned)r;
	for (;;) {
		u8 *b = g_cb[i];
		unsigned have = g_cbn[i], need;
		if (!have)
			return;
		if (b[0] == 0x01) {
			if (have < 4)
				return;
			need = 4u + b[3];
		} else if (b[0] == 0x02 || b[0] == 0x05) {
			if (have < 5)
				return;
			need = 5u + ((b[3] | (u32)b[4] << 8) & (b[0] == 0x05 ? 0x3fff : 0xffff));
		} else if (b[0] == 0x03) {
			if (have < 4)
				return;
			need = 4u + b[3];
		} else {
			lbegin();
			ls("relais : octet inattendu de c");
			ld(i + 1);
			ls(" ");
			lx(b[0], 2);
			lend();
			need = 1;
			g_cbn[i]--;
			for (unsigned k = 0; k < g_cbn[i]; k++)
				b[k] = b[k + 1];
			continue;
		}
		if (need > sizeof(g_cb[i])) {
			cli_close(i, "paquet trop long");
			return;
		}
		if (have < need)
			return;
		host_packet(i, b, need);
		if (!g_cfd[i])
			return;
		g_cbn[i] -= need;
		for (unsigned k = 0; k < g_cbn[i]; k++)
			b[k] = b[k + need];
	}
}

/* kern.exec_inject += "libbtshim bluetoothd BlueTool" (kernel 0138: DYLD_INSERT_LIBRARIES at their next exec) */
static void inject_shim(void)
{
	char cur[640];
	size_t l = sizeof(cur) - 1;
	long r = sc6(SYS_sysctlbyname, (long)"kern.exec_inject", 16, (long)cur, (long)&l, 0, 0);
	if (r < 0) {
		lbegin();
		ls("injection : lecture de kern.exec_inject -> erreur ");
		ld(-r);
		ls(" (noyau sans 0138 ?) : bluetoothd ne viendra pas");
		lend();
		return;
	}
	if (l >= sizeof(cur))
		l = sizeof(cur) - 1;
	cur[l] = 0;
	unsigned n = (unsigned)slen(cur);
	for (unsigned k = 0; k + 9 <= n; k++)
		if (same(cur + k, "libbtshim", 9)) {
			say("injection : libbtshim deja dans kern.exec_inject");
			return;
		}
	const char *add = SHIM_LIB " bluetoothd BlueTool Preferences";
	unsigned al = (unsigned)slen(add);
	if (n + 3 + al + 1 > 512) {
		lbegin();
		ls("injection : kern.exec_inject trop plein (");
		ld(n);
		ls(" car.) : bluetoothd ne viendra pas");
		lend();
		return;
	}
	if (n) {
		cur[n++] = ' ', cur[n++] = ';', cur[n++] = ' ';
	}
	for (unsigned k = 0; k < al; k++)
		cur[n++] = add[k];
	cur[n] = 0;
	r = sc6(SYS_sysctlbyname, (long)"kern.exec_inject", 16, 0, 0, (long)cur, n + 1);
	lbegin();
	ls("injection : kern.exec_inject += \"");
	ls(add);
	ls("\" -> ");
	ld(r);
	ls(" (");
	ld(n);
	ls(" car. sur 511) : la librairie entre dans bluetoothd a sa prochaine relance (~10 s) ; lignes |bluetoothd| BT: shim[...]");
	lend();
}

static int hexv(char c)
{
	return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}
/* "aa:bb:cc:dd:ee:ff" -> a[0..5] in display order (a[0] = aa); 0 = ok */
static int parse_addr(const char *s, u8 *a)
{
	for (int k = 0; k < 6; k++) {
		int h = hexv(s[3 * k]), l = hexv(s[3 * k + 1]);
		if (h < 0 || l < 0 || (k < 5 && s[3 * k + 2] != ':'))
			return -1;
		a[k] = (u8)(h << 4 | l);
	}
	return 0;
}

/* the real address: boot-arg davincibtaddr=aa:bb:..., else the 17 first bytes of /private/var/local/fw/bt/bdaddr (cust),
 * else 02:50:49:58:45:4d = our ADT's mac-address-bluetooth0 (what MobileGestalt reports). Set by 0xFC14 (WCN3990:
 * qca_set_bdaddr, bytes MSB first), checked by Read_BD_ADDR, written to RELAY_ADDRFILE for btshim. */
static void set_bdaddr(void)
{
	u8 a[6] = { 0x02, 0x50, 0x49, 0x58, 0x45, 0x4d };
	const char *src = "defaut = mac-address-bluetooth0 de l ADT (aucune sauvegarde de persist sur le PC)";
	for (size_t i = 0; g_args[i]; i++)
		if ((i == 0 || g_args[i - 1] == ' ') && same(g_args + i, "davincibtaddr=", 14)) {
			if (parse_addr(g_args + i + 14, a) == 0)
				src = "boot-arg davincibtaddr";
			break;
		}
	if (src[0] == 'd' && src[1] == 'e') {
		char b[24];
		long fd = sc6(SYS_open, (long)"/private/var/local/fw/bt/bdaddr", O_RDONLY, 0, 0, 0, 0);
		if (fd >= 0) {
			long n = sc6(SYS_read, fd, (long)b, 17, 0, 0, 0);
			sc6(SYS_close, fd, 0, 0, 0, 0, 0);
			if (n == 17 && parse_addr(b, a) == 0)
				src = "/private/var/local/fw/bt/bdaddr";
		}
	}
	u8 ev[260];
	int ok = 0;
	for (int pass = 0; pass < 2 && !ok; pass++) {
		u8 p[6];
		for (int k = 0; k < 6; k++)
			p[k] = pass ? a[5 - k] : a[k];
		int r = cmd_cc(0xFC14, p, 6, ev, 1000, "adresse BD 0xFC14", 1, 0);
		spin_us(20000);
		if (cmd_cc(0x1009, 0, 0, ev, 1000, "adresse BD relue", 0, 0) == 0 && ev[1] >= 10 && ev[5] == 0) {
			ok = 1;
			for (int k = 0; k < 6; k++)
				if (ev[6 + k] != a[5 - k])
					ok = 0;
			lbegin();
			ls("BD_ADDR posee par 0xFC14 (");
			ls(pass ? "octets LSB d abord" : "octets MSB d abord");
			ls(", reponse ");
			ld(r);
			ls(") : relue ");
			for (int i = 5; i >= 0; i--) {
				lh(ev[6 + i], 2);
				if (i)
					ls(":");
			}
			ls(ok ? " = demandee, source : " : " != demandee ");
			if (ok)
				ls(src);
			lend();
		}
	}
	char s[18];
	for (int k = 0; k < 6; k++) {
		s[3 * k] = "0123456789abcdef"[a[k] >> 4];
		s[3 * k + 1] = "0123456789abcdef"[a[k] & 15];
		if (k < 5)
			s[3 * k + 2] = ':';
	}
	s[17] = '\n';
	sc6(SYS_unlink, (long)RELAY_ADDRFILE, 0, 0, 0, 0, 0);
	long fd = sc6(SYS_open, (long)RELAY_ADDRFILE, O_WRONLY | O_CREAT | O_TRUNC, 0644, 0, 0, 0);
	if (fd >= 0) {
		sc6(SYS_write, fd, (long)s, 18, 0, 0, 0);
		sc6(SYS_close, fd, 0, 0, 0, 0, 0);
		sc6(SYS_chmod, (long)RELAY_ADDRFILE, 0644, 0, 0, 0, 0);
	}
	if (!ok)
		say("BD_ADDR : la puce garde son adresse (0xFC14 sans effet visible) ; bluetoothd recoit quand meme celle du fichier");
}

struct sun_addr {
	u8 len, family;
	char path[104];
};

/* btd 8: libbtshim's launch counter (read only by libbtshim: bluetoothd's sandbox cannot write /private/var/run) */
static u32 g_nclients;
static void runs_store(u32 n)
{
	char s[12];
	unsigned k = sizeof(s);
	s[--k] = '\n';
	do {
		s[--k] = (char)('0' + n % 10);
		n /= 10;
	} while (n && k);
	long fd = sc6(SYS_open, (long)"/private/var/run/btshim-runs", O_WRONLY | O_CREAT | O_TRUNC, 0644, 0, 0, 0);
	if (fd >= 0) {
		sc6(SYS_write, fd, (long)(s + k), sizeof(s) - k, 0, 0, 0);
		sc6(SYS_close, fd, 0, 0, 0, 0, 0);
		sc6(SYS_chmod, (long)"/private/var/run/btshim-runs", 0644, 0, 0, 0, 0);
	}
}

static int relay(void)
{
	set_bdaddr();
	g_lfd = sc6(SYS_socket, 1 /* AF_UNIX */, 1 /* SOCK_STREAM */, 0, 0, 0, 0);
	if (g_lfd < 0) {
		lbegin();
		ls("relais : socket -> erreur ");
		ld(-g_lfd);
		lend();
		return 1;
	}
	struct sun_addr sa;
	memset(&sa, 0, sizeof(sa));
	sa.family = 1;
	const char *path = RELAY_SOCK;
	unsigned pl = (unsigned)slen(path);
	for (unsigned k = 0; k < pl; k++)
		sa.path[k] = path[k];
	sa.len = (u8)(2 + pl + 1);
	sc6(SYS_unlink, (long)path, 0, 0, 0, 0, 0);
	long r = sc6(SYS_bind, g_lfd, (long)&sa, sizeof(sa), 0, 0, 0);
	if (r >= 0)
		r = sc6(SYS_chmod, (long)path, 0666, 0, 0, 0, 0);
	if (r >= 0)
		r = sc6(SYS_listen, g_lfd, 4, 0, 0, 0, 0);
	if (r < 0) {
		lbegin();
		ls("relais : bind/chmod/listen ");
		ls(path);
		ls(" -> erreur ");
		ld(-r);
		lend();
		return 1;
	}
	lbegin();
	ls("RELAIS PRET : H4 servi sur ");
	ls(path);
	ls(" (0666) @");
	ld(g_baud);
	ls(" ; commandes fabricant simulees AVEC parametres de retour, sous-opcode 0xFCE9/0xFD23/0xFE2C/0xFE6E renvoye, scan Broadcom 0xFE37/0xFE29 traduit en scan LE standard pour la puce (btd 9), libbtshim aussi dans Reglages (btd 10), le reste vers la puce");
	lend();
	/* btd 8: the libbtshim launch counter. bt7 unlinked it here, but bluetoothd's sandbox cannot create or write
	 * /private/var/run/btshim-runs (bt7 read "launch 99" = open failed: 40 os_log lines, the info lines after
	 * DeviceManager init were lost). btd keeps it now: the number of relay clients so far, written at every
	 * connection; libbtshim only reads it (launch = clients so far + 1). */
	runs_store(0);
	{
		lbegin();
		ls("libbtshim : compteur de lancements /private/var/run/btshim-runs tenu par btd (0, puis +1 par client)");
		lend();
	}
	inject_shim();

	u64 tsum = now_us() + 10000000;
	u64 t_ready = now_us(), t_wait = t_ready + 30000000;
	u32 last = 0, n_wait = 0;
	for (;;) {
		int busy = 0;
		unsigned n;
		if (rx_poll())
			busy = 1;
		while (relay_next(&n)) {
			chip_packet(g_pkt, n);
			busy = 1;
		}
		u32 fds[32];
		memset(fds, 0, sizeof(fds));
		long maxfd = g_lfd;
		fds[g_lfd >> 5] |= 1u << (g_lfd & 31);
		for (int i = 0; i < NCLI; i++)
			if (g_cfd[i]) {
				long f = g_cfd[i] - 1;
				if (f < 1024) {
					fds[f >> 5] |= 1u << (f & 31);
					if (f > maxfd)
						maxfd = f;
				}
			}
		struct timeval tv;
		tv.tv_sec = 0;
		tv.tv_usec = busy ? 0 : 2000;
		long sr = sc6(SYS_select, maxfd + 1, (long)fds, 0, 0, (long)&tv, 0);
		if (sr > 0) {
			if (fds[g_lfd >> 5] & (1u << (g_lfd & 31))) {
				long c = sc6(SYS_accept, g_lfd, 0, 0, 0, 0, 0);
				if (c >= 0) {
					int slot = -1;
					for (int i = 0; i < NCLI; i++)
						if (!g_cfd[i]) {
							slot = i;
							break;
						}
					if (slot < 0) { /* full: the oldest goes */
						slot = 0;
						for (int i = 1; i < NCLI; i++)
							if (g_cseq[i] < g_cseq[slot])
								slot = i;
						cli_close(slot, "remplace (4 clients deja)");
					}
					g_cfd[slot] = c + 1;
					g_cseq[slot] = ++g_seq;
					g_cbn[slot] = 0;
					u32 pid = 0;
					u32 pl2 = sizeof(pid);
					sc6(SYS_getsockopt, c, 0 /* SOL_LOCAL */, 2 /* LOCAL_PEERPID */, (long)&pid, (long)&pl2, 0);
					g_cpid[slot] = pid;
					lbegin();
					ls("CLIENT c");
					ld(slot + 1);
					ls(" connecte (pid ");
					ld(pid);
					ls(", fd ");
					ld(c);
					ls(") : bluetoothd/BlueTool parle a la puce par btshim");
					lend();
					runs_store(++g_nclients);
				}
			}
			for (int i = 0; i < NCLI; i++)
				if (g_cfd[i] && g_cfd[i] - 1 < 1024) {
					long f = g_cfd[i] - 1;
					if (fds[f >> 5] & (1u << (f & 31))) {
						host_bytes(i);
						busy = 1;
					}
				}
		}
		u64 t = now_us();
		if (t > tsum) {
			tsum = t + 10000000;
			u32 tot = g_n_cmd + g_n_evt + g_n_aclin + g_n_aclout;
			if (tot != last) {
				last = tot;
				lbegin();
				ls("relais 10 s : ");
				ld(g_n_cmd);
				ls(" commandes (");
				ld(g_n_fwd);
				ls(" vers la puce, ");
				ld(g_n_fake);
				ls(" simulees), ");
				ld(g_n_evt);
				ls(" evenements (");
				ld(g_n_rew);
				ls(" reecrits), ACL ");
				ld(g_n_aclin);
				ls(" recus ");
				ld(g_n_aclout);
				ls(" emis, ");
				ld(g_n_drop);
				ls(" sans client ; scan : ");
				ld(g_n_inq);
				ls(" inquiry, ");
				ld(g_n_inqres);
				ls(" resultats, LE scan ");
				ls(g_scan_on ? "actif" : "arrete");
				ls(", ");
				ld(g_n_leadv);
				ls(" annonces LE, ");
				ld(g_n_conn);
				ls(" connexions ; scan traduit : ");
				ld(g_n_iscan);
				ls(" commandes internes, ");
				ld(g_n_ifail);
				ls(" refus/sans reponse ; journal puce ");
				ld(g_dbg);
				ls(" ; ACL octets ");
				ld(g_b_aclin);
				ls(" recus ");
				ld(g_b_aclout);
				ls(" emis, NOCP ");
				ld(g_n_nocp);
				ls(" ; appairage : ");
				ld(g_n_pairev);
				ls(" evenements, ");
				ld(g_n_spok);
				ls(" SSP reussis, ");
				ld(g_n_lkey);
				ls(" cles, ");
				ld(g_n_encon);
				ls(" chiffrements, ");
				ld(g_n_disc);
				ls(" deconnexions");
				lend();
				/* btd 13: flow line (credits, L2CAP, UART) */
				lbegin();
				ls("relais 10 s (flux) : credits ACL en vol max ");
				ld(g_cr_max_acl);
				ls("/");
				ld(g_cr_acl);
				ls(", LE max ");
				ld(g_cr_max_le);
				ls("/");
				ld(g_cr_le);
				ls(", depassements ");
				ld(g_cr_over);
				ls(" ; L2CAP : ");
				ld(g_l2_req);
				ls(" demandes de canal, ");
				ld(g_l2_ok);
				ls(" acceptees, ");
				ld(g_l2_ko);
				ls(" refusees ; UART : duplex integral ");
				ls(g_fdx ? "oui" : "non");
				ls(", debordements RX ");
				ld(g_rxovr);
				ls(", octets perdus ");
				ld(g_rxlost);
				ls(", emissions retenues ");
				ld(g_txst_n);
				ls(" (max ");
				ld(g_txst_max / 1000);
				ls(" ms)");
				lend();
			}
			iq_kick(); /* btd 9: an internal command left without answer is given up after 2 s */
		}
		/* btd 4: say it when no client came (bluetoothd stopped before its transport: see |bluetoothd| lines) */
		if (t > t_wait && n_wait < 8) {
			t_wait = t + 30000000;
			n_wait++;
			if (!g_seq) {
				lbegin();
				ls("relais : aucun client depuis ");
				ld((u32)((t - t_ready) / 1000000));
				ls(" s (bluetoothd n a pas ouvert le transport : lire ses lignes |bluetoothd| BT: shim et l adresse)");
				lend();
			}
		}
		if (busy)
			yield();
	}
	return 0;
}

/* ---------- btd 12: ACL data path check (before the relay) ----------
 * bt11 never carried ACL data ("ACL 0 recus 0 emis"): pairing, L2CAP, SDP and A2DP all ride on it, through the polled
 * GENI UART (64-byte FIFOs, RFR by hardware) at 3 Mbit/s, never tried with 1 KB packets either way. Write_Loopback_Mode
 * (0x1802) = 1 (local loopback): the controller opens an ACL connection to itself (Connection Complete) and sends back
 * every ACL packet the host gives it. 6 packets (4 x 1000 + 2 x 27 bytes, numbered, known pattern) one at a time, then
 * 6 in a burst (the chip answers while btd is still sending), each compared byte for byte; Write_Loopback_Mode = 0,
 * HCI_Reset. davincibtlb=0 skips it. Nothing reaches bluetoothd (it connects later and resets the chip itself). */
static void lb_send(u16 h, u8 i)
{
	u32 len = lb_len(i);
	u8 *b = g_lbp;
	b[0] = 0x02, b[1] = (u8)h, b[2] = (u8)((h >> 8) | 0x20), b[3] = (u8)len, b[4] = (u8)(len >> 8);
	b[5] = i;
	for (u32 k = 1; k < len; k++)
		b[5 + k] = (u8)(i * 7u + k);
	tx(b, 5 + len, 500);
	g_lb_sent++;
}

/* events while the looped packets come back: Number Of Completed Packets counted, the rest skipped */
static u32 g_lb_nocp;
static void lb_ev(const u8 *ev)
{
	if (ev[0] == 0x13 && ev[1] >= 5)
		g_lb_nocp += ev[5] | (u32)ev[6] << 8;
}
static void lb_wait(u32 want, long ms)
{
	u8 ev[260];
	u64 end = now_us() + (u64)ms * 1000;
	while (g_lb_rx < want && now_us() < end) {
		if (read_event(ev, 20))
			continue;
		lb_ev(ev);
	}
}
/* btd 13: frame what full duplex already pulled into g_rx (no FIFO read: a half duplex burst stays as in btd 12) */
static void lb_pump(void)
{
	u8 ev[260];
	while (h4_next(ev))
		lb_ev(ev);
}
static u32 lb_out(void)
{
	return g_lb_sent > g_lb_nocp ? g_lb_sent - g_lb_nocp : 0;
}
static u32 lb_got(u8 a, u8 b) /* packet numbers a..b-1 back intact */
{
	u32 n = 0;
	for (u8 i = a; i < b; i++)
		n += g_lb_got[i] ? 1 : 0;
	return n;
}
struct lb_res {
	u32 n, ok, ms, ovr, stn, stmax, maxout, lost;
};
static void lb_mark(struct lb_res *r, u64 t1, u32 o0, u32 s0, u32 l0)
{
	r->ms = (u32)((now_us() - t1) / 1000);
	r->ovr = g_rxovr - o0;
	r->stn = g_txst_n - s0;
	r->stmax = g_txst_max;
	r->lost = g_rxlost - l0;
}
/* a burst of up to 6 packets numbered first.., within the controller's free credits */
static void lb_burst(u16 h, u8 first, u32 acl_num, struct lb_res *r)
{
	lb_wait(g_lb_rx + 1000, 100); /* late packets and NOCP of the step before */
	u32 out = lb_out();
	u32 nb = acl_num > out ? acl_num - out : 0;
	if (nb > 6)
		nb = 6;
	u32 o0 = g_rxovr, s0 = g_txst_n, l0 = g_rxlost;
	g_txst_max = 0;
	u64 t1 = now_us();
	for (u8 i = first; i < first + nb; i++) {
		lb_send(h, i);
		lb_pump();
	}
	u64 tw = now_us() + 800000;
	while (lb_got(first, (u8)(first + nb)) < nb && now_us() < tw)
		lb_wait(g_lb_rx + 1, 20);
	r->n = nb;
	r->ok = lb_got(first, (u8)(first + nb));
	lb_mark(r, t1, o0, s0, l0);
}
/* btd 13: 60 packets of g_lb_big bytes, each sent only on a free credit (Read_Buffer_Size minus packets the controller
 * has not reported completed by Number_Of_Completed_Packets), as a host streams to a Broadcom (A2DP: ~40 KB/s) */
static void lb_stream(u16 h, u32 acl_num, struct lb_res *r)
{
	u8 ev[260];
	lb_wait(g_lb_rx + 1000, 100);
	u32 o0 = g_rxovr, s0 = g_txst_n, l0 = g_rxlost, mo = 0;
	g_txst_max = 0;
	u64 t1 = now_us(), end = t1 + 3000000;
	u8 i = 24;
	while (now_us() < end) {
		lb_pump();
		u32 out = lb_out();
		if (out > mo)
			mo = out;
		if (i < 84 && out < acl_num) {
			lb_send(h, i++);
			continue;
		}
		if (i >= 84 && lb_got(24, 84) >= 60)
			break;
		if (read_event(ev, 5) == 0)
			lb_ev(ev);
	}
	r->n = (u32)(i - 24);
	r->ok = lb_got(24, 84);
	r->maxout = mo;
	lb_mark(r, t1, o0, s0, l0);
}
static void lb_res_log(const char *what, const struct lb_res *r, int stream)
{
	ls(what);
	ld(r->ok);
	ls("/");
	ld(r->n);
	ls(" en ");
	ld(r->ms);
	ls(" ms");
	if (stream && r->ms) {
		ls(" (");
		ld((long)((u64)r->ok * g_lb_big * 8 / r->ms));
		ls(" kbit/s, credits en vol max ");
		ld(r->maxout);
		ls(")");
	}
	ls(", debordements RX ");
	ld(r->ovr);
	ls(", octets perdus ");
	ld(r->lost);
	ls(", emissions retenues ");
	ld(r->stn);
	ls(" (max ");
	ld(r->stmax / 1000);
	ls(" ms)");
}

static void loopback_check(void)
{
	u8 ev[260];
	u64 t0 = now_us();
	if (cmd_cc(0x1002, 0, 0, ev, 1000, "commandes supportees (boucle ACL)", 0, 0) != 0 || ev[5] != 0 || ev[1] < 4 + 17) {
		say("BOUCLE ACL : commandes supportees illisibles : essai saute");
		return;
	}
	u8 oct16 = ev[6 + 16];
	/* the controller's ACL buffers (host -> controller credits): the burst never sends more than the free credits */
	u32 acl_len = 1024, acl_num = 7;
	if (cmd_cc(0x1005, 0, 0, ev, 1000, "Read_Buffer_Size (boucle ACL)", 0, 0) == 0 && ev[5] == 0 && ev[1] >= 11) {
		acl_len = ev[6] | (u32)ev[7] << 8;
		acl_num = ev[9] | (u32)ev[10] << 8;
	}
	g_lb_big = acl_len < 1000 ? (acl_len > 27 ? acl_len : 28) : 1000;
	if (!(oct16 & 0x02)) {
		lbegin();
		ls("BOUCLE ACL : Write_Loopback_Mode absente de la puce (commandes, octet 16 = ");
		lx(oct16, 2);
		ls(") : essai saute");
		lend();
		return;
	}
	u8 m = 1;
	if (cmd(0x1802, &m, 1)) {
		say("BOUCLE ACL : Write_Loopback_Mode non envoyee");
		return;
	}
	int cc = -1;
	u16 h = 0;
	u32 nconn = 0;
	u64 end = now_us() + 1500000;
	while (now_us() < end && (cc < 0 || !h)) {
		if (read_event(ev, 50))
			continue;
		if (is_nop_cc(ev))
			continue;
		if (ev[0] == 0x0e && ev[1] >= 4 && ev[3] == 0x02 && ev[4] == 0x18)
			cc = ev[5];
		else if (ev[0] == 0x0f && ev[1] >= 4 && ev[4] == 0x02 && ev[5] == 0x18 && ev[2])
			cc = ev[2];
		else if (ev[0] == 0x03 && ev[1] >= 11) {
			nconn++;
			if (ev[2] == 0 && ev[11] == 1 && !h)
				h = (u16)((ev[3] | ev[4] << 8) & 0x0fff);
		}
	}
	u32 seq_ok = 0;
	u64 tseq = 0;
	struct lb_res rb, rc, ra;
	memset(&rb, 0, sizeof(rb));
	memset(&rc, 0, sizeof(rc));
	memset(&ra, 0, sizeof(ra));
	u32 fdx_relay = g_fdx;
	if (cc == 0 && h) {
		g_lb_h = h;
		g_lb_rx = g_lb_bad = g_lb_bytes = g_lb_nocp = g_lb_sent = 0;
		for (u32 k = 0; k < sizeof(g_lb_got); k++)
			g_lb_got[k] = 0;
		/* one by one, half duplex: as btd 12 (6/6 there) */
		g_fdx = 0;
		u64 t1 = now_us();
		for (u8 i = 0; i < 6; i++) {
			lb_send(h, i);
			lb_wait(g_lb_rx + 1, 300);
		}
		seq_ok = lb_got(0, 6);
		tseq = now_us() - t1;
		/* B: burst, full duplex (the fix) ; C: stream on credits, full duplex ; A: burst, half duplex (btd 12's way) */
		g_fdx = 1;
		lb_burst(h, 6, acl_num, &rb);
		lb_stream(h, acl_num, &rc);
		g_fdx = 0;
		lb_burst(h, 12, acl_num, &ra);
		lb_wait(g_lb_rx + 1000, 100);
	}
	g_fdx = fdx_relay;
	u32 rx = g_lb_rx, bytes = g_lb_bytes, bad = g_lb_bad;
	g_lb_h = 0;
	m = 0;
	u32 ndisc = 0;
	if (cmd(0x1802, &m, 1) == 0) {
		end = now_us() + 800000;
		int cc0 = -1;
		while (now_us() < end && (cc0 < 0 || ndisc < nconn)) {
			if (read_event(ev, 50))
				continue;
			if (ev[0] == 0x0e && ev[1] >= 4 && ev[3] == 0x02 && ev[4] == 0x18)
				cc0 = ev[5];
			else if (ev[0] == 0x05)
				ndisc++;
		}
	}
	int rs = cmd_cc(0x0C03, 0, 0, ev, 2000, "HCI_Reset (apres la boucle ACL)", 0, 0) == 0 && ev[5] == 0;
	int good = seq_ok == 6 && rb.n && rb.ok == rb.n && rc.ok == 60;
	if (cc == 0 && h) {
		lbegin();
		lb_res_log("BOUCLE ACL detail : rafale B (duplex integral) ", &rb, 0);
		lend();
		lbegin();
		lb_res_log("BOUCLE ACL detail : flux C sur credits (duplex integral, Read_Buffer_Size - paquets non acquittes par NOCP) ",
			   &rc, 1);
		lend();
		lbegin();
		lb_res_log("BOUCLE ACL detail : rafale A (demi-duplex = btd 12) ", &ra, 0);
		lend();
	}
	lbegin();
	ls("BOUCLE ACL : Write_Loopback_Mode -> statut ");
	lx((u32)(cc < 0 ? 0xff : cc), 2);
	ls(cc < 0 ? " (sans reponse)" : "");
	ls(", connexion ACL ");
	lx(h, 4);
	ls(" (");
	ld(nconn);
	ls(" Connection Complete) ; un par un : ");
	ld(seq_ok);
	ls("/6 (");
	ld(g_lb_big);
	ls(" et 27 o) en ");
	ld((long)(tseq / 1000));
	ls(" ms ; rafale duplex integral : ");
	ld(rb.ok);
	ls("/");
	ld(rb.n);
	ls(" ; flux sur credits : ");
	ld(rc.ok);
	ls("/60 ; rafale demi-duplex (btd 12) : ");
	ld(ra.ok);
	ls("/");
	ld(ra.n);
	ls(" ; tampons ACL de la puce ");
	ld(acl_num);
	ls(" x ");
	ld(acl_len);
	ls(" o ; ");
	ld(rx);
	ls(" paquets recus (");
	ld(bytes);
	ls(" o), ");
	ld(bad);
	ls(" abimes, NOCP ");
	ld(g_lb_nocp);
	ls(" ; HCI_Reset ");
	ls(rs ? "OK" : "ECHEC");
	ls(" ; ");
	ld((long)((now_us() - t0) / 1000));
	ls(" ms -> ");
	ls(good ? "CHEMIN ACL OK dans les deux sens (paquets de 1000 o)"
	   : cc == 0 && h ? "CHEMIN ACL DEFAILLANT (voir les nombres)" : "boucle non ouverte par la puce");
	if (good && ra.ok < ra.n)
		ls(" ; demi-duplex perd encore : cause = RX non lu pendant l emission, corrigee (relais en duplex integral)");
	lend();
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
	long obaud = arg_num("davincibtbaud", 3000000);
	if (baud_code((u32)obaud) < 0 || !hciflow)
		obaud = 115200;
	lbegin();
	ls("btd davinci 13 (WCN3990 par UART QUP0 SE3, relais bluetoothd, libbtshim 13 : 0x0C5B simulee, VSC Broadcom avec parametres de retour, sous-opcodes renvoyes, scan LE Broadcom traduit, libbtshim dans Reglages, boucle ACL, appairage journalise sans adresse, UART en duplex integral, credits ACL et L2CAP journalises) : davincibt=");
	ld(en);
	ls(", debit de travail ");
	ld(obaud);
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
	u64 tstart = now_us();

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
		spin_us(20000);
	}
	/* 2-3. clocks, pins */
	clocks_on();
	pins_qup03();
	/* 4. UART */
	if (geni_init()) {
		say("SE3 n est pas un UART utilisable : ETAPE 1 ECHEC (UART)");
		return 1;
	}
	/* 5. power pulses, 6a. SoC version at 115200 */
	if (power_pulses())
		return 1;
	if (soc_version((int)hciflow, 0)) {
		say("la puce ne repond pas a la demande de version : ETAPE 1 ECHEC (HCI)");
		return 1;
	}
	u64 tver = now_us();

	/* 6b. operating speed before the download (qca_setup order); on failure: power cycle, stay at 115200 */
	if (obaud != 115200 && !g_flow)
		say("CTS ignore (repli) : on reste a 115200");
	if (obaud != 115200 && g_flow && oper_speed((u32)obaud)) {
		say("debit rapide refuse : nouvelle mise sous tension, on reste a 115200");
		if (power_pulses() || soc_version((int)hciflow, 0)) {
			say("la puce ne repond plus apres le repli : ETAPE 1 ECHEC (HCI)");
			return 1;
		}
	}
	u64 tspd = now_us();

	/* 6c. firmware, when Martin's files are there */
	u64 tpatch = tspd, tnvm = tspd;
	if (usefw && g_romfv) {
		char p1[64], p2[64];
		const char *base = "/private/var/local/fw/bt/crbtfw";
		unsigned k = 0;
		for (; base[k]; k++)
			p1[k] = base[k];
		p1[k++] = "0123456789abcdef"[(g_romfv >> 4) & 0xf];
		p1[k++] = "0123456789abcdef"[g_romfv & 0xf];
		p1[k++] = '.', p1[k++] = 't', p1[k++] = 'l', p1[k++] = 'v', p1[k] = 0;
		base = "/private/var/local/fw/bt/crnv";
		for (k = 0; base[k]; k++)
			p2[k] = base[k];
		p2[k++] = "0123456789abcdef"[(g_romfv >> 4) & 0xf];
		p2[k++] = "0123456789abcdef"[g_romfv & 0xf];
		p2[k++] = '.', p2[k++] = 'b', p2[k++] = 'i', p2[k++] = 'n', p2[k] = 0;
		int pr = send_patch(p1);
		tpatch = now_us();
		if (pr == 0) {
			spin_us(10000); /* btqca: "give the controller some time to get ready to receive the NVM" */
			if (send_nvm(p2) < 0)
				say("NVM : ECHEC (on continue sur la ROM + rampatch)");
		} else if (pr < 0) {
			say("rampatch : ECHEC (on continue sur la ROM)");
		}
		tnvm = now_us();
	}

	/* 6d. HCI_Reset, Read_Local_Version_Information, Read_BD_ADDR (framed: the chip's ACL debug log is skipped) */
	u8 ev[260];
	int ok = 1;
	if (cmd_cc(0x0C03, 0, 0, ev, 2000, "HCI_Reset", 0, 0) != 0 || ev[1] < 4 || ev[5] != 0) {
		say("HCI_Reset sans Command Complete OK");
		ok = 0;
	} else {
		say("HCI_Reset : OK (statut 0x00)");
	}
	if (cmd_cc(0x1001, 0, 0, ev, 1000, "version locale", 0, 0) == 0 && ev[1] >= 12 && ev[5] == 0) {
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
		say("version locale : pas de Command Complete valable");
		ok = 0;
	}
	if (cmd_cc(0x1009, 0, 0, ev, 1000, "adresse BD", 0, 0) == 0 && ev[1] >= 10 && ev[5] == 0) {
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
		say("adresse BD : pas de Command Complete valable");
		ok = 0;
	}
	u64 tend = now_us();
	lbegin();
	ls("durees (ms) : mise en route+version ");
	ld((long)((tver - tstart) / 1000));
	ls(", debit ");
	ld((long)((tspd - tver) / 1000));
	ls(", rampatch ");
	ld((long)((tpatch - tspd) / 1000));
	ls(", NVM ");
	ld((long)((tnvm - tpatch) / 1000));
	ls(", reset+lectures ");
	ld((long)((tend - tnvm) / 1000));
	ls(" ; flux H4 : ");
	ld(g_acl);
	ls(" paquets ACL (");
	ld(g_dbg);
	ls(" journal 0x2edc, ");
	ld(g_aclbytes);
	ls(" o), ");
	ld(g_nop);
	ls(" CC NOP, ");
	ld(g_ibs);
	ls(" IBS, ");
	ld(g_noise);
	ls(" octets hors paquet, ");
	ld(g_unexp);
	ls(" evenements inattendus");
	lend();
	lbegin();
	ls(ok ? "ETAPE 1 OK : puce alimentee, firmware charge, HCI_Reset, version et adresse lues en "
	      : "ETAPE 1 PARTIELLE : la puce repond mais une commande HCI a echoue (voir lignes ci-dessus) apres ");
	ld((long)((tend - tstart) / 1000));
	ls(" ms @");
	ld(g_baud);
	ls(" (la puce reste allumee)");
	lend();
	/* btd 13: from here on (firmware in), the transmit path drains the RX FIFO while it sends (davincibtfdx=0: btd 12) */
	g_fdx = arg_num("davincibtfdx", 1) ? 1 : 0;
	/* 6e. btd 12: ACL data path check by controller loopback (davincibtlb=0: skipped) */
	if (ok && arg_num("davincibtlb", 1))
		loopback_check();
	/* 7. btd 3: permanent relay for Apple's bluetoothd (davincibtrelay=0: stop here, as btd 2) */
	if (!arg_num("davincibtrelay", 1))
		return 0;
	return relay();
}
