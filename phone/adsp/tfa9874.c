/*
 * SPDX-License-Identifier: MIT
 *
 * tfa9874.c: NXP TFA9874 speaker amplifier of the Xiaomi Mi 9T "davinci" (SM7150), userland.
 *
 * The TFA9874 is a "probus" (non-DSP) TFA2 device: its speaker-protection algorithm runs on the host
 * DSP (stock: Xiaomi CONFIG_SND_SOC_TFA9874_FOR_DAVI + TFA_NON_DSP_SOLUTION, AFE_PORT_ID_TFADSP_RX),
 * while the chip itself keeps its own hardware limits (OCP, OTP, UVP, OVP, battery safeguard, clip
 * control). This file does only what the stock kernel driver does over I2C for a probus device
 * (NXP tfa98xx: tfaRunStartup -> tfa98xx_init + tfa9874_specific + tfaContWriteRegsDev +
 * tfaContWriteRegsProf, tfa_dev_set_state(INIT_CF / OPERATING), tfa_dev_stop):
 *   - reset pulse on GPIO 67 (active high), probe at 0x34 on the QUP SE4 pins GPIO 53/54 (bit-banged),
 *   - I2C register reset + vendor "optimal settings" per revision + keys,
 *   - register/bitfield items of the device list and of profile 0 ("speaker") from tfa98xx.cnt
 *     (vendor.img /vendor/firmware/tfa98xx.cnt, copied into the cust overlay),
 *   - MANSCONF=1, PWDN=0 once the PRIMARY MI2S clocks run, AMPE=1 only when no protection is bypassed
 *     and no alarm is latched; AMPE=0 + PWDN=1 on stop or on any alarm.
 * It never writes BYPOCP, TSTOCP, BSSBY or any other protection bypass.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "adspd.h"

/* TFA9874 bitfields: (register << 8) | (pos << 4) | (len - 1), tfa9874_tfafieldnames.h */
#define BF_PWDN      0x0000u
#define BF_I2CR      0x0010u
#define BF_AMPE      0x0030u
#define BF_DCA       0x0040u
#define BF_BYPOCP    0x00b0u
#define BF_TSTOCP    0x00c0u
#define BF_MANSCONF  0x0120u
#define BF_AUDFS     0x0203u
#define BF_FRACTDEL  0x0255u
#define BF_CLKS      0x1170u
#define BF_MANSTATE  0x1433u
#define BF_BSSBY     0x50f0u
#define BF_HPFBYP    0x5150u
#define BF_CLIPCTRL  0x5222u
#define BF_AMPGAIN   0x5257u
#define BF_TDMSPKG   0x6163u
#define BF_MTPOTC    0xf000u
#define BF_MTPEX     0xf010u

#define TFA_REG_REV  0x03u

/* container descriptor types (tfa98xx_parameters.h, enum TfaDescriptorType) */
#define DSC_DEVICE   0u
#define DSC_PROFILE  1u
#define DSC_REGISTER 2u
#define DSC_STRING   3u
#define DSC_FILE     4u
#define DSC_PATCH    5u
#define DSC_BITFIELD 16u
#define DSC_DEFAULT  17u

static uint8_t *cnt;
static size_t cnt_len;
static uint32_t cnt_dev_off;     /* TfaDeviceList_t of device 0 */
static uint32_t cnt_prof_off;    /* TfaProfileList_t of profile 0 (0 = none) */
static uint8_t tfa_addr = DAVINCI_TFA_I2C_ADDR;
static uint16_t tfa_rev;
static bool tfa_found;
static bool tfa_configured;
static bool tfa_powered;
static bool tfa_amp_on;

static uint32_t
le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t
le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (p[1] << 8));
}

static int
cnt_dsc(uint32_t at, uint32_t *off, unsigned *type)
{
	uint32_t v;

	if ((size_t)at + 4u > cnt_len) {
		return -1;
	}
	v = le32(cnt + at);
	*off = v & 0xffffffu;
	*type = v >> 24;
	return 0;
}

static const char *
cnt_str(uint32_t at, unsigned type)
{
	if (type != DSC_STRING || at >= cnt_len || memchr(cnt + at, 0, cnt_len - at) == NULL) {
		return "?";
	}
	return (const char *)cnt + at;
}

/* ---- I2C register access (16-bit big-endian values, 8-bit addresses) with retries ---- */

static int
rd(uint8_t reg, uint16_t *v)
{
	for (int t = 0; t < 3; t++) {
		if (tfa_i2c_rd16(tfa_addr, reg, v) == 0) {
			return 0;
		}
		usleep(500);
	}
	return -1;
}

static int
wr(uint8_t reg, uint16_t v)
{
	for (int t = 0; t < 3; t++) {
		if (tfa_i2c_wr16(tfa_addr, reg, v) == 0) {
			return 0;
		}
		usleep(500);
	}
	return -1;
}

static int
bf_get(uint16_t bf, uint16_t *val)
{
	uint16_t r;
	unsigned pos = (bf >> 4) & 15u, len = (bf & 15u) + 1u;
	uint32_t mask = ((1u << len) - 1u) << pos;

	if (rd((uint8_t)(bf >> 8), &r) != 0) {
		return -1;
	}
	*val = (uint16_t)((r & mask) >> pos);
	return 0;
}

static int
bf_set(uint16_t bf, uint16_t val)
{
	uint16_t r;
	unsigned pos = (bf >> 4) & 15u, len = (bf & 15u) + 1u;
	uint32_t mask = ((1u << len) - 1u) << pos;

	if (rd((uint8_t)(bf >> 8), &r) != 0) {
		return -1;
	}
	r = (uint16_t)((r & ~mask) | (((uint32_t)val << pos) & mask));
	return wr((uint8_t)(bf >> 8), r);
}

static int
bf_val(uint16_t bf)
{
	uint16_t v;

	return bf_get(bf, &v) == 0 ? (int)v : -1;
}

/* ---- container (.cnt) ---- */

int
tfa9874_cnt_load(const char *path)
{
	struct stat st;
	uint32_t off;
	unsigned type;
	int fd;
	uint16_t ndev, nprof;

	fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0) {
		adsp_log("tfa9874: cnt %s missing (%s): amplifier stays off", path, strerror(errno));
		return -1;
	}
	if (fstat(fd, &st) != 0 || st.st_size < 64 || st.st_size > 262144) {
		adsp_log("tfa9874: cnt %s bad size", path);
		close(fd);
		return -1;
	}
	free(cnt);
	cnt = malloc((size_t)st.st_size);
	if (cnt == NULL || read(fd, cnt, (size_t)st.st_size) != (ssize_t)st.st_size) {
		close(fd);
		return -1;
	}
	close(fd);
	cnt_len = (size_t)st.st_size;
	cnt_dev_off = cnt_prof_off = 0;

	/* TfaContainer_t: "PM" "3_" "01", size, CRC, rev, customer[8], application[8], type[8], ndev, nprof, nlive, index[] */
	if (cnt[0] != 'P' || cnt[1] != 'M' || le32(cnt + 6) > cnt_len) {
		adsp_log("tfa9874: cnt %s: not a TFA container (id %c%c, size %u of %zu)", path, cnt[0], cnt[1],
		    le32(cnt + 6), cnt_len);
		return -1;
	}
	ndev = le16(cnt + 40);
	nprof = le16(cnt + 42);
	if (ndev < 1 || cnt_dsc(46, &off, &type) != 0 || type != DSC_DEVICE || (size_t)off + 12u > cnt_len) {
		adsp_log("tfa9874: cnt: no device list (ndev %u)", ndev);
		return -1;
	}
	cnt_dev_off = off;
	{
		unsigned len = cnt[off], bus = cnt[off + 1], dev = cnt[off + 2];
		unsigned items = 0, regs = 0, bfs = 0;
		char cust[9] = { 0 }, typ[9] = { 0 };

		memcpy(cust, cnt + 16, 8);
		memcpy(typ, cnt + 32, 8);
		if (bus != 0 || dev != DAVINCI_TFA_I2C_ADDR) {
			adsp_log("tfa9874: cnt device 0 is bus %u addr 0x%02x, the DT says I2C 0x%02x: refused", bus, dev,
			    DAVINCI_TFA_I2C_ADDR);
			return -1;
		}
		for (unsigned i = 0; i < len; i++) {
			uint32_t io;
			unsigned it;
			if (cnt_dsc(off + 12u + 4u * i, &io, &it) != 0 || io >= cnt_len) {
				adsp_log("tfa9874: cnt: item %u of device 0 out of the file", i);
				return -1;
			}
			items++;
			if (it == DSC_REGISTER) regs++;
			if (it == DSC_BITFIELD) bfs++;
			if (it == DSC_PROFILE && cnt_prof_off == 0) {
				cnt_prof_off = io;
			}
		}
		adsp_log("tfa9874: cnt %s: %zu B, customer '%s' type '%s', %u device(s) %u profile(s); device 0 at I2C 0x%02x: %u items (%u registers, %u bitfields)%s",
		    path, cnt_len, cust, typ, ndev, nprof, dev, items, regs, bfs,
		    cnt_prof_off ? "" : ", NO profile");
	}
	if (cnt_prof_off != 0) {
		uint32_t no;
		unsigned nt;
		if ((size_t)cnt_prof_off + 8u > cnt_len || cnt_dsc(cnt_prof_off + 4u, &no, &nt) != 0) {
			cnt_prof_off = 0;
		} else {
			adsp_log("tfa9874: cnt profile 0 '%s' (%u items, id 0x%x)", cnt_str(no, nt), cnt[cnt_prof_off],
			    (unsigned)le16(cnt + cnt_prof_off + 2));
		}
	}
	return 0;
}

/* tfaRunWriteRegister / tfaRunWriteBitfield of one item; returns 1 when written, 0 when skipped, -1 on error */
static int
cnt_apply_item(uint32_t io, unsigned it)
{
	if (it == DSC_REGISTER) {
		uint8_t a;
		uint16_t v, m, cur;
		if ((size_t)io + 5u > cnt_len) return -1;
		a = cnt[io];
		v = le16(cnt + io + 1);
		m = le16(cnt + io + 3);
		if (rd(a, &cur) != 0) return -1;
		cur = (uint16_t)((cur & ~m) | (v & m));
		return wr(a, cur) == 0 ? 1 : -1;
	}
	if (it == DSC_BITFIELD) {
		uint16_t v, f;
		if ((size_t)io + 4u > cnt_len) return -1;
		v = le16(cnt + io);
		f = le16(cnt + io + 2);
		/* never let a container clear a protection: these fields are not in the davinci cnt anyway */
		if (f == BF_BYPOCP || f == BF_TSTOCP || f == BF_BSSBY || f == BF_PWDN || f == BF_AMPE) {
			adsp_log("tfa9874: cnt bitfield 0x%04x=%u skipped (protection or power control)", f, v);
			return 0;
		}
		return bf_set(f, v) == 0 ? 1 : -1;
	}
	return 0;
}

/* ---- device ---- */

static void
tfa_reset_pulse_on(uint64_t tile, unsigned pin)
{
	/* NXP tfa98xx_ext_reset: reset-gpio high 5 ms then low (DT smartpa_enable_active: output-low) */
	tlmm_gpio_drive(tile, pin, 1);
	delay_ms(5);
	tlmm_gpio_drive(tile, pin, 0);
	delay_ms(20);
}

static int
tfa_scan_once(const char *variant)
{
	static const unsigned pins[2][2] = {
		{ DAVINCI_GPIO_SPK_I2C_SDA, DAVINCI_GPIO_SPK_I2C_SCL },
		{ DAVINCI_GPIO_SPK_I2C_SCL, DAVINCI_GPIO_SPK_I2C_SDA },
	};

	for (int k = 0; k < 2 && !tfa_found; k++) {
		davinci_i2c_select(pins[k][0], pins[k][1]);
		for (uint8_t a = 0x34; a <= 0x37 && !tfa_found; a++) {
			uint16_t rev = 0;
			if (spk_i2c_probe7(a) != 0) {
				continue;
			}
			tfa_addr = a;
			if (rd(TFA_REG_REV, &rev) != 0) {
				adsp_log("tfa9874: [%s] ACK at 0x%02x but REV read failed (SDA gpio%u SCL gpio%u)", variant, a,
				    pins[k][0], pins[k][1]);
				continue;
			}
			adsp_log_level(2, "tfa9874: [%s] I2C 0x%02x answers on SDA gpio%u SCL gpio%u: REV=0x%04x%s", variant, a,
			    pins[k][0], pins[k][1], rev,
			    (rev & 0xffu) == 0x74u ? " (TFA9874 ID read OK)" : " (NOT a TFA9874: amplifier left off)");
			if ((rev & 0xffu) == 0x74u) {
				tfa_rev = rev;
				tfa_found = true;
				return 0;
			}
		}
		adsp_log("tfa9874: [%s] no ACK at 0x34..0x37 with SDA gpio%u SCL gpio%u", variant, pins[k][0], pins[k][1]);
	}
	return tfa_found ? 0 : -1;
}

bool
tfa9874_found(void)
{
	return tfa_found;
}

int
tfa9874_probe(void)
{
	tfa_found = false;
	tfa_addr = DAVINCI_TFA_I2C_ADDR;
	/* son3: line levels as found (external pull-ups powered = SDA/SCL read 1), both candidate reset pins */
	adsp_log("tfa9874: idle: gpio53 cfg=0x%x in=%u, gpio54 cfg=0x%x in=%u, irq gpio56 in=%u, "
	    "gpio67 (NORTH) cfg=0x%x io=0x%x, gpio12 (SOUTH) cfg=0x%x io=0x%x",
	    rd32(DAVINCI_TLMM_WEST_PA + 0x1000ULL * DAVINCI_GPIO_SPK_I2C_SDA),
	    tlmm_gpio_read(DAVINCI_TLMM_WEST_PA, DAVINCI_GPIO_SPK_I2C_SDA),
	    rd32(DAVINCI_TLMM_WEST_PA + 0x1000ULL * DAVINCI_GPIO_SPK_I2C_SCL),
	    tlmm_gpio_read(DAVINCI_TLMM_WEST_PA, DAVINCI_GPIO_SPK_I2C_SCL),
	    tlmm_gpio_read(DAVINCI_TLMM_WEST_PA, DAVINCI_GPIO_TFA_IRQ),
	    rd32(DAVINCI_TLMM_NORTH_PA + 0x1000ULL * DAVINCI_GPIO_TFA_RESET),
	    rd32(DAVINCI_TLMM_NORTH_PA + 0x1000ULL * DAVINCI_GPIO_TFA_RESET + 4ULL),
	    rd32(DAVINCI_TLMM_SOUTH_PA + 0x1000ULL * DAVINCI_GPIO_TFA_RESET_B28),
	    rd32(DAVINCI_TLMM_SOUTH_PA + 0x1000ULL * DAVINCI_GPIO_TFA_RESET_B28 + 4ULL));

	/* A: board-id 0x27/0x29 (son2): reset gpio67 */
	davinci_i2c_set_delay(6);
	tfa_reset_pulse_on(DAVINCI_TLMM_NORTH_PA, DAVINCI_GPIO_TFA_RESET);
	if (tfa_scan_once("reset gpio67") == 0) {
		return 0;
	}
	/* B: board-id 0x28: reset gpio12 (on 0x27/0x29 gpio12 is the NFC enable: a pulse then low is harmless) */
	tfa_reset_pulse_on(DAVINCI_TLMM_SOUTH_PA, DAVINCI_GPIO_TFA_RESET_B28);
	if (tfa_scan_once("reset gpio12") == 0) {
		return 0;
	}
	/* C: both resets low, slow bus (~20 kHz), longer settle */
	delay_ms(50);
	davinci_i2c_set_delay(25);
	if (tfa_scan_once("slow bus") == 0) {
		davinci_i2c_set_delay(6);
		return 0;
	}
	davinci_i2c_set_delay(6);
	adsp_log_level(2, "tfa9874: NOT FOUND (resets gpio67 then gpio12, 0x34..0x37, both pin orders, 2 speeds): "
	    "SDA=%u SCL=%u now; amplifier stays off",
	    tlmm_gpio_read(DAVINCI_TLMM_WEST_PA, DAVINCI_GPIO_SPK_I2C_SDA),
	    tlmm_gpio_read(DAVINCI_TLMM_WEST_PA, DAVINCI_GPIO_SPK_I2C_SCL));
	return -1;
}

int
tfa9874_status(const char *tag, bool *fault)
{
	uint16_t r10 = 0, r11 = 0, r13 = 0, r14 = 0, r15 = 0, r16 = 0, r17 = 0, r00 = 0;
	int temp;
	bool alarm;

	if (!tfa_found) {
		return -1;
	}
	if (rd(0x00, &r00) || rd(0x10, &r10) || rd(0x11, &r11) || rd(0x13, &r13) || rd(0x14, &r14) ||
	    rd(0x15, &r15) || rd(0x16, &r16) || rd(0x17, &r17)) {
		adsp_log("tfa9874 [%s]: status read failed", tag);
		if (fault) *fault = true;
		return -1;
	}
	temp = (int)(r16 & 0x1ffu);
	if (temp >= 256) temp -= 512;
	/*
	 * son4: polarity of the TFA2 status flags (tfa9874_tfafieldnames.h bit names, LineageOS sm6150 lineage-20
	 * techpack/audio/asoc/codecs/tfa98xx/inc): reg 0x10 b0 VDDS = flag_por, b1 DCOCPOK = flag_bst_ocpok,
	 * b2 OTDS = flag_otpok, b3 OCDS = flag_ocp_alarm, b4 UVDS = flag_uvpok, b5 MANALARM = flag_man_alarm_state,
	 * b7 NOCLK = flag_lost_clk; reg 0x13 b8 OVDS = flag_ovpok; reg 0x14 MANSTATE 8 = alarm_state.
	 * OTDS/UVDS/OVDS are "OK" flags: 1 = fine, 0 = alarm (NXP tfa_dsp.c tfa_status: "!UVDS || !OVDS || !OTDS"
	 * = misc errors). son3 read them as active-high and refused a healthy chip. Same bits are checked as
	 * in son3, with the right polarity, plus the manager's own alarm state.
	 */
	{
		unsigned otpok = (r10 >> 2) & 1u, ocp = (r10 >> 3) & 1u, uvpok = (r10 >> 4) & 1u, manalarm = (r10 >> 5) & 1u;
		unsigned ovpok = (r13 >> 8) & 1u, manstate = (r14 >> 3) & 15u;

		alarm = otpok == 0 || uvpok == 0 || ovpok == 0 || ocp != 0 || manalarm != 0 || manstate == 8u;
		adsp_log("tfa9874 [%s]: MANSTATE=%u PWDN=%u AMPE=%u CLKS=%u PLLS=%u AMPS=%u SWS=%u NOCLK=%u TDMERR=%u TDMSTAT=%u "
		    "OTPOK=%u OCP=%u UVPOK=%u OVPOK=%u MANALARM=%u BSTOCPOK=%u POR=%u CLIP=%u DCIL=%u temp=%d C vbat_raw=%u vddp=%u mV -> %s",
		    tag, manstate, r00 & 1u, (r00 >> 3) & 1u, (r11 >> 7) & 1u, (r11 >> 6) & 1u, (r11 >> 14) & 1u,
		    (r11 >> 13) & 1u, (r10 >> 7) & 1u, (r10 >> 6) & 1u, (r11 >> 9) & 7u, otpok, ocp, uvpok, ovpok, manalarm,
		    (r10 >> 1) & 1u, r10 & 1u, (r13 >> 9) & 1u, r11 & 1u, temp, r15 & 0x3ffu,
		    (unsigned)((r17 & 0x3ffu) * 13000u / 1023u), alarm ? "ALARM" : "ok (no alarm)");
	}
	if (fault) *fault = alarm;
	return 0;
}

int
tfa9874_configure(void)
{
	static const struct { uint16_t rev; uint8_t n; uint8_t reg[16]; uint16_t val[16]; } optimal[] = {
		/* tfa9874_specific (NXP tfa_init.c), generated optimal settings per revision */
		{ 0x0a74, 16, { 0x02, 0x51, 0x52, 0x58, 0x61, 0x66, 0x6f, 0x70, 0x73, 0x74, 0x75, 0x83, 0x84, 0x85, 0x88, 0xc4 },
		  { 0x22a8, 0x0020, 0x57dc, 0x16a4, 0x0110, 0x0701, 0x00a3, 0x07f8, 0x0007, 0x5068, 0x0d28, 0x0594, 0x0001, 0x0001, 0x0000, 0x2001 } },
		{ 0x0b74, 16, { 0x02, 0x51, 0x52, 0x58, 0x61, 0x66, 0x6f, 0x70, 0x73, 0x74, 0x75, 0x83, 0x84, 0x85, 0x88, 0xc4 },
		  { 0x22a8, 0x0020, 0x57dc, 0x16a4, 0x0110, 0x0701, 0x00a3, 0x07f8, 0x0047, 0x5068, 0x0d28, 0x0595, 0x0001, 0x0001, 0x0000, 0x2001 } },
		{ 0x0c74, 13, { 0x02, 0x52, 0x53, 0x56, 0x61, 0x6f, 0x70, 0x73, 0x74, 0x75, 0x80, 0x83, 0x84 },
		  { 0x22c8, 0x57dc, 0x003e, 0x0400, 0x0110, 0x00a5, 0x07f8, 0x0047, 0x5098, 0x8d28, 0x0000, 0x0799, 0x0081 } },
	};
	uint16_t audfs = 0, fractdel = 0, fb = 0;
	unsigned n_opt = 0, n_dev = 0, n_prof = 0;
	int err = 0;

	tfa_configured = false;
	if (!tfa_found || cnt == NULL || cnt_dev_off == 0) {
		adsp_log("tfa9874: configure skipped (found=%d cnt=%d)", tfa_found ? 1 : 0, cnt != NULL ? 1 : 0);
		return -1;
	}
	/* tfaRunStartup: keep AUDFS/FRACTDEL across the register reset */
	(void)bf_get(BF_AUDFS, &audfs);
	(void)bf_get(BF_FRACTDEL, &fractdel);
	/* tfa98xx_init: I2CR=1 resets all I2C registers (whole register written, as NXP does) */
	err |= wr(0x00, 1u << 1);
	delay_ms(2);
	/* tfa9874_specific: unlock key 1 and key 2, then the optimal settings of this revision */
	err |= wr(0x0f, 0x5a6b);
	err |= rd(0xfb, &fb);
	err |= wr(0xa0, (uint16_t)(fb ^ 0x005au));
	err |= wr(0x0f, 0x5a6b);
	err |= wr(0xa1, 0x005a);
	err |= wr(0x0f, 0x0000);
	for (size_t i = 0; i < sizeof(optimal) / sizeof(optimal[0]); i++) {
		if (optimal[i].rev != tfa_rev) continue;
		for (unsigned k = 0; k < optimal[i].n; k++) {
			err |= wr(optimal[i].reg[k], optimal[i].val[k]);
			n_opt++;
		}
	}
	if (n_opt == 0) {
		adsp_log("tfa9874: no optimal settings for REV 0x%04x (NXP table has 0a74/0b74/0c74): POR values kept", tfa_rev);
	}
	err |= bf_set(BF_AUDFS, audfs);
	err |= bf_set(BF_FRACTDEL, fractdel);

	/* tfaContWriteRegsDev: device list until a patch, file or profile */
	for (unsigned i = 0; i < cnt[cnt_dev_off]; i++) {
		uint32_t io;
		unsigned it;
		int r;
		if (cnt_dsc(cnt_dev_off + 12u + 4u * i, &io, &it) != 0) break;
		if (it == DSC_PATCH || it == DSC_FILE || it == DSC_PROFILE) break;
		r = cnt_apply_item(io, it);
		if (r < 0) { err |= 1; break; }
		n_dev += (unsigned)r;
	}
	/* tfaContWriteRegsProf: profile 0 until its default section */
	if (cnt_prof_off != 0) {
		unsigned plen = cnt[cnt_prof_off];
		for (unsigned i = 0; i + 1u < plen; i++) {
			uint32_t io;
			unsigned it;
			int r;
			if (cnt_dsc(cnt_prof_off + 8u + 4u * i, &io, &it) != 0) break;
			if (it == DSC_DEFAULT) break;
			r = cnt_apply_item(io, it);
			if (r < 0) { err |= 1; break; }
			n_prof += (unsigned)r;
		}
	}
	/* stay powered down with the amplifier off until the I2S clocks run */
	err |= bf_set(BF_AMPE, 0);
	err |= bf_set(BF_PWDN, 1);
	/*
	 * son4: BSSBY (0x50f0, bit name bypass_clipper, "Bypass battery safeguard") reads 1 after the I2C reset: it is
	 * the chip's own default, neither the NXP optimal settings of REV 0x0c74 nor the Xiaomi cnt write it. We turn
	 * the battery safeguard ON (BSSBY=0): one more protection than stock, never one less. AMPE stays refused
	 * unless BYPOCP, TSTOCP and BSSBY all read 0 (unchanged rule).
	 */
	err |= bf_set(BF_BSSBY, 0);
	adsp_log("tfa9874: battery safeguard enabled (BSSBY write 0 -> reads %d; BSSCR=%d BSST=%d BSSRL=%d BSSRR=%d BSSHY=%d)",
	    bf_val(BF_BSSBY), bf_val(0x5001u), bf_val(0x5023u), bf_val(0x5061u), bf_val(0x5091u), bf_val(0x50b1u));
	adsp_log("tfa9874: configured REV 0x%04x: %u optimal-setting writes, %u cnt device items, %u profile items; AUDFS=%d (8 = 48 kHz) DCA=%d TDMSPKG=%d AMPGAIN=%d CLIPCTRL=%d HPFBYP=%d MTPOTC=%d MTPEX=%d%s",
	    tfa_rev, n_opt, n_dev, n_prof, bf_val(BF_AUDFS), bf_val(BF_DCA), bf_val(BF_TDMSPKG), bf_val(BF_AMPGAIN),
	    bf_val(BF_CLIPCTRL), bf_val(BF_HPFBYP), bf_val(BF_MTPOTC), bf_val(BF_MTPEX), err ? " (I2C ERRORS)" : "");
	adsp_log("tfa9874: protections: BYPOCP=%d TSTOCP=%d BSSBY=%d (all must read 0); impedance/excursion model: host DSP algorithm (TFADSP) not loaded, chip limits only",
	    bf_val(BF_BYPOCP), bf_val(BF_TSTOCP), bf_val(BF_BSSBY));
	if (err == 0) {
		tfa_configured = true;
	}
	return err ? -1 : 0;
}

int
tfa9874_power_up(unsigned wait_ms)
{
	uint64_t t0 = now_ms();
	uint16_t clks = 0;

	if (!tfa_configured) {
		return -1;
	}
	/* tfa_dev_set_state(TFA_STATE_INIT_CF) for a probus TFA2: MANSCONF=1 then PWDN=0, wait for CLKS */
	if (bf_set(BF_MANSCONF, 1) != 0 || bf_set(BF_PWDN, 0) != 0) {
		adsp_log("tfa9874: power-up write failed");
		return -1;
	}
	tfa_powered = true;
	while (now_ms() - t0 < wait_ms) {
		if (bf_get(BF_CLKS, &clks) == 0 && clks == 1) {
			break;
		}
		delay_ms(5);
	}
	adsp_log("tfa9874: PWDN=0 MANSCONF=1: clocks %s after %llu ms", clks ? "STABLE" : "NOT stable",
	    (unsigned long long)(now_ms() - t0));
	/* son4: son3 read AMPE=1 AMPS=1 right after power-up although AMPE=0 was written: write it again and say it */
	if (bf_val(BF_AMPE) != 0) {
		int e = bf_set(BF_AMPE, 0);
		adsp_log("tfa9874: AMPE read 1 after power-up: AMPE=0 written again (%s, now %d)", e == 0 ? "ok" : "I2C error",
		    bf_val(BF_AMPE));
	}
	tfa_amp_on = false;
	(void)tfa9874_status("power-up", NULL);
	return clks ? 0 : -1;
}

int
tfa9874_amp_enable(bool on)
{
	bool fault = false;

	if (!tfa_found) {
		return -1;
	}
	if (!on) {
		int e = bf_set(BF_AMPE, 0);
		tfa_amp_on = false;
		adsp_log("tfa9874: AMPE=0 (%s)", e == 0 ? "ok" : "I2C error");
		return e;
	}
	if (!tfa_configured || !tfa_powered) {
		adsp_log("tfa9874: AMPE=1 refused (configured=%d powered=%d)", tfa_configured ? 1 : 0, tfa_powered ? 1 : 0);
		return -1;
	}
	/* first read clears stale sticky flags of the power-up, the second must be clean */
	(void)tfa9874_status("pre-amp clear", NULL);
	if (tfa9874_status("pre-amp", &fault) != 0 || fault) {
		adsp_log("tfa9874: AMPE=1 refused: alarm latched before the amplifier start");
		return -1;
	}
	if (bf_val(BF_BYPOCP) != 0 || bf_val(BF_TSTOCP) != 0 || bf_val(BF_BSSBY) != 0) {
		adsp_log("tfa9874: AMPE=1 refused: a protection bypass reads set");
		return -1;
	}
	/* tfa_dev_set_state(TFA_STATE_OPERATING) for a probus TFA2: PWDN=0, MANSCONF=1, AMPE=1 (no mute op for 9874) */
	if (bf_set(BF_PWDN, 0) != 0 || bf_set(BF_MANSCONF, 1) != 0 || bf_set(BF_AMPE, 1) != 0) {
		adsp_log("tfa9874: AMPE=1 write failed");
		return -1;
	}
	tfa_amp_on = true;
	adsp_log("tfa9874: AMPE=1 accepted (no alarm, BYPOCP=0 TSTOCP=0 BSSBY=0)");
	delay_ms(30);
	(void)tfa9874_status("amp on", NULL);
	return 0;
}

int
tfa9874_power_down(void)
{
	int e = 0;

	if (!tfa_found) {
		return -1;
	}
	/* tfa_dev_stop + tfa98xx_powerdown (PLMA5337: AMPE=0 with PWDN=1 on TFA2) */
	e |= bf_set(BF_AMPE, 0);
	e |= bf_set(BF_PWDN, 1);
	tfa_amp_on = false;
	tfa_powered = false;
	adsp_log("tfa9874: powered down (AMPE=0 PWDN=1) %s", e ? "with I2C errors" : "ok");
	(void)tfa9874_status("off", NULL);
	return e ? -1 : 0;
}

bool
tfa9874_is_on(void)
{
	return tfa_amp_on;
}
