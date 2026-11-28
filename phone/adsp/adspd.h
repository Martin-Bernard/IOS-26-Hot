/*
 * SPDX-License-Identifier: MIT
 *
 * adspd.h: Userland Qualcomm SM8150 LPASS ADSP loader, multi-channel GLINK,
 * QRTR pd-mapper/tftp, APR v2 (Q6Core/Q6AFE/Q6ADM/Q6ASM + MVM/CVS/CVP voice),
 * and Maxim MAX98927L/R stereo speaker amplifier driver for RMX1931.
 */
#ifndef HOT_ADSPD_H
#define HOT_ADSPD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "../audio/hot_audio.h"

/* ---- File paths ---- */
#ifdef ADSPD_BOARD_DAVINCI
/* davinci: adsp.mdt/.bNN + adspr/adsps/adspua.jsn from the cust partition overlay (NON-HLOS.bin IMAGE/adsp*) */
#define ADSP_FW_DIR                 "/var/local/fw/adsp"
#else
#define ADSP_FW_DIR                 "/var/local/fw/modem"
#endif
#define ADSP_LOG_PATH               "/var/local/adspd.log"
#define ADSP_STATUS_PATH            "/var/local/adsp-status.json"
#define ADSP_OFF_PATH               "/var/local/adspd.off"
#define QRTR_MUX_SOCK_PATH          "/var/run/hot-qrtr.sock"
#define VOICE_CALL_STATE_PATH       "/tmp/hot-voice-call.state"

/* ---- SM8150 LPASS / ADSP hardware constants ---- */
#define PAS_ADSP                    1u
#ifdef ADSPD_BOARD_DAVINCI
/*
 * Xiaomi Mi 9T "davinci" (SM7150), values from the stock ROM device tree (davinci-miui.dts V12.1.4.0):
 *   pil_adsp_region@95700000 size 0x2600000 (qcom,lpass@62400000 pas-id 1); adsp.mdt PT_LOADs are
 *   relocatable, linked at 0x93c00000 and span exactly 0x2600000.
 *   qcom,glink lpass: mboxes = <&apcs 24>; qcom,smp2p-adsp: qcom,ipc = <&apcs_ipc 0 26> (0x1a).
 *   SMEM 0x86000000/0x200000, APCS IPC 0x17c0000c, AOSS QMP 0xc300000 (irq-mask 1), cmd-db 0xc3f000c,
 *   TCSR mutex 0x1f40000 lock 3, lcx.lvl/lmx.lvl/cx.lvl: same as SM8150.
 * XNU only manages the high DRAM bank on davinci; the PAS metadata goes to low RAM below 4 GiB
 * (like Android's scm DMA buffer), in 0xC0000000..0xC4000000 (no DT reservation, under the GPU at
 * 0xC4000000, wland at 0xE0000000).
 * This build only boots the ADSP and opens GLINK IPCRTR + apr_audio_svc, then asks Q6Core for AVCS
 * readiness: no SMMU, TLMM, I2C or amplifier access (those are SM8150/RMX1931 addresses).
 */
#define ADSP_CARVEOUT_PA            0x95700000ULL
#define ADSP_CARVEOUT_SIZE          0x02600000ULL /* 38 MiB */
#define ADSP_META_PA                0xC0100000ULL
#define ADSP_META_MAX               0x00100000ULL
#else
#define ADSP_CARVEOUT_PA            0x9b200000ULL
#define ADSP_CARVEOUT_SIZE          0x01e00000ULL /* 30 MiB */
#endif

/*
 * Uncached <4 GiB HLOS DRAM audio DMA pool at 0xC3800000 (56 MiB inside the
 * 64 MiB 0xC0000000..0xC4000000 window, well above ABL's ~28 MiB unpacked boot
 * ramdisk at 0xC0000000 so no stale CPU cache lines exist, and below sweet_gpu.c
 * 0xC4000000..0xE0000000 and wland 0xE0000000..0xE1000000). LPASS Q6 uses
 * msm_audio_ion IOVA 0x10000000 + (cb_idx << 32) where SID 0x1b21 maps via
 * (1ULL << 32) through our apps_smmu 3-level Stage-1 page tables.
 */
#define ADSP_DMA_PA                 0xC3800000ULL
#define ADSP_DMA_IOVA               0x10000000u   /* msm_audio_ion va_start (bit 31=0) */
#define ADSP_DMA_PERIODS            8u
#define ADSP_DMA_PERIOD_ALLOC       4096u
#define ADSP_DMA_TOTAL_BYTES        (ADSP_DMA_PERIODS * ADSP_DMA_PERIOD_ALLOC) /* 32768 B */
#define ADSP_PCM_PERIOD_FRAMES      960u  /* 20 ms @ 48 kHz */
#define ADSP_PCM_PERIOD_BYTES       (ADSP_PCM_PERIOD_FRAMES * HAKIOS_AUDIO_FRAME) /* 3840 B */
#define ADSP_DSP_IOVA_HIGH          0x00000001u

/* 3-level VMSAv8-64 Stage-1 page tables (qcom,use-3-lvl-tables) for apps_smmu */
#define ADSP_SMMU_PT_PA             0xC3808000ULL /* L1 table */
#define ADSP_SMMU_L2_PA             0xC3809000ULL /* L2 table (0x10000000..0x101FFFFF) */
#define ADSP_SMMU_L3_PA             0xC380A000ULL /* L3 4 KiB pages -> 0xC3800000 */
#define ADSP_SMMU_PT_SIZE           0x00001000ULL

/*
 * FastRPC static PD ("audiopd") & reverse-RPC buffers in <4 GiB unmanaged DRAM:
 *   - 0xC0010000..0xC0014000 (16 KiB): sync CREATE_STATIC / listener_init2 page
 *   - 0xC0014000..0xC0024000 (64 KiB): async adsp_listener_next2 reverse-RPC page
 *   - 0xC0400000..0xC0800000 (4 MiB, 4 MiB-aligned per live.dtb adsp_region):
 *     remote heap hyp_assigned to {HLOS, MSS_MSA, SSC_Q6, ADSP_Q6} RWX (2 MiB passed
 *     to FASTRPC_INIT_CREATE_STATIC as pure 32-bit PA).
 *   adsprpc-smd (SID 0x1b23) maps invoke pages via cb=3 -> (3ULL << 32).
 */
#define ADSP_FASTRPC_CB_HIGH        0x00000003u
#define ADSP_FASTRPC_MSG_PA         0xC0010000ULL
#define ADSP_FASTRPC_MSG_SIZE       0x00004000ULL
#define ADSP_FASTRPC_LST_PA         0xC0014000ULL
#define ADSP_FASTRPC_LST_SIZE       0x00010000ULL
#define ADSP_FASTRPC_HEAP_PA        0xC0400000ULL
#define ADSP_FASTRPC_HEAP_HYP_SIZE  0x00400000ULL
#define ADSP_FASTRPC_HEAP_SIZE      0x00200000ULL

/* SMEM & APCS IPC doorbells (live.dtb verified: qcom,smem@86000000) */
#define SMEM_BASE_PA                0x86000000ULL
#define SMEM_SIZE_BYTES             0x00200000ULL
#define SMEM_HOST_APPS              0u
#define SMEM_HOST_ADSP              2u
#define SMEM_HOST_GLOBAL            0xfffeU

#define APCS_IPC_PA                 0x17c0000cULL
#define IPC_BIT_AOSS                0u
#ifdef ADSPD_BOARD_DAVINCI
#define IPC_BIT_ADSP_GLINK          24u  /* davinci: mboxes = <0x93 0x18> */
#define IPC_BIT_ADSP_SMP2P          26u  /* davinci: qcom,ipc = <0x99 0x00 0x1a> */
#else
#define IPC_BIT_ADSP_GLINK          8u   /* mboxes = <&apss_shared 8> */
#define IPC_BIT_ADSP_SMP2P          10u  /* qcom,ipc = <&apss_shared 0 10> */
#endif

#define SMP2P_ADSP_OUT_ITEM         429u /* master-kernel */
#define SMP2P_ADSP_IN_ITEM          443u /* slave-kernel */

/* apps_smmu@15000000 stream ID for msm_audio_ion (live.dtb: iommus = <0x26 0x1b21 0x00>) */
#define APPS_SMMU_PA                0x15000000ULL
#define ADSP_AUDIO_SMMU_SID         0x1b21u
#define ADSP_AUDIO_SMMU_MASK        0x0000u

/* SM8150 TLMM tiles (pinctrl-sm8150.c verified) */
#define TLMM_WEST_PA                0x03100000ULL
#define TLMM_EAST_PA                0x03500000ULL
#define TLMM_NORTH_PA               0x03900000ULL
#define TLMM_SOUTH_PA               0x03d00000ULL
#define TLMM_GPIO_STRIDE            0x1000ULL

/* RMX1931 Quaternary MI2S & MAX98927 GPIOs (live.dtb verified) */
#define GPIO_QUAT_MI2S_SCK          137u /* SOUTH, func 1 */
#define GPIO_QUAT_MI2S_WS           138u /* SOUTH, func 1 */
#define GPIO_QUAT_MI2S_DATA0        139u /* SOUTH, func 1 (DIN / SD0) */
#define GPIO_QUAT_MI2S_DATA1        140u /* SOUTH, func 1 (DOUT / SD1) */

#define GPIO_SPK_I2C_SDA            51u  /* SOUTH (qup4_i2c SDA) */
#define GPIO_SPK_I2C_SCL            52u  /* SOUTH (qup4_i2c SCL) */
#define GPIO_MAX98927L_RESET        148u /* SOUTH, active-low */
#define GPIO_MAX98927R_RESET        37u  /* NORTH, active-low */

#define MAX98927L_I2C_ADDR          0x39u
#define MAX98927R_I2C_ADDR          0x3au

#ifdef ADSPD_BOARD_DAVINCI
/*
 * davinci (SM7150 = sdmmagpie TLMM at 0x3400000: WEST +0x100000, NORTH +0x500000, SOUTH +0x900000,
 * pinctrl-sdmmagpie.c; NORTH 0x03900000 already proven by the davinci touch patch 0153), stock DT:
 *   PRIMARY MI2S (dai mi2s dev-id 0, rx-lines 0x1 = SD0, tx-lines 0x2 = SD1, 48 kHz 2 ch S24_LE in
 *   mixer_paths_overlay_static.xml): sck gpio49, ws gpio50 (pri_mi2s_ws), data1 gpio51, data0 gpio52,
 *   all WEST function 1, 8 mA, no pull.
 *   NXP TFA9874 "nxp,tfa98xx" @0x34 on qupv3_se4_i2c (i2c@890000, gpio53/54 function qup04, bit-banged
 *   here in GPIO mode), reset-gpio 67 (NORTH, active high), irq-gpio 56 (WEST).
 *   Audio TBU GDSC: hlos1_vote_aggre_noc_mmu_audio_tbu_gdsc reg 0x17d030 (SM8150: 0x17d040).
 */
#define DAVINCI_TLMM_WEST_PA        0x03500000ULL
#define DAVINCI_TLMM_NORTH_PA       0x03900000ULL
#define DAVINCI_GPIO_PRI_MI2S_SCK   49u
#define DAVINCI_GPIO_PRI_MI2S_WS    50u
#define DAVINCI_GPIO_PRI_MI2S_D1    51u
#define DAVINCI_GPIO_PRI_MI2S_D0    52u
#define DAVINCI_GPIO_SPK_I2C_SDA    53u
#define DAVINCI_GPIO_SPK_I2C_SCL    54u
#define DAVINCI_GPIO_TFA_IRQ        56u
#define DAVINCI_GPIO_TFA_RESET      67u
#define DAVINCI_TFA_I2C_ADDR        0x34u
#define DAVINCI_TFA_CNT_PATH        "/var/local/fw/tfa/tfa98xx.cnt"
/*
 * son3: the stock dtbo.img has three DAVINCI overlays: board-id 0x27 and 0x29 put the TFA98xx reset on gpio67
 * (NFC nq-ven on gpio12), board-id 0x28 swaps them (TFA reset gpio12 SOUTH, NFC ven gpio67). son2 pulsed gpio67
 * only and got no ACK at 0x34: probe both, gpio12 second.
 */
#define DAVINCI_TLMM_SOUTH_PA       0x03D00000ULL
#define DAVINCI_GPIO_TFA_RESET_B28  12u
/*
 * son3: ADSP sensors PD (sensor_process) dies ~40 s after the ADSP boots ("USER-PD DOG detects stalled
 * initialization") unless an HLOS FastRPC client attaches to it (Linux: hexagonrpcd -s = INIT_ATTACH_SNS) and
 * serves its apps_std file calls. FastRPC session of the ADSP channel: adsprpc-smd compute-cb SID 0x1b23
 * (davinci-miui.dts 3749-3754, cb = SID & 0xf = 3). Files from vendor.img / persist.img / dspso.bin in cust.
 */
#define DAVINCI_FASTRPC_SMMU_SID    0x1b23u
#define ADSP_SMMU_L2B_PA            0xC380B000ULL /* L2 table for IOVA 0xC0000000.. (identity 2 MiB block) */
#define DAVINCI_FASTRPC_WIN_PA      0xC0000000ULL /* FastRPC buffers 0xC0010000..0xC0024000 inside */
#define DAVINCI_SNS_ROOT            "/var/local/fw/sensors"
#define DAVINCI_SNS_RW              "/var/local/sns/registry"
/* son3: iOS sound (HotAudio.driver -> /tmp/hot-audio.shm) on the speaker: digital ceiling -15 dBFS peak
 * (davincihotdb=15..40), amplifier on only with signal, any TFA alarm = amp off; 180 s continuous cap. */
#define DAVINCI_HOT_DB_MIN          15u
#define DAVINCI_HOT_AMP_MAX_MS      180000u
#endif

/* ---- Daemon runtime telemetry (/var/local/adsp-status.json) ---- */
struct adsp_status {
	int      pid;
	bool     adsp_booted;
	bool     smp2p_ready;
	bool     smp2p_handover;
	bool     proxy_votes_released;
	bool     glink_ipcrtr_up;
	bool     glink_apr_up;
	bool     glink_fastrpc_up;
	bool     audiopd_spawned;
	bool     q6_core_ready;
	bool     smmu_configured;
	int      smmu_cb;
	bool     afe_quat_rx_up;
	bool     adm_copp_up;
	int      adm_copp_id;
	bool     asm_stream_up;
	uint32_t asm_map_handle;
	bool     amp_left_ok;
	bool     amp_right_ok;
	uint8_t  amp_left_rev;
	uint8_t  amp_right_rev;
	bool     amp_enabled;
	bool     voice_active;
	bool     voice_speakerphone;
	uint16_t mvm_handle;
	uint16_t cvs_handle;
	uint16_t cvp_handle;
	uint64_t periods_written;
	uint64_t frames_played;
	uint64_t underruns;
	uint32_t pd_queries;
	uint32_t tftp_reads;
	uint32_t fastrpc_rev_calls;
	char     state[32];
	char     last_error[96];
};

extern struct adsp_status g_status;
extern volatile int g_stop_requested;
extern struct hot_audio_shm *g_shm;

/* ---- Logging & status helpers (adspd.c) ---- */
void adsp_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void adsp_status_write(void);

/* ---- Hardware, SMEM, PAS, SMMU, TLMM & I2C (adsp_hw.c) ---- */
int      pm_open_dev(void);
uint32_t rd32(uint64_t pa);
void     wr32(uint64_t pa, uint32_t v);
int      pm_rd(uint64_t pa, void *buf, size_t len);
int      pm_wr(uint64_t pa, const void *buf, size_t len);
uint64_t pm_alloc(uint64_t size, uint64_t align);
int      pm_free(uint64_t pa);
uint64_t now_ms(void);
void     delay_ms(unsigned ms);
void     apcs_kick(unsigned bit);

int      smem_init_adsp(void);
int      smem_get_item(unsigned host, unsigned item, uint64_t *pa, uint32_t *size);
int      smem_alloc_item(unsigned host, unsigned item, uint32_t size, uint64_t *pa);

void     smp2p_adsp_service(void);
int      adsp_pas_boot(void);
int      adsp_pas_shutdown(void);
int      adsp_smmu_setup(void);
void     adsp_smmu_check_fault(const char *tag);
int      adsp_hyp_assign_fastrpc_heap(void);

void     tlmm_setup_quat_mi2s(void);
void     tlmm_gpio_drive(uint64_t tile_pa, unsigned pin, int high);
int      spk_i2c_read_reg16(uint8_t addr7, uint16_t reg, uint8_t *val);
int      spk_i2c_write_reg16(uint8_t addr7, uint16_t reg, uint8_t val);
int      spk_i2c_probe7(uint8_t addr7);
void     spk_i2c_scan_bus(void);
#ifdef ADSPD_BOARD_DAVINCI
void     tlmm_setup_pri_mi2s(void);
unsigned tlmm_gpio_read(uint64_t tile_pa, unsigned pin);
void     davinci_i2c_select(unsigned sda_pin, unsigned scl_pin);
int      tfa_i2c_rd16(uint8_t addr7, uint8_t reg, uint16_t *val);
int      tfa_i2c_wr16(uint8_t addr7, uint8_t reg, uint16_t val);

/* ---- NXP TFA9874 speaker amplifier, davinci (tfa9874.c) ---- */
int      tfa9874_cnt_load(const char *path);
int      tfa9874_probe(void);
int      tfa9874_configure(void);
int      tfa9874_power_up(unsigned wait_ms);
int      tfa9874_amp_enable(bool on);
int      tfa9874_power_down(void);
int      tfa9874_status(const char *tag, bool *fault);
bool     tfa9874_is_on(void);
bool     tfa9874_found(void);

/* davinci step 2: PRIMARY MI2S + TFA9874 + one test tone (adsp_q6.c) */
int      adsp_q6_davinci_beep(unsigned duration_ms, unsigned freq_hz, int amplitude);
/* davinci step 3 (son3): HotAudio.driver ring -> PRIMARY MI2S, bounded gain (adsp_q6.c) */
int      adsp_q6_davinci_hot_start(unsigned ceiling_db);
void     adsp_q6_davinci_hot_service(void);
void     adsp_q6_davinci_hot_report(void);
void     davinci_i2c_set_delay(unsigned us);
/* son3: FastRPC attach to the ADSP sensors PD + apps_std file server (adsp_glink.c) */
int      adsp_fastrpc_attach_sensors(void);
void     adsp_fastrpc_sensors_report(void);
extern volatile int g_adsp_err_fatal;
/* console mirror policy: 0 = file only, 1 = console while under the cap, 2 = always console */
void     adsp_log_level(int cons, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
/* capteurs: QRTR relay /var/run/hot-qrtr-adsp.sock to the ADSP + sensord launcher (adsp_relay.c) */
int      adsp_relay_start(const char *bootargs);
void     adsp_relay_service(void);
bool     adsp_relay_on_data(uint32_t src_node, uint32_t src_port, uint32_t dst_port, const uint8_t *body, uint32_t len);
void     adsp_relay_on_ctrl(const uint32_t *w);
int      adsp_relay_qrtr_send(uint32_t type, uint32_t src_port, uint32_t dst_node, uint32_t dst_port,
             const void *payload, uint32_t len);
uint32_t adsp_relay_peer_node(void);
#endif

/* ---- Maxim MAX98927L/R stereo amplifier (max98927.c) ---- */
int      max98927_init_stereo(void);
int      max98927_set_enable(bool enable);
int      max98927_set_voice_mode(bool voice_call, bool speakerphone);

/* ---- Multi-channel GLINK + QRTR pd-mapper/tftp + FastRPC audiopd (adsp_glink.c) ---- */
int      adsp_glink_prepare(void);
int      adsp_glink_bringup(unsigned timeout_ms);
int      adsp_glink_poll(unsigned wait_ms);
int      adsp_fastrpc_spawn_audiopd(void);
int      adsp_apr_send(const void *pkt, uint32_t len);
bool     adsp_apr_is_open(void);

/* ---- Q6Core / Q6AFE / Q6ADM / Q6ASM / Q6Voice (adsp_q6.c) ---- */
void     adsp_apr_rx(const uint8_t *data, uint32_t len);
int      adsp_q6_bringup_playback(void);
int      adsp_q6_core_probe(void);
void     adsp_q6_tick(void);
void     adsp_q6_play_tone_Start(unsigned duration_ms);
bool     adsp_q6_tone_active(void);
void     adsp_q6_teardown(void);

#endif /* HOT_ADSPD_H */
