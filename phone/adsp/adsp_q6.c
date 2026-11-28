/*
 * SPDX-License-Identifier: MIT
 *
 * adsp_q6.c: APR v2 protocol engine for SM8150 LPASS ADSP:
 *   - Q6Core (AVCS readiness check)
 *   - Q6AFE  (QUAD_MI2S_IBIT 1.536 MHz + QUATERNARY_MI2S_RX 0x1006 SD1 stereo +
 *             QUATERNARY_MI2S_TX 0x1007 SD0 / PSEUDOPORT_01 0x8001 for voice)
 *   - Q6ADM  (COPP ADM_TOPOLOGY_NONE 0x10312 + matrix routing)
 *   - Q6ASM  (shared memory map of 0xE1000000 via SID 1<<32, 8 x 20 ms S16_LE
 *             periods fed from /tmp/hot-audio.shm or built-in tone generator)
 *   - Q6Voice (APR_SVC_ADSP_MVM 0x09 + CVS 0x0A + CVP 0x0B "default modem voice"
 *              cellular voice call routing)
 */
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "adspd.h"

/* ---- APR v2 framing & service IDs (techpack/audio/include/ipc/apr.h) ---- */
#define APR_HDR_SIZE                            20u
#define APR_HDR_FIELD_CMD                       0x0250u /* SEQ_CMD(2), len=5 dwords, v0 */
#define APR_DOMAIN_ADSP                         4u
#define APR_DOMAIN_APPS                         5u

#define APR_SVC_ADSP_CORE                       0x03u
#define APR_SVC_AFE                             0x04u
#define APR_SVC_ASM                             0x07u
#define APR_SVC_ADM                             0x08u
#define APR_SVC_ADSP_MVM                        0x09u
#define APR_SVC_ADSP_CVS                        0x0au
#define APR_SVC_ADSP_CVP                        0x0bu

#define APR_BASIC_RSP_RESULT                    0x000110e8u
#define APR_CMD_DESTROY_SESSION                 0x0001003cu

/* ---- AVCS / Q6Core ---- */
#define AVCS_CMD_ADSP_EVENT_GET_STATE           0x0001290cu
#define AVCS_CMDRSP_ADSP_EVENT_GET_STATE        0x0001290du

/* ---- Q6AFE ---- */
#define AFE_PORT_ID_QUATERNARY_MI2S_RX          0x1006u
#define AFE_PORT_ID_QUATERNARY_MI2S_TX          0x1007u
#define AFE_PORT_ID_PSEUDOPORT_01               0x8001u

#define AFE_PORT_CMD_DEVICE_START               0x000100e5u
#define AFE_PORT_CMD_DEVICE_STOP                0x000100e6u
#define AFE_PORT_CMD_SET_PARAM_V2               0x000100efu
#define AFE_SVC_CMD_SET_PARAM                   0x000100f3u

#define AFE_MODULE_AUDIO_DEV_INTERFACE          0x0001020cu
#define AFE_PARAM_ID_I2S_CONFIG                 0x0001020du
#define AFE_PARAM_ID_LPAIF_CLK_CONFIG           0x00010238u
#define AFE_MODULE_CLOCK_SET                    0x0001028fu
#define AFE_PARAM_ID_CLOCK_SET                  0x00010290u

#define Q6AFE_LPASS_CLK_ID_QUAD_MI2S_IBIT       0x0106u
#define Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT        0x0100u
#define AFE_PORT_ID_PRIMARY_MI2S_RX             0x1000u

#ifdef ADSPD_BOARD_DAVINCI
/* davinci speaker: PRIMARY MI2S RX on SD0, 48 kHz stereo, 24-bit samples in 32-bit slots like the stock
 * mixer (PRIM_MI2S_RX S24_LE, Two): bit clock 48000 x 2 x 32 = 3.072 MHz */
#define AFE_SPK_RX_PORT                         AFE_PORT_ID_PRIMARY_MI2S_RX
#define AFE_SPK_CLK_ID                          Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT
#define AFE_SPK_BCLK_HZ                         3072000u
#define AFE_SPK_BIT_WIDTH                       24u
#define AMP_SET_ENABLE(on)                      davinci_hot_amp(on) /* son3: no-op unless step 3 allows it */
static void davinci_hot_amp(bool on);
#else
#define AFE_SPK_RX_PORT                         AFE_PORT_ID_QUATERNARY_MI2S_RX
#define AFE_SPK_CLK_ID                          Q6AFE_LPASS_CLK_ID_QUAD_MI2S_IBIT
#define AFE_SPK_BCLK_HZ                         1536000u
#define AFE_SPK_BIT_WIDTH                       16u
#define AMP_SET_ENABLE(on)                      max98927_set_enable(on)
#endif
#define Q6AFE_LPASS_CLK_ATTR_COUPLE_NO          0x0001u
#define AFE_PORT_I2S_SD0                        0x0001u
#define AFE_PORT_I2S_SD1                        0x0002u

/* ---- Q6ADM ---- */
#define ADM_CMD_MATRIX_MAP_ROUTINGS_V5          0x00010325u
#define ADM_CMD_DEVICE_OPEN_V5                  0x00010326u
#define ADM_CMD_DEVICE_CLOSE_V5                 0x00010327u
#define ADM_CMDRSP_DEVICE_OPEN_V5               0x00010329u
#define ADM_TOPOLOGY_NONE                       0x00010312u
#define ADM_DEFAULT_COPP_TOPOLOGY               0x00010314u

/* ---- Q6ASM ---- */
#define ASM_SESSION_ID                          1u
#define ASM_STREAM_ID                           1u
#define ASM_PORT_ID                             ((ASM_SESSION_ID << 8) | ASM_STREAM_ID)

#define ASM_CMD_SHARED_MEM_MAP_REGIONS          0x00010d92u
#define ASM_CMDRSP_SHARED_MEM_MAP_REGIONS       0x00010d93u
#define ASM_CMD_SHARED_MEM_UNMAP_REGIONS        0x00010d94u
#define ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2        0x00010d98u
#define ASM_DATA_EVENT_WRITE_DONE_V2            0x00010d99u
#define ASM_SESSION_CMD_RUN_V2                  0x00010daau
#define ASM_DATA_CMD_WRITE_V2                   0x00010dabu
#define ASM_STREAM_CMD_CLOSE                    0x00010bcdu
#define ASM_STREAM_CMD_OPEN_WRITE_V3            0x00010db3u
#define ASM_SESSION_CMD_PAUSE                   0x00010bd3u

#define ASM_DEFAULT_POPP_TOPOLOGY               0x00010be4u
#define ASM_TOPOLOGY_NONE                       0x00010c68u
#define ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2      0x00010da5u
#define ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V4      0x0001320cu

/* ---- Q6Voice (SM8150 CVD v2.3/2.4, verified against stock RMX1931 Image) ---- */
#define VSS_IMVM_CMD_CREATE_PASSIVE_CTL_SESSION 0x000110ffu
#define VSS_IMVM_CMD_START_VOICE                0x00011190u
#define VSS_IMVM_CMD_STOP_VOICE                 0x00011192u
#define VSS_IMVM_CMD_ATTACH_VOCPROC             0x0001123eu
#define VSS_IMVM_CMD_DETACH_VOCPROC             0x0001123fu
#define VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL    0x00011327u

#define VSS_ISTREAM_CMD_CREATE_PASSIVE_CTL_SESS 0x00011140u
#define VSS_IVOLUME_CMD_MUTE_V2                 0x0001138bu

#define VSS_IVOCPROC_CMD_ENABLE                 0x000100c6u
#define VSS_IVOCPROC_CMD_DISABLE                0x000110e1u
#define VSS_IVOCPROC_CMD_CREATE_FULL_CTL_V2     0x000112bfu
#define VSS_IVOCPROC_CMD_CREATE_FULL_CTL_V3     0x00013169u
#define VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT        0x00013198u
#define VSS_ICOMMON_CMD_SET_PARAM_V2            0x0001133du
#define VSS_ICOMMON_CMD_SET_PARAM_V3            0x00013245u

#define VSS_NETWORK_ID_DEFAULT                  0x0001135eu
#define VSS_IVOCPROC_TOPOLOGY_ID_NONE           0x00010f70u
#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT     0x00010f77u
#define VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING 0x00010f7cu
#define VSS_MODULE_CVD_GENERIC                  0x0001316eu
#define VSS_PARAM_VOCPROC_RX_CHANNEL_INFO       0x0001328eu
#define VSS_PARAM_VOCPROC_TX_CHANNEL_INFO       0x0001328fu
#define VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO   0x00013290u
#define VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO   0x00013253u
#define VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO   0x00013254u

#define WRITE_TOKEN_FLAG                        0x80000000u
#define AMP_SILENCE_SHUTOFF_MS                  3000ULL

struct apr_hdr {
	uint16_t hdr_field;
	uint16_t pkt_size;
	uint8_t  src_svc;
	uint8_t  src_domain;
	uint16_t src_port;
	uint8_t  dest_svc;
	uint8_t  dest_domain;
	uint16_t dest_port;
	uint32_t token;
	uint32_t opcode;
} __attribute__((packed));

/* Synchronous APR command waiter state */
static struct {
	bool     waiting;
	uint32_t want_token;
	uint32_t expect_opcode;
	bool     done;
	uint32_t rsp_opcode;
	uint32_t basic_status;
	uint16_t src_port;
	uint32_t words[8];
} sync_wait;

static uint32_t next_cmd_token = 1u;
static uint8_t  period_ready[ADSP_DMA_PERIODS];
static uint64_t last_nonsilent_ms;
static uint64_t last_voice_poll_ms;
static uint64_t voice_retry_after_ms;
static bool     afe_tx_running;
static uint16_t voice_tx_port = AFE_PORT_ID_QUATERNARY_MI2S_TX;
static uint16_t voice_src_port;

/* Built-in test tone state */
static uint64_t tone_frames_left;
static uint64_t tone_frames_total;
static uint64_t tone_phase_idx;
#ifdef ADSPD_BOARD_DAVINCI
static double   tone_freq_hz = 1000.0;
static double   tone_amp = 3277.0;      /* -20 dBFS */
static int16_t  tone_peak;
#endif

static int
apr_send_raw(uint8_t svc, uint16_t src_port, uint16_t dst_port, uint32_t token,
    uint32_t opcode, const void *payload, uint16_t payload_size)
{
	uint8_t pkt[APR_HDR_SIZE + 512];
	struct apr_hdr h;

	if (payload_size > sizeof(pkt) - APR_HDR_SIZE) {
		return -1;
	}
	h.hdr_field = APR_HDR_FIELD_CMD;
	h.pkt_size = (uint16_t)(APR_HDR_SIZE + payload_size);
	h.src_svc = svc;
	h.src_domain = APR_DOMAIN_APPS;
	h.src_port = src_port;
	h.dest_svc = svc;
	h.dest_domain = APR_DOMAIN_ADSP;
	h.dest_port = dst_port;
	h.token = token;
	h.opcode = opcode;

	memcpy(pkt, &h, APR_HDR_SIZE);
	if (payload_size > 0 && payload != NULL) {
		memcpy(pkt + APR_HDR_SIZE, payload, payload_size);
	}
	return adsp_apr_send(pkt, APR_HDR_SIZE + payload_size);
}

static int
apr_call_ex(uint8_t svc, uint16_t src_port, uint16_t dst_port, uint32_t opcode,
    const void *payload, uint16_t payload_size, uint32_t expect_rsp_op,
    uint16_t *out_from_port, uint32_t out_words[4], unsigned timeout_ms)
{
	uint32_t seq = next_cmd_token++;
	uint32_t tok;
	uint64_t deadline;

	if (next_cmd_token >= 0x7000u) {
		next_cmd_token = 1u;
	}
	if (svc == APR_SVC_ASM) {
		uint16_t sess_bits = (src_port & 0xff00u) ?
		    (src_port & 0xff00u) : (uint16_t)(ASM_SESSION_ID << 8);
		tok = ((seq & 0x7fffu) << 16) | sess_bits;
	} else {
		tok = seq;
	}
	memset(&sync_wait, 0, sizeof(sync_wait));
	sync_wait.waiting = true;
	sync_wait.want_token = tok;
	sync_wait.expect_opcode = expect_rsp_op;

	if (apr_send_raw(svc, src_port, dst_port, tok, opcode, payload, payload_size) != 0) {
		sync_wait.waiting = false;
		return -1;
	}

	deadline = now_ms() + timeout_ms;
	while (!sync_wait.done && now_ms() < deadline && !g_stop_requested) {
		(void)adsp_glink_poll(5);
	}
	sync_wait.waiting = false;

	if (!sync_wait.done) {
		adsp_log("apr: timeout svc=%u op=0x%x port=0x%x->0x%x",
		    svc, opcode, src_port, dst_port);
		return -1;
	}
	if (sync_wait.rsp_opcode == APR_BASIC_RSP_RESULT) {
		if (sync_wait.basic_status != 0) {
			adsp_log("apr: svc=%u op=0x%x failed status=0x%x",
			    svc, opcode, sync_wait.basic_status);
			return -(int)sync_wait.basic_status;
		}
		if (expect_rsp_op != 0 && expect_rsp_op != APR_BASIC_RSP_RESULT) {
			adsp_log("apr: svc=%u op=0x%x got basic ACK without 0x%x",
			    svc, opcode, expect_rsp_op);
			return -1;
		}
	} else if (expect_rsp_op != 0 && sync_wait.rsp_opcode != expect_rsp_op) {
		adsp_log("apr: unexpected rsp 0x%x for op 0x%x", sync_wait.rsp_opcode, opcode);
		return -1;
	}

	if (out_from_port != NULL) {
		*out_from_port = sync_wait.src_port;
	}
	if (out_words != NULL) {
		memcpy(out_words, sync_wait.words, 4 * sizeof(uint32_t));
	}
	return 0;
}

static int
apr_call(uint8_t svc, uint16_t port, uint32_t opcode, const void *payload,
    uint16_t payload_size, uint32_t expect_rsp_op, uint32_t out_words[4])
{
	return apr_call_ex(svc, port, port, opcode, payload, payload_size,
	    expect_rsp_op, NULL, out_words, 2000);
}

void
adsp_apr_rx(const uint8_t *data, uint32_t len)
{
	struct apr_hdr h;
	uint32_t hdr_bytes, body_bytes;
	const uint8_t *body;

	if (len < APR_HDR_SIZE) {
		return;
	}
	memcpy(&h, data, APR_HDR_SIZE);
	hdr_bytes = ((h.hdr_field >> 4) & 0x0fu) * 4u;
	if (hdr_bytes < APR_HDR_SIZE || hdr_bytes > len) {
		return;
	}
	body = data + hdr_bytes;
	body_bytes = len - hdr_bytes;

	/* Async DMA write completion from Q6ASM */
	if (h.opcode == ASM_DATA_EVENT_WRITE_DONE_V2) {
		static uint32_t wr_ok_logs;
		uint32_t idx = h.token & ~WRITE_TOKEN_FLAG;
		if (idx < ADSP_DMA_PERIODS) {
			period_ready[idx] = 1;
		}
		if (body_bytes >= 16) {
			uint32_t wr_status = 0;
			memcpy(&wr_status, body + 12, 4);
			if (wr_status != 0) {
				static uint32_t wr_err_logs;
				if (wr_err_logs++ < 8u) {
					adsp_log("q6asm: WRITE_DONE idx=%u status=0x%x", idx, wr_status);
				}
			} else if (wr_ok_logs == 0) {
				wr_ok_logs = 1;
				adsp_smmu_check_fault("first-write-done");
				adsp_log("q6asm: first WRITE_DONE_V2 idx=%u ok", idx);
			}
		} else if (wr_ok_logs == 0) {
			wr_ok_logs = 1;
			adsp_smmu_check_fault("first-write-done");
			adsp_log("q6asm: first WRITE_DONE_V2 idx=%u ok", idx);
		}
		return;
	}

	if (sync_wait.waiting && h.token == sync_wait.want_token) {
		if (h.opcode == APR_BASIC_RSP_RESULT && body_bytes >= 8) {
			uint32_t bstat = 0;
			memcpy(&bstat, body + 4, 4);
			if (bstat == 0 && sync_wait.expect_opcode != 0 &&
			    sync_wait.expect_opcode != APR_BASIC_RSP_RESULT) {
				/* Intermediate APR_BASIC_RSP_RESULT(status=0); keep waiting for CMDRSP */
				return;
			}
			sync_wait.basic_status = bstat;
		}
		sync_wait.rsp_opcode = h.opcode;
		sync_wait.src_port = h.src_port;
		memset(sync_wait.words, 0, sizeof(sync_wait.words));
		if (body_bytes > 0) {
			size_t cp = body_bytes < sizeof(sync_wait.words) ?
			    body_bytes : sizeof(sync_wait.words);
			memcpy(sync_wait.words, body, cp);
		}
		sync_wait.done = true;
		return;
	}

	if (h.opcode == APR_BASIC_RSP_RESULT && body_bytes >= 8) {
		uint32_t late_stat = 0;
		memcpy(&late_stat, body + 4, 4);
		if (late_stat == 0) {
			return;
		}
	}

	{
		static uint32_t unmatched_logs;
		if (unmatched_logs < 32u) {
			uint32_t w0 = 0, w1 = 0;
			if (body_bytes >= 4) {
				memcpy(&w0, body, 4);
			}
			if (body_bytes >= 8) {
				memcpy(&w1, body + 4, 4);
			}
			unmatched_logs++;
			adsp_log("apr rx: unmatched svc=%u op=0x%x tok=0x%x port=0x%x->0x%x len=%u w0=0x%x w1=0x%x",
			    h.src_svc, h.opcode, h.token, h.src_port, h.dest_port, len, w0, w1);
		}
	}
}

/* ============================================================================
 * 1. Q6Core Readiness + Q6AFE Quaternary MI2S Setup
 * ============================================================================ */

static int
q6core_wait_ready(unsigned timeout_ms)
{
	uint64_t end = now_ms() + timeout_ms;
	uint32_t words[4] = { 0 };

	while (now_ms() < end && !g_stop_requested) {
		if (apr_call_ex(APR_SVC_ADSP_CORE, 0, 0, AVCS_CMD_ADSP_EVENT_GET_STATE,
		    NULL, 0, AVCS_CMDRSP_ADSP_EVENT_GET_STATE, NULL, words, 400) == 0 &&
		    words[0] == 1u) {
			g_status.q6_core_ready = true;
			adsp_log("q6core: AVCS audio_pd ready (state=1)");
			return 0;
		}
		(void)adsp_glink_poll(150);
	}
	adsp_log("q6core: timeout waiting for AVCS_CMDRSP_ADSP_EVENT_GET_STATE==1");
	return -1;
}

static int
q6afe_set_quad_mi2s_clk(uint32_t freq_hz)
{
	struct {
		uint32_t payload_size;
		uint32_t payload_addr_lsw;
		uint32_t payload_addr_msw;
		uint32_t mem_map_handle;
		uint32_t module_id;
		uint32_t param_id;
		uint16_t param_size;
		uint16_t reserved;
		uint32_t clk_set_minor_version;
		uint32_t clk_id;
		uint32_t clk_freq_in_hz;
		uint16_t clk_attri;
		uint16_t clk_root;
		uint32_t enable;
	} __attribute__((packed)) pkt = {
		.payload_size          = 12u + 20u,
		.module_id             = AFE_MODULE_CLOCK_SET,
		.param_id              = AFE_PARAM_ID_CLOCK_SET,
		.param_size            = 20u,
		.clk_set_minor_version = 1u,
		.clk_id                = AFE_SPK_CLK_ID,
		.clk_freq_in_hz        = freq_hz,
		.clk_attri             = Q6AFE_LPASS_CLK_ATTR_COUPLE_NO,
		.clk_root              = 0u,
		.enable                = freq_hz > 0 ? 1u : 0u,
	};

	if (apr_call(APR_SVC_AFE, 0, AFE_SVC_CMD_SET_PARAM, &pkt, sizeof(pkt), 0, NULL) == 0) {
		return 0;
	}

	/* Legacy LPAIF_CLK_CONFIG fallback */
	struct {
		uint16_t port_id;
		uint16_t payload_size;
		uint32_t payload_addr_lsw;
		uint32_t payload_addr_msw;
		uint32_t mem_map_handle;
		uint32_t module_id;
		uint32_t param_id;
		uint16_t param_size;
		uint16_t reserved0;
		uint32_t minor_version;
		uint32_t clk_val1;
		uint32_t clk_val2;
		uint16_t clk_src;
		uint16_t clk_root;
		uint16_t clk_set_mode;
		uint16_t reserved1;
	} __attribute__((packed)) legacy = {
		.port_id       = AFE_SPK_RX_PORT,
		.payload_size  = 12u + 20u,
		.module_id     = AFE_MODULE_AUDIO_DEV_INTERFACE,
		.param_id      = AFE_PARAM_ID_LPAIF_CLK_CONFIG,
		.param_size    = 20u,
		.minor_version = 1u,
		.clk_val1      = freq_hz,
		.clk_src       = 1u,
		.clk_set_mode  = 1u,
	};
	return apr_call(APR_SVC_AFE, 0, AFE_PORT_CMD_SET_PARAM_V2, &legacy, sizeof(legacy), 0, NULL);
}

static int
q6afe_start_i2s_port(uint16_t port_id, uint16_t sd_line_mode, uint16_t mono_stereo)
{
	/*
	 * Stock q6afe (afe_port_start -> q6common_pack_pp_params -> afe_port_apr_send_pkt)
	 * sends sizeof(union afe_port_config) == 128 (0x80) bytes for param_size
	 * (payload_size = 12 + 128 = 140 = 0x8c, total APR packet = 176 = 0xb0 B).
	 */
	struct {
		uint16_t port_id;
		uint16_t payload_size;
		uint32_t payload_addr_lsw;
		uint32_t payload_addr_msw;
		uint32_t mem_map_handle;
		uint32_t module_id;
		uint32_t param_id;
		uint16_t param_size;
		uint16_t pad;
		uint32_t i2s_cfg_minor_version;
		uint16_t bit_width;
		uint16_t channel_mode;
		uint16_t mono_stereo;
		uint16_t ws_src;
		uint32_t sample_rate;
		uint16_t data_format;
		uint16_t reserved;
		uint8_t  union_pad[108];
	} __attribute__((packed)) cfg = {
		.port_id               = port_id,
		.payload_size          = 12u + 128u,
		.module_id             = AFE_MODULE_AUDIO_DEV_INTERFACE,
		.param_id              = AFE_PARAM_ID_I2S_CONFIG,
		.param_size            = 128u,
		.i2s_cfg_minor_version = 1u,
		.bit_width             = (port_id == AFE_SPK_RX_PORT) ? AFE_SPK_BIT_WIDTH : 16u,
		.channel_mode          = sd_line_mode,
		.mono_stereo           = mono_stereo,
		.ws_src                = 1u, /* internal master WS */
		.sample_rate           = HAKIOS_AUDIO_RATE,
		.data_format           = 0u, /* linear PCM */
	};
	struct {
		uint16_t port_id;
		uint16_t reserved;
	} __attribute__((packed)) start = { .port_id = port_id, .reserved = 0 };

	/* Stop port first in case of warm state, ignore error */
	(void)apr_call(APR_SVC_AFE, 0, AFE_PORT_CMD_DEVICE_STOP, &start, sizeof(start), 0, NULL);

	if (apr_call(APR_SVC_AFE, 0, AFE_PORT_CMD_SET_PARAM_V2, &cfg, sizeof(cfg), 0, NULL) != 0) {
		cfg.payload_size = 12u + 20u;
		cfg.param_size = 20u;
		if (apr_call(APR_SVC_AFE, 0, AFE_PORT_CMD_SET_PARAM_V2,
		    &cfg, (uint16_t)(sizeof(cfg) - sizeof(cfg.union_pad)), 0, NULL) != 0) {
			return -1;
		}
	}
	if (apr_call(APR_SVC_AFE, 0, AFE_PORT_CMD_DEVICE_START, &start, sizeof(start), 0, NULL) != 0) {
		return -1;
	}
	adsp_log("q6afe: port 0x%04x started (sd_mode=%u stereo=%u 48kHz %u-bit): SET_PARAM + DEVICE_START ACKed",
	    port_id, sd_line_mode, mono_stereo, (unsigned)cfg.bit_width);
	return 0;
}

static void
q6afe_stop_port(uint16_t port_id)
{
	struct {
		uint16_t port_id;
		uint16_t reserved;
	} __attribute__((packed)) stop = { .port_id = port_id, .reserved = 0 };

	(void)apr_call(APR_SVC_AFE, 0, AFE_PORT_CMD_DEVICE_STOP, &stop, sizeof(stop), 0, NULL);
}

/* ============================================================================
 * 2. Q6ADM + Q6ASM Stereo 48 kHz PCM Stream & Ring Feede
 * ============================================================================ */

static int
q6asm_map_dma_pool(void)
{
	struct {
		uint16_t mem_pool_id;
		uint16_t num_regions;
		uint32_t property_flag;
		uint32_t shm_addr_lsw;
		uint32_t shm_addr_msw;
		uint32_t mem_size_bytes;
	} __attribute__((packed)) map_cmd = {
		.mem_pool_id    = 3u, /* ADSP_MEMORY_MAP_SHMEM8_4K_POOL */
		.num_regions    = 1u,
		.property_flag  = 0u, /* physical / SMMU Stage-1 IOVA */
		.shm_addr_lsw   = ADSP_DMA_IOVA,
		.shm_addr_msw   = ADSP_DSP_IOVA_HIGH,
		.mem_size_bytes = ADSP_DMA_TOTAL_BYTES,
	};
	uint32_t words[4] = { 0 };

	if (g_status.asm_map_handle != 0) {
		return 0;
	}
	if (apr_call(APR_SVC_ASM, 0, ASM_CMD_SHARED_MEM_MAP_REGIONS, &map_cmd, sizeof(map_cmd),
	    ASM_CMDRSP_SHARED_MEM_MAP_REGIONS, words) != 0 || words[0] == 0) {
		adsp_log("q6asm: SHARED_MEM_MAP_REGIONS failed");
		return -1;
	}
	g_status.asm_map_handle = words[0];
	adsp_log("q6asm: mapped DMA IOVA 0x%x:%08x -> PA 0x%llx (%u B) handle=0x%x",
	    ADSP_DSP_IOVA_HIGH, ADSP_DMA_IOVA, (unsigned long long)ADSP_DMA_PA,
	    ADSP_DMA_TOTAL_BYTES, g_status.asm_map_handle);
	return 0;
}

static int
q6_send_period_write(uint32_t idx)
{
	uint32_t iova = ADSP_DMA_IOVA + idx * ADSP_DMA_PERIOD_ALLOC;
	struct {
		uint32_t buf_addr_lsw;
		uint32_t buf_addr_msw;
		uint32_t mem_map_handle;
		uint32_t avail_bytes;
		uint32_t uid;
		uint32_t timestamp_lsw;
		uint32_t timestamp_msw;
		uint32_t flags;
	} __attribute__((packed)) wr = {
		.buf_addr_lsw   = iova,
		.buf_addr_msw   = ADSP_DSP_IOVA_HIGH,
		.mem_map_handle = g_status.asm_map_handle,
		.avail_bytes    = ADSP_PCM_PERIOD_BYTES,
		.uid            = idx,
		.timestamp_lsw  = 0,
		.timestamp_msw  = 0,
		.flags          = 0u, /* BIT(31)=0: NO_TIMESTAMP (q6asm_async_write 0xff00 -> 0) */
	};

	period_ready[idx] = 0;
	if (apr_send_raw(APR_SVC_ASM, ASM_PORT_ID, ASM_PORT_ID,
	    WRITE_TOKEN_FLAG | idx, ASM_DATA_CMD_WRITE_V2, &wr, sizeof(wr)) != 0) {
		period_ready[idx] = 1;
		return -1;
	}
	g_status.periods_written++;
	return 0;
}

#ifdef ADSPD_BOARD_DAVINCI
static int32_t  hot_ceiling = 5827; /* -15 dBFS */
static int32_t  hot_peak;
static uint64_t hot_frames_ios;

/*
 * son5: jitter buffer between HotAudio.driver and the 8 x 20 ms ASM queue. son3/son4 took whatever the ring held at
 * each WRITE_DONE and padded the rest of the 20 ms period with zeros: with no cushion, every late HAL cycle became a
 * hole (121 "underruns" for 12.9 s of iOS sound in son4, ~19 % of the periods, as regular in 5 journals). Now:
 *  - nothing is taken until the ring holds jb_target frames (adaptive: 100 ms, raised to the largest HAL write + 40 ms,
 *    at most 200 ms; or /var/local/adspd-buffer-ms; 0 there = son4 behaviour), then full periods only;
 *  - ring short = silent periods WITHOUT consuming, back to buffering; counted as an "underrun" only if iOS writes
 *    again before going quiet (a late HAL cycle), not when the sound simply ended;
 *  - iOS quiet for jb_idle_ms (end of a sound): the tail is played out, padded (counted "tails", not underruns);
 *  - more than jb_target + 200 ms queued (clock drift, bursts): oldest frames dropped down to jb_target ("trims").
 */
#define JB_START_FRAMES   4800u   /* 100 ms: covers a 60 ms late HAL cycle from the first sound on (banc-jb-son5) */
#define JB_MAX_FRAMES     9600u   /* 200 ms */
#define JB_SLACK_FRAMES   1920u   /* 40 ms above the largest HAL write */
#define JB_TRIM_FRAMES    9600u   /* 200 ms above the target before dropping */
static bool     jb_off, jb_playing, jb_fixed, jb_short, jb_wrote;
static uint32_t jb_target = JB_START_FRAMES;
static uint32_t jb_last_w, jb_chunk_max, jb_level_min = 0xffffffffu, jb_level_max;
static uint64_t jb_last_w_ms, jb_gap_max_ms, jb_starved, jb_refills, jb_tails, jb_trims, jb_trim_frames, jb_old_partial;
/* producer rate per burst of iOS writes, measured against now_ms (the ASM queue drains at the ADSP 48 kHz clock) */
static uint64_t jb_burst_t0, jb_burst_t1, jb_best_ms, jb_best_rate;
static uint32_t jb_burst_w0, jb_burst_w1;
static uint32_t jb_r0[7];        /* plugin counters at step 3 start */
static int      jb_haptic_fd = -1;
static uint32_t jb_act_seen, jb_act_forwarded, jb_act_peak_max;
static uint64_t jb_guard_max_ms;

static uint32_t
jb_idle_ms(void)
{
	/* two of the largest HAL writes (at 48 kHz) + 100 ms without a new frame = iOS stopped writing */
	return 100u + 2u * (jb_chunk_max * 1000u / HAKIOS_AUDIO_RATE);
}

static void
jb_observe(uint64_t cur)
{
	uint32_t w, d;

	if (g_shm == NULL) {
		return;
	}
	w = __atomic_load_n(&g_shm->write_frames, __ATOMIC_ACQUIRE);
	d = w - jb_last_w;
	if (d == 0) {
		return;
	}
	if (jb_short) {
		/* the ring ran short and iOS writes again: that was a late HAL cycle, i.e. a real underrun */
		jb_short = false;
		jb_starved++;
		g_status.underruns++;
	}
	if (d <= HOT_AUDIO_RING_FRAMES) {
		uint64_t gap = cur - jb_last_w_ms;
		if (d > jb_chunk_max) {
			jb_chunk_max = d;
			if (!jb_fixed && jb_chunk_max + JB_SLACK_FRAMES > jb_target) {
				uint32_t t = jb_chunk_max + JB_SLACK_FRAMES;
				jb_target = t > JB_MAX_FRAMES ? JB_MAX_FRAMES : t;
			}
		}
		if (gap > 500u || jb_burst_t0 == 0) {
			/* new burst: close the previous one (rate over its writes after the first) */
			if (jb_burst_t1 > jb_burst_t0 + 500u && jb_burst_t1 - jb_burst_t0 > jb_best_ms) {
				jb_best_ms = jb_burst_t1 - jb_burst_t0;
				jb_best_rate = (uint64_t)(jb_burst_w1 - jb_burst_w0) * 1000u / jb_best_ms;
			}
			jb_burst_t0 = jb_burst_t1 = cur;
			jb_burst_w0 = jb_burst_w1 = w;
		} else {
			if (gap > jb_gap_max_ms) {
				jb_gap_max_ms = gap;
			}
			jb_burst_t1 = cur;
			jb_burst_w1 = w;
		}
	}
	jb_last_w = w;
	jb_last_w_ms = cur;
	jb_wrote = true;
}

/*
 * son6: audiomxd's stderr (launchd StandardErrorPath /tmp/audiomxd.log in the son6 trial image, os_log copied there by
 * OS_ACTIVITY_DT_MODE=YES, plus HotAudio.driver's own "hot: audio:" lines) -> this journal, filtered and capped: why the
 * ringtone previews and the Actuator never reach the plugin is said by VirtualAudio / ToneLibrary themselves.
 * adspd.c truncates the file when it maps the ring (before audiomxd starts). Read at most 64 KiB every 250 ms.
 */
#define AMX_LOG_PATH      "/tmp/audiomxd.log"
#define AMX_MAX_LINES     1200u
static int      amx_fd = -1;
static uint64_t amx_last_ms, amx_bytes, amx_lines, amx_matched, amx_forwarded, amx_suppressed;
static char     amx_buf[65536 + 1024];
static size_t   amx_have;

static bool
amx_wanted(const char *l)
{
	static const char *const keys[] = {
		"hot: audio", "ctuator", "aptic", "ibrat", "ingtone", "TLAlert", "ToneLibrary", "Ringer", "EXCEPTION",
		"Culling route", "verload", "skipping", "Could not find", "SystemSound", "paiv", "'pact'", "VAD_",
		"IOWorkLoop", NULL
	};
	for (unsigned i = 0; keys[i] != NULL; i++) {
		if (strstr(l, keys[i]) != NULL) {
			return true;
		}
	}
	return false;
}

static void
amx_forward(uint64_t cur)
{
	ssize_t n;
	char *p, *e;

	if (cur - amx_last_ms < 250u) {
		return;
	}
	amx_last_ms = cur;
	if (amx_fd < 0) {
		amx_fd = open(AMX_LOG_PATH, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
		if (amx_fd < 0) {
			return;
		}
	}
	n = read(amx_fd, amx_buf + amx_have, 65536u - amx_have);
	if (n <= 0) {
		return;
	}
	amx_bytes += (uint64_t)n;
	amx_have += (size_t)n;
	amx_buf[amx_have] = '\0';
	p = amx_buf;
	while ((e = memchr(p, '\n', amx_have - (size_t)(p - amx_buf))) != NULL) {
		*e = '\0';
		amx_lines++;
		if (amx_wanted(p)) {
			amx_matched++;
			if (amx_forwarded < AMX_MAX_LINES) {
				amx_forwarded++;
				adsp_log_level(2, "audiomxd: %.230s", p);
			} else {
				amx_suppressed++;
			}
		}
		p = e + 1;
	}
	amx_have -= (size_t)(p - amx_buf);
	memmove(amx_buf, p, amx_have);
	if (amx_have >= 65536u) {
		amx_have = 0; /* a line longer than the buffer: dropped */
	}
}

/* son5: Actuator events of a son5 HotAudio.driver that cannot write /dev/hakios-haptic itself (sandbox) -> kernel */
static void
jb_haptic_forward(void)
{
	static int16_t blk[240]; /* 5 ms at 48 kHz */
	uint32_t ev, st, peak;

	if (g_shm == NULL || __atomic_load_n(&g_shm->reserved[HOT_AUDIO_R_MAGIC], __ATOMIC_ACQUIRE) != HOT_AUDIO_STATS_MAGIC) {
		return;
	}
	ev = __atomic_load_n(&g_shm->reserved[HOT_AUDIO_R_ACT_EVENTS], __ATOMIC_ACQUIRE);
	if (ev == jb_act_seen) {
		return;
	}
	jb_act_seen = ev;
	st = __atomic_load_n(&g_shm->reserved[HOT_AUDIO_R_ACT_STATE], __ATOMIC_ACQUIRE);
	peak = st & 0xffffu;
	if (peak > jb_act_peak_max) {
		jb_act_peak_max = peak;
	}
	if ((st & HOT_AUDIO_ACT_FD_OK) != 0 || peak == 0) {
		return; /* the plugin drove the vibrator itself */
	}
	if (jb_haptic_fd < 0) {
		jb_haptic_fd = open("/dev/hakios-haptic", O_WRONLY | O_NONBLOCK | O_CLOEXEC);
		if (jb_haptic_fd < 0) {
			return;
		}
	}
	for (unsigned i = 0; i < 240u; i++) {
		blk[i] = (int16_t)((i & 1u) ? -(int32_t)(peak > 32767u ? 32767u : peak) : (int32_t)(peak > 32767u ? 32767u : peak));
	}
	if (write(jb_haptic_fd, blk, sizeof(blk)) > 0) {
		jb_act_forwarded++;
		if (jb_act_forwarded <= 12u) {
			adsp_log_level(2, "davinci haptics: iOS Actuator event -> /dev/hakios-haptic via adspd (#%u, peak %u, plugin open errno %u)",
			    jb_act_forwarded, peak, (st >> 16) & 0xffu);
		}
	}
}
#endif

static bool
fill_period_pcm(int16_t *dst_stereo, uint32_t frames)
{
	bool has_signal = false;

	if (tone_frames_left > 0) {
		/* Built-in stereo C5 (523.25 Hz) + E5 (659.25 Hz) test chime */
		for (uint32_t i = 0; i < frames; i++) {
			double env = 1.0;
			if (tone_frames_left > 0) {
				uint64_t done = tone_frames_total - tone_frames_left;
				if (done < 960) {
					env = (double)done / 960.0;
				} else if (tone_frames_left < 2400) {
					env = (double)tone_frames_left / 2400.0;
				}
				double t = (double)(tone_phase_idx++) / (double)HAKIOS_AUDIO_RATE;
#ifdef ADSPD_BOARD_DAVINCI
				/* davinci: one sine on both channels, 10 ms fades (the env above uses 20/50 ms) */
				env = 1.0;
				if (done < 480) {
					env = (double)done / 480.0;
				} else if (tone_frames_left < 480) {
					env = (double)tone_frames_left / 480.0;
				}
				int16_t l = (int16_t)lrint(sin(2.0 * M_PI * tone_freq_hz * t) * tone_amp * env);
				int16_t r = l;
				if (l > tone_peak) {
					tone_peak = l;
				}
#else
				int16_t l = (int16_t)lrint(sin(2.0 * M_PI * 523.25 * t) * 11000.0 * env);
				int16_t r = (int16_t)lrint(sin(2.0 * M_PI * 659.25 * t) * 11000.0 * env);
#endif
				dst_stereo[i * 2] = l;
				dst_stereo[i * 2 + 1] = r;
				tone_frames_left--;
				has_signal = true;
			} else {
				dst_stereo[i * 2] = 0;
				dst_stereo[i * 2 + 1] = 0;
			}
		}
		g_status.frames_played += frames;
		return has_signal;
	}

	if (g_shm == NULL) {
		memset(dst_stereo, 0, (size_t)frames * HAKIOS_AUDIO_FRAME);
		return false;
	}

	uint32_t w = __atomic_load_n(&g_shm->write_frames, __ATOMIC_ACQUIRE);
	uint32_t r = __atomic_load_n(&g_shm->read_frames, __ATOMIC_RELAXED);
	uint32_t vol = __atomic_load_n(&g_shm->volume_q16, __ATOMIC_ACQUIRE);
	uint32_t avail = w - r;
	uint32_t mask = HOT_AUDIO_RING_FRAMES - 1u;

	if (avail > HOT_AUDIO_RING_FRAMES) {
		r = w;
		__atomic_store_n(&g_shm->read_frames, r, __ATOMIC_RELEASE);
		avail = 0;
	}
#ifdef ADSPD_BOARD_DAVINCI
	uint32_t take;
	if (avail > 0 && avail < frames && (jb_off || jb_playing)) {
		jb_old_partial++; /* what son4 counted as an underrun */
	}
	if (jb_off) {
		take = avail < frames ? avail : frames;
		if (take < frames && avail > 0) {
			g_status.underruns++;
		}
	} else {
		uint64_t cur = now_ms();
		bool idle;

		jb_observe(cur);
		idle = !jb_wrote || cur - jb_last_w_ms >= jb_idle_ms();
		if (!jb_playing) {
			if (avail >= jb_target || (avail > 0 && idle)) {
				jb_playing = true;
				jb_short = false;
				jb_refills++;
			} else {
				memset(dst_stereo, 0, (size_t)frames * HAKIOS_AUDIO_FRAME);
				return false;
			}
		}
		if (avail > jb_target + JB_TRIM_FRAMES) {
			uint32_t drop = avail - jb_target;
			r += drop;
			avail -= drop;
			jb_trims++;
			jb_trim_frames += drop;
		}
		if (avail >= frames) {
			take = frames;
			if (avail < jb_level_min) jb_level_min = avail;
			if (avail > jb_level_max) jb_level_max = avail;
		} else if (idle) {
			take = avail; /* end of a sound: play the tail out */
			if (avail > 0) {
				jb_tails++;
			}
			jb_playing = false;
			jb_short = false;
		} else {
			/* ring short: silent period, nothing consumed, cushion rebuilt (underrun if iOS writes again, jb_observe) */
			jb_short = true;
			jb_playing = false;
			if (r != __atomic_load_n(&g_shm->read_frames, __ATOMIC_RELAXED)) {
				__atomic_store_n(&g_shm->read_frames, r, __ATOMIC_RELEASE);
			}
			memset(dst_stereo, 0, (size_t)frames * HAKIOS_AUDIO_FRAME);
			return false;
		}
	}
#else
	uint32_t take = avail < frames ? avail : frames;
	if (take < frames && avail > 0) {
		g_status.underruns++;
	}
#endif

	for (uint32_t i = 0; i < take; i++) {
		uint32_t idx = ((r + i) & mask) * 2u;
		int32_t sl = ((int32_t)g_shm->pcm[idx] * (int32_t)vol) >> 16;
		int32_t sr = ((int32_t)g_shm->pcm[idx + 1] * (int32_t)vol) >> 16;
#ifdef ADSPD_BOARD_DAVINCI
		/* son3: digital ceiling (no speaker-protection algorithm here): full scale -> -15 dBFS or lower */
		sl = (sl * hot_ceiling) / 32767;
		sr = (sr * hot_ceiling) / 32767;
		if (sl > hot_peak) hot_peak = sl;
		if (-sl > hot_peak) hot_peak = -sl;
#endif

		if (sl > 32767) sl = 32767;
		if (sl < -32768) sl = -32768;
		if (sr > 32767) sr = 32767;
		if (sr < -32768) sr = -32768;

		dst_stereo[i * 2] = (int16_t)sl;
		dst_stereo[i * 2 + 1] = (int16_t)sr;
		if (sl > 12 || sl < -12 || sr > 12 || sr < -12) {
			has_signal = true;
		}
	}
	if (take < frames) {
		memset(&dst_stereo[take * 2], 0, (size_t)(frames - take) * HAKIOS_AUDIO_FRAME);
	}
	if (take > 0) {
		__atomic_store_n(&g_shm->read_frames, r + take, __ATOMIC_RELEASE);
		g_status.frames_played += take;
#ifdef ADSPD_BOARD_DAVINCI
		hot_frames_ios += take;
#endif
	}
	return has_signal;
}

static int
q6_open_media_stream(void)
{
	/*
	 * Match stock RMX1931 msm_pcm_playback_prepare + adm_open (LEGACY_PCM_MODE):
	 *   1) ASM_STREAM_CMD_OPEN_WRITE_V3: mode_flags=0, topo=0x10be4, fmt=PCM_V4(0x1320c)
	 *   2) ADM_CMD_DEVICE_OPEN_V5: flags=0x0000 (NOT 0x0200 ULLPP!), topo=0x10314
	 *   3) ADM_CMD_MATRIX_MAP_ROUTINGS_V5: matrix=AUDIO_RX(0), session=1 -> copp_id
	 *   4) ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2: fmt_blk_size=24, sample_word_size=16
	 *   5) ASM_SESSION_CMD_RUN_V2 + prime 8 x 20 ms DMA buffers
	 */
	struct {
		uint16_t flags;
		uint16_t mode_of_operation;
		uint16_t endpoint_id_1;
		uint16_t endpoint_id_2;
		uint32_t topology_id;
		uint16_t dev_num_channel;
		uint16_t bit_width;
		uint32_t sample_rate;
		uint8_t  dev_channel_mapping[8];
	} __attribute__((packed)) adm_open = {
		.flags               = 0x0000u, /* LEGACY COPP routed through MtMx */
		.mode_of_operation   = 1u,      /* ADM_PATH_PLAYBACK */
		.endpoint_id_1       = AFE_SPK_RX_PORT,
		.endpoint_id_2       = 0xffffu,
		.topology_id         = ADM_DEFAULT_COPP_TOPOLOGY,
		.dev_num_channel     = HAKIOS_AUDIO_CHANNELS,
		.bit_width           = AFE_SPK_BIT_WIDTH,
		.sample_rate         = HAKIOS_AUDIO_RATE,
		.dev_channel_mapping = { 1, 2, 0, 0, 0, 0, 0, 0 },
	};
	struct {
		uint32_t mode_flags;
		uint16_t sink_endpoint_type;
		uint16_t bits_per_sample;
		uint32_t postproc_topo_id;
		uint32_t dec_fmt_id;
	} __attribute__((packed)) asm_open = {
		.mode_flags         = 0u,
		.sink_endpoint_type = 0u,
		.bits_per_sample    = 16u,
		.postproc_topo_id   = ASM_DEFAULT_POPP_TOPOLOGY,
		.dec_fmt_id         = ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V4,
	};
	struct {
		uint32_t matrix_id;
		uint32_t num_sessions;
		uint16_t session_id;
		uint16_t num_copps;
		uint16_t copp_id;
		uint16_t reserved;
	} __attribute__((packed)) route = {
		.matrix_id    = 0u, /* AUDIO_RX */
		.num_sessions = 1u,
		.session_id   = ASM_SESSION_ID,
		.num_copps    = 1u,
	};
	struct {
		uint32_t fmt_blk_size;
		uint16_t num_channels;
		uint16_t bits_per_sample;
		uint32_t sample_rate;
		uint16_t is_signed;
		uint16_t sample_word_size;
		uint8_t  channel_mapping[8];
		uint16_t endian;
		uint16_t mode;
	} __attribute__((packed)) fmt_v4 = {
		.fmt_blk_size     = 24u,
		.num_channels     = HAKIOS_AUDIO_CHANNELS,
		.bits_per_sample  = 16u,
		.sample_rate      = HAKIOS_AUDIO_RATE,
		.is_signed        = 1u,
		.sample_word_size = 16u,
		.channel_mapping  = { 1, 2, 0, 0, 0, 0, 0, 0 },
		.endian           = 0u,
		.mode             = 0u,
	};
	struct {
		uint32_t fmt_blk_size;
		uint16_t num_channels;
		uint16_t bits_per_sample;
		uint32_t sample_rate;
		uint16_t is_signed;
		uint16_t sample_word_size;
		uint8_t  channel_mapping[8];
	} __attribute__((packed)) fmt_v2 = {
		.fmt_blk_size     = 20u,
		.num_channels     = HAKIOS_AUDIO_CHANNELS,
		.bits_per_sample  = 16u,
		.sample_rate      = HAKIOS_AUDIO_RATE,
		.is_signed        = 1u,
		.sample_word_size = 16u,
		.channel_mapping  = { 1, 2, 0, 0, 0, 0, 0, 0 },
	};
	struct {
		uint32_t flags;
		uint32_t time_lsw;
		uint32_t time_msw;
	} __attribute__((packed)) run_cmd = { 0, 0, 0 };
	uint32_t words[4] = { 0 };
	bool use_pcm_v4 = true;

	if (g_status.asm_stream_up) {
		return 0;
	}
	if (q6asm_map_dma_pool() != 0) {
		return -1;
	}

	if (apr_call(APR_SVC_ASM, ASM_PORT_ID, ASM_STREAM_CMD_OPEN_WRITE_V3,
	    &asm_open, sizeof(asm_open), 0, NULL) != 0) {
		use_pcm_v4 = false;
		asm_open.dec_fmt_id = ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2;
		if (apr_call(APR_SVC_ASM, ASM_PORT_ID, ASM_STREAM_CMD_OPEN_WRITE_V3,
		    &asm_open, sizeof(asm_open), 0, NULL) != 0) {
			adsp_log("q6asm: ASM_STREAM_CMD_OPEN_WRITE_V3 failed");
			return -1;
		}
	}

	if (apr_call(APR_SVC_ADM, AFE_SPK_RX_PORT, ADM_CMD_DEVICE_OPEN_V5,
	    &adm_open, sizeof(adm_open), ADM_CMDRSP_DEVICE_OPEN_V5, words) != 0 || words[0] != 0) {
		adm_open.topology_id = ADM_TOPOLOGY_NONE;
		memset(words, 0, sizeof(words));
		if (apr_call(APR_SVC_ADM, AFE_SPK_RX_PORT, ADM_CMD_DEVICE_OPEN_V5,
		    &adm_open, sizeof(adm_open), ADM_CMDRSP_DEVICE_OPEN_V5, words) != 0 || words[0] != 0) {
			adsp_log("q6adm: ADM_CMD_DEVICE_OPEN_V5 failed status=0x%x", words[0]);
			(void)apr_call(APR_SVC_ASM, ASM_PORT_ID, ASM_STREAM_CMD_CLOSE, NULL, 0, 0, NULL);
			return -1;
		}
	}
	g_status.adm_copp_id = (int)(words[1] & 0xffffu);
	g_status.adm_copp_up = true;
	adsp_log("q6adm: opened COPP %d on 0x%04x (flags=0x%x topo=0x%x %u-bit)",
	    g_status.adm_copp_id, (unsigned)AFE_SPK_RX_PORT, adm_open.flags, adm_open.topology_id,
	    (unsigned)adm_open.bit_width);

	route.copp_id = (uint16_t)g_status.adm_copp_id;
	if (apr_call(APR_SVC_ADM, 0, ADM_CMD_MATRIX_MAP_ROUTINGS_V5,
	    &route, sizeof(route), 0, NULL) != 0) {
		adsp_log("q6adm: ADM_CMD_MATRIX_MAP_ROUTINGS_V5 failed");
		return -1;
	}

	if (use_pcm_v4) {
		if (apr_call(APR_SVC_ASM, ASM_PORT_ID, ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2,
		    &fmt_v4, sizeof(fmt_v4), 0, NULL) != 0) {
			adsp_log("q6asm: MEDIA_FMT_UPDATE_V2 (v4) failed");
			return -1;
		}
	} else {
		if (apr_call(APR_SVC_ASM, ASM_PORT_ID, ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2,
		    &fmt_v2, sizeof(fmt_v2), 0, NULL) != 0) {
			adsp_log("q6asm: MEDIA_FMT_UPDATE_V2 (v2) failed");
			return -1;
		}
	}

	if (apr_call(APR_SVC_ASM, ASM_PORT_ID, ASM_SESSION_CMD_RUN_V2,
	    &run_cmd, sizeof(run_cmd), 0, NULL) != 0) {
		adsp_log("q6asm: ASM_SESSION_CMD_RUN_V2 failed");
		return -1;
	}

	/* Prime all 8 x 20 ms DMA buffers */
	static const int16_t silence[ADSP_PCM_PERIOD_FRAMES * HAKIOS_AUDIO_CHANNELS];
	for (uint32_t p = 0; p < ADSP_DMA_PERIODS; p++) {
		uint64_t pa = ADSP_DMA_PA + (uint64_t)p * ADSP_DMA_PERIOD_ALLOC;
		(void)pm_wr(pa, silence, ADSP_PCM_PERIOD_BYTES);
		(void)q6_send_period_write(p);
	}

	g_status.asm_stream_up = true;
	snprintf(g_status.state, sizeof(g_status.state), "streaming");
	adsp_log("q6asm: stereo 48kHz stream running (copp=%d fmt=0x%x, 8x20ms DMA primed)",
	    g_status.adm_copp_id, asm_open.dec_fmt_id);
	adsp_status_write();
	return 0;
}

static void
q6_close_media_stream(void)
{
	if (g_status.asm_stream_up) {
		(void)apr_call(APR_SVC_ASM, ASM_PORT_ID, ASM_SESSION_CMD_PAUSE, NULL, 0, 0, NULL);
		(void)apr_call(APR_SVC_ASM, ASM_PORT_ID, ASM_STREAM_CMD_CLOSE, NULL, 0, 0, NULL);
		g_status.asm_stream_up = false;
	}
	if (g_status.adm_copp_up) {
		(void)apr_call_ex(APR_SVC_ADM, AFE_SPK_RX_PORT,
		    (uint16_t)g_status.adm_copp_id, ADM_CMD_DEVICE_CLOSE_V5,
		    NULL, 0, 0, NULL, NULL, 2000);
		g_status.adm_copp_up = false;
	}
}

/* ============================================================================
 * 3. Cellular Voice Call Audio (MVM 0x09 + CVS 0x0A + CVP 0x0B)
 * ============================================================================ */

static bool
detect_voice_call_wanted(bool *out_speakerphone)
{
	bool spk = false;
	bool active = false;

	/*
	 * Note: MobilePhone.app / audiomxd touches HotAudio's Baseband Voice IO
	 * stream even while idle on the keypad, so NEVER trigger Q6Voice off
	 * g_shm->baseband_voice_io alone. Gate strictly on cellulard's atomic
	 * /tmp/hot-voice-call.state ('HTVC' struct or JSON control override).
	 */
	if (g_shm != NULL &&
	    __atomic_load_n(&g_shm->speaker_running, __ATOMIC_ACQUIRE) != 0) {
		spk = true;
	}

	int fd = open(VOICE_CALL_STATE_PATH, O_RDONLY | O_CLOEXEC);
	if (fd >= 0) {
		char buf[256];
		ssize_t n = read(fd, buf, sizeof(buf) - 1);
		close(fd);
		if (n >= 16) {
			uint32_t magic = 0, v_active = 0, v_mode = 0;
			memcpy(&magic, buf, 4);
			memcpy(&v_active, buf + 4, 4);
			memcpy(&v_mode, buf + 12, 4);
			if (magic == 0x48545643u /* 'HTVC' from cellulard */) {
				active = (v_active != 0);
				if (v_mode == 1u) {
					spk = true;
				}
				n = 0;
			}
		}
		if (n > 0) {
			buf[n] = '\0';
			if (strstr(buf, "\"speaker\":true") != NULL ||
			    strstr(buf, "\"speaker\":1") != NULL ||
			    strstr(buf, "speakerphone") != NULL) {
				spk = true;
			}
			if (strstr(buf, "\"active\":true") != NULL ||
			    strstr(buf, "\"active\":1") != NULL ||
			    strstr(buf, "\"voice_active\":true") != NULL ||
			    buf[0] == '1' || strncmp(buf, "active", 6) == 0 ||
			    strncmp(buf, "connected", 9) == 0) {
				active = true;
			}
		}
	}

	*out_speakerphone = spk;
	return active;
}

static void
cvp_send_v2_v3_media_info(uint16_t src_port, uint16_t cvp_h, uint16_t tx_port, uint16_t rx_port)
{
	/*
	 * Exact SM8150 CVD v2.3/2.4 vocproc channel & endpoint media setup
	 * (verified from stock RMX1931 0x10ee11c, 0x10edc48, and 0x10e6030):
	 *   1) SET_PARAM_V2 (0x1133d) on module 0x1316e: TX(0x1328f), RX(0x1328e), EC_REF(0x13290)
	 *      (payload = 16B set_param_v2 + 12B param_data_v2 + 40B ch_info = 68B)
	 *   2) SET_PARAM_V3 (0x13245) on module 0x1316e: TX(0x13254), RX(0x13253)
	 *      (payload = 16B set_param_v3 + 16B param_data_v3 + 44B ep_fmt = 76B)
	 *   3) TOPOLOGY_COMMIT (0x13198, 0B payload)
	 */
	struct {
		uint32_t mem_handle;
		uint32_t mem_addr_lsw;
		uint32_t mem_addr_msw;
		uint32_t mem_size;
		uint32_t module_id;
		uint32_t param_id;
		uint16_t param_size;
		uint16_t reserved;
		uint32_t num_channels;
		uint32_t bits_per_sample;
		uint8_t  ch_map[32];
	} __attribute__((packed)) ch_info;

	memset(&ch_info, 0, sizeof(ch_info));
	ch_info.mem_size = 12u + 40u;
	ch_info.module_id = VSS_MODULE_CVD_GENERIC;
	ch_info.param_size = 40u;

	/* TX: 1 ch mono FC (3), 16-bit */
	ch_info.param_id = VSS_PARAM_VOCPROC_TX_CHANNEL_INFO;
	ch_info.num_channels = 1u;
	ch_info.bits_per_sample = 16u;
	ch_info.ch_map[0] = 3u;
	(void)apr_call_ex(APR_SVC_ADSP_CVP, src_port, cvp_h, VSS_ICOMMON_CMD_SET_PARAM_V2,
	    &ch_info, sizeof(ch_info), 0, NULL, NULL, 500);

	/* RX: 2 ch stereo FL/FR (1, 2), 16-bit */
	memset(ch_info.ch_map, 0, sizeof(ch_info.ch_map));
	ch_info.param_id = VSS_PARAM_VOCPROC_RX_CHANNEL_INFO;
	ch_info.num_channels = 2u;
	ch_info.bits_per_sample = 16u;
	ch_info.ch_map[0] = 1u;
	ch_info.ch_map[1] = 2u;
	(void)apr_call_ex(APR_SVC_ADSP_CVP, src_port, cvp_h, VSS_ICOMMON_CMD_SET_PARAM_V2,
	    &ch_info, sizeof(ch_info), 0, NULL, NULL, 500);

	/* EC_REF: disabled (0 ch, 0 bits) */
	memset(ch_info.ch_map, 0, sizeof(ch_info.ch_map));
	ch_info.param_id = VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO;
	ch_info.num_channels = 0u;
	ch_info.bits_per_sample = 0u;
	(void)apr_call_ex(APR_SVC_ADSP_CVP, src_port, cvp_h, VSS_ICOMMON_CMD_SET_PARAM_V2,
	    &ch_info, sizeof(ch_info), 0, NULL, NULL, 500);

	struct {
		uint32_t mem_handle;
		uint32_t mem_addr_lsw;
		uint32_t mem_addr_msw;
		uint32_t mem_size;
		uint32_t module_id;
		uint16_t instance_id;
		uint16_t reserved0;
		uint32_t param_id;
		uint32_t param_size;
		uint32_t port_id;
		uint16_t num_channels;
		uint16_t bits_per_sample;
		uint32_t sample_rate;
		uint8_t  ch_map[32];
	} __attribute__((packed)) ep_fmt;

	memset(&ep_fmt, 0, sizeof(ep_fmt));
	ep_fmt.mem_size = 16u + 44u;
	ep_fmt.module_id = VSS_MODULE_CVD_GENERIC;
	ep_fmt.param_size = 44u;
	ep_fmt.bits_per_sample = 16u;
	ep_fmt.sample_rate = HAKIOS_AUDIO_RATE;

	/* TX endpoint media format */
	ep_fmt.param_id = VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO;
	ep_fmt.port_id = tx_port;
	ep_fmt.num_channels = 1u;
	ep_fmt.ch_map[0] = 3u;
	(void)apr_call_ex(APR_SVC_ADSP_CVP, src_port, cvp_h, VSS_ICOMMON_CMD_SET_PARAM_V3,
	    &ep_fmt, sizeof(ep_fmt), 0, NULL, NULL, 500);

	/* RX endpoint media format */
	memset(ep_fmt.ch_map, 0, sizeof(ep_fmt.ch_map));
	ep_fmt.param_id = VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO;
	ep_fmt.port_id = rx_port;
	ep_fmt.num_channels = 2u;
	ep_fmt.ch_map[0] = 1u;
	ep_fmt.ch_map[1] = 2u;
	(void)apr_call_ex(APR_SVC_ADSP_CVP, src_port, cvp_h, VSS_ICOMMON_CMD_SET_PARAM_V3,
	    &ep_fmt, sizeof(ep_fmt), 0, NULL, NULL, 500);

	(void)apr_call_ex(APR_SVC_ADSP_CVP, src_port, cvp_h, VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT,
	    NULL, 0, 0, NULL, NULL, 500);
}

static int
q6_voice_start(bool speakerphone)
{
	static const struct {
		uint16_t    src_port;
		const char *name;
	} voice_sessions[] = {
		{ 0u, "default modem voice" },
		{ 2u, "default volte voice" },
		{ 3u, "10DC1000" },
	};
	char session_name[20];
	uint16_t s_port = 0u;
	struct {
		uint8_t enable;
	} __attribute__((packed)) dual = { .enable = 1u };
	struct {
		uint16_t direction;
		uint16_t tx_port_id;
		uint32_t tx_topology_id;
		uint16_t rx_port_id;
		uint32_t rx_topology_id;
		uint32_t profile_id;
		uint32_t vocproc_mode;
		uint16_t ec_ref_port_id;
		char     name[20];
	} __attribute__((packed)) cvp_create;
	struct {
		uint16_t handle;
		uint16_t pad;
	} __attribute__((packed)) attach;
	struct {
		uint16_t direction;
		uint16_t mute_flag;
		uint16_t ramp_ms;
		uint16_t pad;
	} __attribute__((packed)) unmute = { .direction = 0u, .mute_flag = 0u, .ramp_ms = 20u };
	uint16_t mvm_h = 0, cvs_h = 0, cvp_h = 0;

	adsp_log("q6voice: starting cellular voice session (speakerphone=%d)", speakerphone ? 1 : 0);

	/* Pause/close ASM+ADM media route while keeping QUAT_MI2S_RX 0x1006 running */
	q6_close_media_stream();

	/* Start clocked QUAT_MI2S_TX (0x1007 SD0 mono) for CVP TX; fallback to PSEUDOPORT_01 */
	if (q6afe_start_i2s_port(AFE_PORT_ID_QUATERNARY_MI2S_TX, AFE_PORT_I2S_SD0, 0) == 0) {
		afe_tx_running = true;
		voice_tx_port = AFE_PORT_ID_QUATERNARY_MI2S_TX;
	} else {
		voice_tx_port = AFE_PORT_ID_PSEUDOPORT_01;
	}

	memset(session_name, 0, sizeof(session_name));
	for (size_t i = 0; i < sizeof(voice_sessions) / sizeof(voice_sessions[0]); i++) {
		memset(session_name, 0, sizeof(session_name));
		strncpy(session_name, voice_sessions[i].name, sizeof(session_name) - 1);
		s_port = voice_sessions[i].src_port;
		mvm_h = 0;
		if (apr_call_ex(APR_SVC_ADSP_MVM, s_port, 0, VSS_IMVM_CMD_CREATE_PASSIVE_CTL_SESSION,
		    session_name, sizeof(session_name), 0, &mvm_h, NULL, 1500) == 0 && mvm_h != 0) {
			voice_src_port = s_port;
			adsp_log("q6voice: MVM session '%s' opened (src_port=%u mvm=0x%x)",
			    session_name, s_port, mvm_h);
			break;
		}
	}
	if (mvm_h == 0) {
		adsp_log("q6voice: MVM CREATE_PASSIVE_CONTROL_SESSION failed");
		goto fail;
	}
	if (apr_call_ex(APR_SVC_ADSP_CVS, s_port, 0, VSS_ISTREAM_CMD_CREATE_PASSIVE_CTL_SESS,
	    session_name, sizeof(session_name), 0, &cvs_h, NULL, 1500) != 0 || cvs_h == 0) {
		adsp_log("q6voice: CVS CREATE_PASSIVE_CONTROL_SESSION failed");
		goto fail;
	}
	(void)apr_call_ex(APR_SVC_ADSP_MVM, s_port, mvm_h, VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL,
	    &dual, sizeof(dual), 0, NULL, NULL, 1000);

	memset(&cvp_create, 0, sizeof(cvp_create));
	cvp_create.direction = 2u; /* RX_TX */
	cvp_create.tx_port_id = voice_tx_port;
	cvp_create.tx_topology_id = VSS_IVOCPROC_TOPOLOGY_ID_NONE;
	cvp_create.rx_port_id = AFE_PORT_ID_QUATERNARY_MI2S_RX;
	cvp_create.rx_topology_id = VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT;
	cvp_create.profile_id = VSS_NETWORK_ID_DEFAULT;
	cvp_create.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
	cvp_create.ec_ref_port_id = 0xffffu;

	if (apr_call_ex(APR_SVC_ADSP_CVP, s_port, 0, VSS_IVOCPROC_CMD_CREATE_FULL_CTL_V3,
	    &cvp_create, sizeof(cvp_create), 0, &cvp_h, NULL, 1500) == 0 && cvp_h != 0) {
		cvp_send_v2_v3_media_info(s_port, cvp_h, voice_tx_port, AFE_PORT_ID_QUATERNARY_MI2S_RX);
	} else if (apr_call_ex(APR_SVC_ADSP_CVP, s_port, 0, VSS_IVOCPROC_CMD_CREATE_FULL_CTL_V2,
	    &cvp_create, sizeof(cvp_create), 0, &cvp_h, NULL, 1500) == 0 && cvp_h != 0) {
		cvp_send_v2_v3_media_info(s_port, cvp_h, voice_tx_port, AFE_PORT_ID_QUATERNARY_MI2S_RX);
	} else {
		cvp_create.rx_topology_id = VSS_IVOCPROC_TOPOLOGY_ID_NONE;
		if (apr_call_ex(APR_SVC_ADSP_CVP, s_port, 0, VSS_IVOCPROC_CMD_CREATE_FULL_CTL_V3,
		    &cvp_create, sizeof(cvp_create), 0, &cvp_h, NULL, 1500) == 0 && cvp_h != 0) {
			cvp_send_v2_v3_media_info(s_port, cvp_h, voice_tx_port, AFE_PORT_ID_QUATERNARY_MI2S_RX);
		} else {
			adsp_log("q6voice: CVP CREATE_FULL_CONTROL_SESSION failed");
			goto fail;
		}
	}

	if (apr_call_ex(APR_SVC_ADSP_CVP, s_port, cvp_h, VSS_IVOCPROC_CMD_ENABLE,
	    NULL, 0, 0, NULL, NULL, 1500) != 0) {
		adsp_log("q6voice: CVP ENABLE failed");
		goto fail;
	}

	memset(&attach, 0, sizeof(attach));
	attach.handle = cvp_h;
	if (apr_call_ex(APR_SVC_ADSP_MVM, s_port, mvm_h, VSS_IMVM_CMD_ATTACH_VOCPROC,
	    &attach, 2u, 0, NULL, NULL, 1500) != 0) {
		adsp_log("q6voice: MVM ATTACH_VOCPROC failed");
		goto fail;
	}

	/* Unmute TX (0) on CVS and RX (1) on CVP */
	(void)apr_call_ex(APR_SVC_ADSP_CVS, s_port, cvs_h, VSS_IVOLUME_CMD_MUTE_V2,
	    &unmute, 6u, 0, NULL, NULL, 800);
	unmute.direction = 1u;
	(void)apr_call_ex(APR_SVC_ADSP_CVP, s_port, cvp_h, VSS_IVOLUME_CMD_MUTE_V2,
	    &unmute, 6u, 0, NULL, NULL, 800);

	{
		int start_rc = apr_call_ex(APR_SVC_ADSP_MVM, s_port, mvm_h,
		    VSS_IMVM_CMD_START_VOICE, NULL, 0, 0, NULL, NULL, 1500);
		if (start_rc != 0) {
			adsp_log("q6voice: MVM START_VOICE rc=%d (awaiting MPSS dual-control vote)",
			    start_rc);
		}
	}

	g_status.mvm_handle = mvm_h;
	g_status.cvs_handle = cvs_h;
	g_status.cvp_handle = cvp_h;
	g_status.voice_active = true;
	g_status.voice_speakerphone = speakerphone;
	snprintf(g_status.state, sizeof(g_status.state), "voice_call");
	(void)max98927_set_voice_mode(true, speakerphone);
	adsp_log("q6voice: active (mvm=0x%x cvs=0x%x cvp=0x%x)", mvm_h, cvs_h, cvp_h);
	adsp_status_write();
	return 0;

fail:
	if (cvp_h != 0) {
		(void)apr_call_ex(APR_SVC_ADSP_CVP, s_port, cvp_h, APR_CMD_DESTROY_SESSION, NULL, 0, 0, NULL, NULL, 500);
	}
	if (cvs_h != 0) {
		(void)apr_call_ex(APR_SVC_ADSP_CVS, s_port, cvs_h, APR_CMD_DESTROY_SESSION, NULL, 0, 0, NULL, NULL, 500);
	}
	if (mvm_h != 0) {
		(void)apr_call_ex(APR_SVC_ADSP_MVM, s_port, mvm_h, APR_CMD_DESTROY_SESSION, NULL, 0, 0, NULL, NULL, 500);
	}
	if (afe_tx_running) {
		q6afe_stop_port(AFE_PORT_ID_QUATERNARY_MI2S_TX);
		afe_tx_running = false;
	}
	(void)q6_open_media_stream();
	return -1;
}

static void
q6_voice_stop(void)
{
	struct {
		uint16_t handle;
	} __attribute__((packed)) detach = { .handle = g_status.cvp_handle };

	if (!g_status.voice_active) {
		return;
	}
	adsp_log("q6voice: stopping cellular voice session");

	if (g_status.mvm_handle != 0) {
		(void)apr_call_ex(APR_SVC_ADSP_MVM, voice_src_port, g_status.mvm_handle,
		    VSS_IMVM_CMD_STOP_VOICE, NULL, 0, 0, NULL, NULL, 1000);
		if (g_status.cvp_handle != 0) {
			(void)apr_call_ex(APR_SVC_ADSP_MVM, voice_src_port, g_status.mvm_handle,
			    VSS_IMVM_CMD_DETACH_VOCPROC, &detach, sizeof(detach), 0, NULL, NULL, 1000);
		}
	}
	if (g_status.cvp_handle != 0) {
		(void)apr_call_ex(APR_SVC_ADSP_CVP, voice_src_port, g_status.cvp_handle,
		    VSS_IVOCPROC_CMD_DISABLE, NULL, 0, 0, NULL, NULL, 800);
		(void)apr_call_ex(APR_SVC_ADSP_CVP, voice_src_port, g_status.cvp_handle,
		    APR_CMD_DESTROY_SESSION, NULL, 0, 0, NULL, NULL, 800);
	}
	if (g_status.cvs_handle != 0) {
		(void)apr_call_ex(APR_SVC_ADSP_CVS, voice_src_port, g_status.cvs_handle,
		    APR_CMD_DESTROY_SESSION, NULL, 0, 0, NULL, NULL, 800);
	}
	if (g_status.mvm_handle != 0) {
		(void)apr_call_ex(APR_SVC_ADSP_MVM, voice_src_port, g_status.mvm_handle,
		    APR_CMD_DESTROY_SESSION, NULL, 0, 0, NULL, NULL, 800);
	}
	if (afe_tx_running) {
		q6afe_stop_port(AFE_PORT_ID_QUATERNARY_MI2S_TX);
		afe_tx_running = false;
	}

	g_status.mvm_handle = 0;
	g_status.cvs_handle = 0;
	g_status.cvp_handle = 0;
	g_status.voice_active = false;
	g_status.voice_speakerphone = false;

	(void)max98927_set_voice_mode(false, false);
	(void)max98927_set_enable(false);
	(void)q6_open_media_stream();
	adsp_status_write();
}

/* ============================================================================
 * 4. Top-level Bringup, Real-Time Tick & Teardown
 * ============================================================================ */

int
adsp_q6_bringup_playback(void)
{
	/*
	 * Configure apps_smmu (SID 0x1b21 mask 0x0f -> audio DMA in 0xC0000000 via
	 * IOVA 0x1:C0000000). RMX1931's adsp.mdt runs all Elite/AVS audio services
	 * monolithically inside Root PD (pd=0); do NOT spawn "audiopd" over FastRPC!
	 */
	if (adsp_smmu_setup() != 0) {
		snprintf(g_status.last_error, sizeof(g_status.last_error), "apps_smmu 0x1b21 setup failed");
		return -1;
	}
	adsp_status_write();

	if (q6core_wait_ready(15000) != 0) {
		snprintf(g_status.last_error, sizeof(g_status.last_error), "Q6Core AVCS not ready");
		return -1;
	}
	g_status.audiopd_spawned = true;
	adsp_status_write();
	tlmm_setup_quat_mi2s();

	{
		int clk_rc = -1;
		for (int attempt = 0; attempt < 8 && !g_stop_requested; attempt++) {
			clk_rc = q6afe_set_quad_mi2s_clk(1536000u);
			if (clk_rc == 0) {
				break;
			}
			(void)adsp_glink_poll(300);
		}
		if (clk_rc != 0) {
			adsp_log("q6afe: warning: QUAD_MI2S_IBIT clock set returned error, continuing");
		}
	}
	if (q6afe_start_i2s_port(AFE_PORT_ID_QUATERNARY_MI2S_RX, AFE_PORT_I2S_SD1, 1) != 0) {
		snprintf(g_status.last_error, sizeof(g_status.last_error), "Q6AFE 0x1006 start failed");
		return -1;
	}
	g_status.afe_quat_rx_up = true;
	adsp_status_write();

	/* Initialize MAX98937L@0x39 & MAX98937R@0x3a while I2S BCLK/WS are live */
	if (max98927_init_stereo() != 0) {
		adsp_log("max98937: warning: neither 0x39 nor 0x3a responded to probe");
	}
	adsp_status_write();

	if (q6_open_media_stream() != 0) {
		snprintf(g_status.last_error, sizeof(g_status.last_error), "Q6ADM/Q6ASM stream open failed");
		return -1;
	}
	adsp_smmu_check_fault("post-stream-open");
	last_nonsilent_ms = 0;
	return 0;
}

void
adsp_q6_play_tone_Start(unsigned duration_ms)
{
	tone_frames_total = ((uint64_t)duration_ms * HAKIOS_AUDIO_RATE) / 1000ULL;
	tone_frames_left = tone_frames_total;
	tone_phase_idx = 0;
}

bool
adsp_q6_tone_active(void)
{
	return tone_frames_left > 0;
}

void
adsp_q6_tick(void)
{
	uint64_t cur = now_ms();

#ifdef ADSPD_BOARD_DAVINCI
	last_voice_poll_ms = cur; /* davinci: no modem voice routing on this port */
#endif
	if (cur - last_voice_poll_ms >= 100ULL) {
		bool want_spk = false;
		bool want_voice = detect_voice_call_wanted(&want_spk);
		last_voice_poll_ms = cur;

		if (want_voice && !g_status.voice_active) {
			if (cur >= voice_retry_after_ms) {
				if (q6_voice_start(want_spk) != 0) {
					voice_retry_after_ms = now_ms() + 2500ULL;
				} else {
					voice_retry_after_ms = 0;
				}
			}
		} else if (!want_voice && g_status.voice_active) {
			voice_retry_after_ms = 0;
			q6_voice_stop();
		} else if (want_voice && g_status.voice_active &&
		    want_spk != g_status.voice_speakerphone) {
			g_status.voice_speakerphone = want_spk;
			(void)max98927_set_voice_mode(true, want_spk);
			adsp_status_write();
		}
	}

	if (g_status.voice_active || !g_status.asm_stream_up) {
		return;
	}

	int16_t pcm_buf[ADSP_PCM_PERIOD_FRAMES * HAKIOS_AUDIO_CHANNELS];
	for (uint32_t p = 0; p < ADSP_DMA_PERIODS; p++) {
		if (!period_ready[p]) {
			continue;
		}
		bool signal = fill_period_pcm(pcm_buf, ADSP_PCM_PERIOD_FRAMES);
		uint64_t pa = ADSP_DMA_PA + (uint64_t)p * ADSP_DMA_PERIOD_ALLOC;
		(void)pm_wr(pa, pcm_buf, ADSP_PCM_PERIOD_BYTES);
		(void)q6_send_period_write(p);

		if (signal) {
			last_nonsilent_ms = cur;
			if (!g_status.amp_enabled) {
				(void)AMP_SET_ENABLE(true);
			}
		}
	}

	if (g_status.amp_enabled && last_nonsilent_ms != 0 &&
	    cur - last_nonsilent_ms > AMP_SILENCE_SHUTOFF_MS) {
		(void)AMP_SET_ENABLE(false);
	}
}

void
adsp_q6_teardown(void)
{
	(void)max98927_set_enable(false);
	if (g_status.voice_active) {
		q6_voice_stop();
	}
	q6_close_media_stream();
	if (g_status.asm_map_handle != 0) {
		uint32_t h = g_status.asm_map_handle;
		(void)apr_call(APR_SVC_ASM, 0, ASM_CMD_SHARED_MEM_UNMAP_REGIONS,
		    &h, sizeof(h), 0, NULL);
		g_status.asm_map_handle = 0;
	}
	if (g_status.afe_quat_rx_up) {
		q6afe_stop_port(AFE_PORT_ID_QUATERNARY_MI2S_RX);
		(void)q6afe_set_quad_mi2s_clk(0);
		g_status.afe_quat_rx_up = false;
	}
}

/* davinci step 1: AVCS readiness only (no SMMU/AFE/amplifier). */
int
adsp_q6_core_probe(void)
{
	return q6core_wait_ready(15000);
}

#ifdef ADSPD_BOARD_DAVINCI
/* ============================================================================
 * 5. davinci step 2: PRIMARY MI2S RX + NXP TFA9874 + one short test tone
 * ============================================================================ */

static int
davinci_amp_guard(const char *tag)
{
	bool fault = false;

	if (!tfa9874_is_on()) {
		return 0;
	}
	if (tfa9874_status(tag, &fault) != 0 || fault) {
		adsp_log("davinci step 2: TFA9874 alarm or status read failure while %s: amplifier off now", tag);
		(void)tfa9874_amp_enable(false);
		(void)tfa9874_power_down();
		return -1;
	}
	return 0;
}

int
adsp_q6_davinci_beep(unsigned duration_ms, unsigned freq_hz, int amplitude)
{
	uint64_t t0 = now_ms(), deadline, last_guard;
	unsigned long long frames0 = 0, played = 0;
	bool amp_ready = false, afe_up = false, stream_up = false, amp_on = false, fault = false;
	bool timed_out = false;
	int clk_rc = -1, rc = -1;
	double dbfs;

	/* hard limits whatever the caller asks: 2 s, -20 dBFS peak */
	if (duration_ms > 2000u) duration_ms = 2000u;
	if (duration_ms < 100u) duration_ms = 100u;
	if (freq_hz < 200u || freq_hz > 4000u) freq_hz = 1000u;
	if (amplitude > 3277) amplitude = 3277;
	if (amplitude < 1) amplitude = 1;
	tone_freq_hz = (double)freq_hz;
	tone_amp = (double)amplitude;
	dbfs = 20.0 * log10((double)amplitude / 32767.0);
	adsp_log("davinci step 2: speaker test %u ms %u Hz peak %d/32767 (%.1f dBFS) on PRIMARY MI2S RX 0x%04x + TFA9874 0x%02x",
	    duration_ms, freq_hz, amplitude, dbfs, (unsigned)AFE_SPK_RX_PORT, DAVINCI_TFA_I2C_ADDR);
	snprintf(g_status.state, sizeof(g_status.state), "step2_beep");
	adsp_status_write();

	/* 1. apps SMMU stream for the ASM shared buffers (SID 0x1b21) */
	if (adsp_smmu_setup() != 0) {
		adsp_log("davinci step 2: SMMU SID 0x%x setup failed: no stream", ADSP_AUDIO_SMMU_SID);
		goto out;
	}
	adsp_smmu_check_fault("davinci-smmu");

	/* 2. pins, then the amplifier configured but still powered down */
	tlmm_setup_pri_mi2s();
	if (tfa9874_cnt_load(DAVINCI_TFA_CNT_PATH) == 0 && tfa9874_probe() == 0 && tfa9874_configure() == 0) {
		amp_ready = true;
	} else {
		adsp_log("davinci step 2: TFA9874 not ready: stream still run for the APR proof, amplifier powered down");
	}

	/* 3. LPASS bit clock of PRIMARY MI2S, then the AFE port */
	for (int attempt = 0; attempt < 4 && !g_stop_requested; attempt++) {
		clk_rc = q6afe_set_quad_mi2s_clk(AFE_SPK_BCLK_HZ);
		if (clk_rc == 0) {
			break;
		}
		(void)adsp_glink_poll(300);
	}
	adsp_log("q6afe: PRI_MI2S_IBIT (clk id 0x%x) %u Hz -> %s", (unsigned)AFE_SPK_CLK_ID, AFE_SPK_BCLK_HZ,
	    clk_rc == 0 ? "ACK" : "ERROR (port start tried anyway)");
	if (q6afe_start_i2s_port(AFE_SPK_RX_PORT, AFE_PORT_I2S_SD0, 1) != 0) {
		adsp_log("davinci step 2: AFE port 0x%04x start failed", (unsigned)AFE_SPK_RX_PORT);
		goto out;
	}
	afe_up = true;
	g_status.afe_quat_rx_up = true;

	/* 4. amplifier out of power-down now that BCK/WS run */
	if (amp_ready && tfa9874_power_up(300) != 0) {
		adsp_log("davinci step 2: TFA9874 sees no stable clock from PRIMARY MI2S: amplifier stays off");
		amp_ready = false;
		(void)tfa9874_power_down();
	}

	/* 5. ADM COPP + ASM stream, primed with silence */
	if (q6_open_media_stream() != 0) {
		adsp_log("davinci step 2: ADM/ASM stream open failed");
		goto out;
	}
	stream_up = true;
	adsp_smmu_check_fault("davinci-stream-open");

	/* 6. amplifier on over silence (no pop), then the tone */
	if (amp_ready && tfa9874_amp_enable(true) == 0) {
		amp_on = true;
	}
	frames0 = g_status.frames_played;
	tone_peak = 0;
	adsp_q6_play_tone_Start(duration_ms);
	adsp_log("davinci step 2: tone started (amplifier %s)", amp_on ? "ON" : "OFF");
	deadline = now_ms() + duration_ms + 1500u;
	last_guard = now_ms();
	while (!g_stop_requested) {
		(void)adsp_glink_poll(4);
		adsp_q6_tick();
		if (amp_on && now_ms() - last_guard >= 250u) {
			last_guard = now_ms();
			if (davinci_amp_guard("playing") != 0) {
				amp_on = false;
				fault = true;
				tone_frames_left = 0;
			}
		}
		if (!adsp_q6_tone_active()) {
			break;
		}
		if (now_ms() >= deadline) {
			timed_out = true;
			tone_frames_left = 0;
			break;
		}
	}
	/* let the 8 x 20 ms queued periods drain */
	for (int d = 0; d < 60 && !g_stop_requested; d++) {
		(void)adsp_glink_poll(4);
		adsp_q6_tick();
	}
	played = g_status.frames_played - frames0;
	rc = (!timed_out && !fault) ? 0 : -1;

out:
	if (amp_on || amp_ready) {
		(void)tfa9874_status("after tone", NULL);
		(void)tfa9874_amp_enable(false);
	}
	/* always: leaves the TFA9874 in AMPE=0 PWDN=1 whenever it answered on I2C (no-op otherwise) */
	(void)tfa9874_power_down();
	if (stream_up) {
		q6_close_media_stream();
	}
	if (g_status.asm_map_handle != 0) {
		uint32_t h = g_status.asm_map_handle;
		(void)apr_call(APR_SVC_ASM, 0, ASM_CMD_SHARED_MEM_UNMAP_REGIONS, &h, sizeof(h), 0, NULL);
		g_status.asm_map_handle = 0;
	}
	if (afe_up) {
		q6afe_stop_port(AFE_SPK_RX_PORT);
		(void)q6afe_set_quad_mi2s_clk(0);
		g_status.afe_quat_rx_up = false;
	}
	adsp_smmu_check_fault("davinci-end");
	adsp_log("davinci step 2 done: rc=%d amp=%s afe=%d stream=%d frames=%llu (%llu ms) writes=%llu underruns=%llu peak=%d fault=%d timeout=%d in %llu ms",
	    rc, amp_on ? "played" : (amp_ready ? "ready-not-on" : "off"), afe_up ? 1 : 0, stream_up ? 1 : 0, played,
	    played * 1000ULL / HAKIOS_AUDIO_RATE, (unsigned long long)g_status.periods_written,
	    (unsigned long long)g_status.underruns, (int)tone_peak, fault ? 1 : 0, timed_out ? 1 : 0,
	    (unsigned long long)(now_ms() - t0));
	snprintf(g_status.state, sizeof(g_status.state), rc == 0 && amp_on ? "step2_beep_played" : "step2_beep_failed");
	adsp_status_write();
	return rc;
}

/* ============================================================================
 * son3 step 3: iOS sounds (HotAudio.driver -> /tmp/hot-audio.shm) -> ASM -> PRIMARY MI2S -> TFA9874.
 * Safety as the beep: digital ceiling (-15 dBFS peak or lower, applied in fill_period_pcm), amplifier
 * enabled only while there is signal (off after 3 s of silence), status/alarm read every 250 ms while on
 * (any alarm = AMPE=0 + PWDN=1 and no amplifier for the rest of the boot), 180 s continuous cap, amp off
 * as soon as the ADSP reports ERR_FATAL.
 * ============================================================================ */
static bool     hot_running, hot_amp_allowed, hot_amp_ready;
static uint64_t hot_amp_on_since, hot_last_guard, hot_cut_until, hot_t0;
static unsigned hot_amp_switches, hot_db = DAVINCI_HOT_DB_MIN;

static void
davinci_hot_amp(bool on)
{
	uint64_t cur = now_ms();

	if (on) {
		if (!hot_running || !hot_amp_allowed || g_adsp_err_fatal || cur < hot_cut_until || g_status.amp_enabled) {
			return;
		}
		if (tfa9874_amp_enable(true) == 0) {
			g_status.amp_enabled = true;
			hot_amp_on_since = cur;
			hot_last_guard = cur;
			hot_amp_switches++;
			adsp_log_level(hot_amp_switches <= 20u ? 2 : 0,
			    "davinci step 3: iOS sound -> amplifier ON (#%u, ceiling -%u dBFS)", hot_amp_switches, hot_db);
		} else {
			hot_amp_allowed = false;
			adsp_log_level(2, "davinci step 3: AMPE=1 refused by the TFA9874 checks: no amplifier for this boot");
		}
	} else if (g_status.amp_enabled) {
		(void)tfa9874_amp_enable(false);
		g_status.amp_enabled = false;
		adsp_log_level(hot_amp_switches <= 20u ? 2 : 0, "davinci step 3: silence -> amplifier OFF after %llu ms",
		    (unsigned long long)(cur - hot_amp_on_since));
	}
}

int
adsp_q6_davinci_hot_start(unsigned ceiling_db)
{
	int clk_rc = -1;

	if (ceiling_db < DAVINCI_HOT_DB_MIN) ceiling_db = DAVINCI_HOT_DB_MIN;
	if (ceiling_db > 40u) ceiling_db = 40u;
	hot_db = ceiling_db;
	hot_ceiling = (int32_t)lrint(32767.0 * pow(10.0, -(double)ceiling_db / 20.0));
	hot_t0 = now_ms();
	adsp_log_level(2, "davinci step 3: HotAudio -> PRIMARY MI2S 0x%04x, ceiling -%u dBFS (peak %d/32767), shm %s",
	    (unsigned)AFE_SPK_RX_PORT, ceiling_db, (int)hot_ceiling, g_shm != NULL ? "ok" : "MISSING");
	if (g_adsp_err_fatal) {
		adsp_log_level(2, "davinci step 3: ADSP already in ERR_FATAL: not started");
		return -1;
	}
	if (adsp_smmu_setup() != 0) {
		adsp_log_level(2, "davinci step 3: SMMU setup failed");
		return -1;
	}
	tlmm_setup_pri_mi2s();
	hot_amp_ready = tfa9874_cnt_load(DAVINCI_TFA_CNT_PATH) == 0 && (tfa9874_found() || tfa9874_probe() == 0) &&
	    tfa9874_configure() == 0;
	for (int attempt = 0; attempt < 4 && !g_stop_requested; attempt++) {
		clk_rc = q6afe_set_quad_mi2s_clk(AFE_SPK_BCLK_HZ);
		if (clk_rc == 0) {
			break;
		}
		(void)adsp_glink_poll(300);
	}
	if (q6afe_start_i2s_port(AFE_SPK_RX_PORT, AFE_PORT_I2S_SD0, 1) != 0) {
		adsp_log_level(2, "davinci step 3: AFE port 0x%04x start failed (clk %s)", (unsigned)AFE_SPK_RX_PORT,
		    clk_rc == 0 ? "ACK" : "ERROR");
		(void)tfa9874_power_down();
		return -1;
	}
	g_status.afe_quat_rx_up = true;
	if (hot_amp_ready && tfa9874_power_up(300) != 0) {
		adsp_log("davinci step 3: TFA9874 sees no stable clock: amplifier stays off");
		hot_amp_ready = false;
		(void)tfa9874_power_down();
	}
	if (q6_open_media_stream() != 0) {
		adsp_log_level(2, "davinci step 3: ADM/ASM stream open failed");
		(void)tfa9874_power_down();
		q6afe_stop_port(AFE_SPK_RX_PORT);
		(void)q6afe_set_quad_mi2s_clk(0);
		g_status.afe_quat_rx_up = false;
		return -1;
	}
	if (g_shm != NULL) {
		/* start from "now": do not play what HotAudio queued before the stream existed */
		uint32_t w = __atomic_load_n(&g_shm->write_frames, __ATOMIC_ACQUIRE);
		__atomic_store_n(&g_shm->read_frames, w, __ATOMIC_RELEASE);
		jb_last_w = w;
		for (unsigned i = 0; i < 7u; i++) {
			jb_r0[i] = __atomic_load_n(&g_shm->reserved[i], __ATOMIC_ACQUIRE);
		}
		jb_act_seen = jb_r0[HOT_AUDIO_R_ACT_EVENTS];
	}
	{
		/* son5: /var/local/adspd-buffer-ms = fixed cushion (20..400 ms), 0 = son4 behaviour (no cushion) */
		char t[16] = "";
		int fd = open("/var/local/adspd-buffer-ms", O_RDONLY | O_CLOEXEC);
		if (fd >= 0) {
			ssize_t n = read(fd, t, sizeof(t) - 1);
			close(fd);
			if (n > 0) {
				unsigned ms;
				t[n] = '\0';
				ms = (unsigned)strtoul(t, NULL, 10);
				if (ms == 0u) {
					jb_off = true;
				} else {
					if (ms < 20u) ms = 20u;
					if (ms > 400u) ms = 400u;
					jb_fixed = true;
					jb_target = ms * (HAKIOS_AUDIO_RATE / 1000u);
				}
			}
		}
		adsp_log_level(2, "davinci step 3: jitter buffer %s (target %u ms%s, tail after %u ms quiet, trim above +%u ms)",
		    jb_off ? "OFF (/var/local/adspd-buffer-ms = 0: son4 behaviour)" : "on",
		    jb_target * 1000u / HAKIOS_AUDIO_RATE, jb_fixed ? ", fixed by /var/local/adspd-buffer-ms" :
		    ", adaptive: 100 ms raised to the largest HAL write + 40 ms, at most 200 ms", jb_idle_ms(), JB_TRIM_FRAMES * 1000u / HAKIOS_AUDIO_RATE);
	}
	hot_frames_ios = 0;
	hot_peak = 0;
	hot_running = true;
	hot_amp_allowed = hot_amp_ready;
	snprintf(g_status.state, sizeof(g_status.state), hot_amp_ready ? "step3_hotaudio_amp" : "step3_hotaudio_noamp");
	adsp_status_write();
	adsp_log_level(2, "davinci step 3: HotAudio stream running (amplifier %s, %s)",
	    hot_amp_ready ? "armed: on with signal" : "NOT available: stream only, nothing audible",
	    g_shm != NULL ? "reading /tmp/hot-audio.shm" : "no shm: silence");
	return 0;
}

void
adsp_q6_davinci_hot_service(void)
{
	uint64_t cur;

	if (!hot_running) {
		return;
	}
	if (g_adsp_err_fatal) {
		hot_running = false;
		if (g_status.amp_enabled) {
			(void)tfa9874_amp_enable(false);
			g_status.amp_enabled = false;
		}
		(void)tfa9874_power_down();
		adsp_log_level(2, "davinci step 3: ADSP ERR_FATAL: amplifier off + powered down, HotAudio stopped");
		return;
	}
	adsp_q6_tick();
	cur = now_ms();
	jb_observe(cur);
	jb_haptic_forward();
	amx_forward(cur);
	if (g_status.amp_enabled) {
		if (cur - hot_last_guard >= 250u) {
			uint64_t g0;
			hot_last_guard = cur;
			g0 = now_ms();
			if (davinci_amp_guard("hot") != 0) {
				g_status.amp_enabled = false;
				hot_amp_allowed = false;
				adsp_log_level(2, "davinci step 3: TFA9874 alarm: amplifier off for the rest of this boot");
			}
			if (now_ms() - g0 > jb_guard_max_ms) {
				jb_guard_max_ms = now_ms() - g0;
			}
		}
		if (g_status.amp_enabled && cur - hot_amp_on_since > DAVINCI_HOT_AMP_MAX_MS) {
			(void)tfa9874_amp_enable(false);
			g_status.amp_enabled = false;
			hot_cut_until = cur + 10000u;
			adsp_log_level(2, "davinci step 3: amplifier on for %u s without a pause: forced off 10 s",
			    DAVINCI_HOT_AMP_MAX_MS / 1000u);
		}
	}
}

void
adsp_q6_davinci_hot_report(void)
{
	if (!hot_running && hot_t0 == 0) {
		return;
	}
	adsp_log_level(2, "davinci step 3: %s, frames from iOS %llu (%llu ms), peak after ceiling %d/32767, underruns %llu, "
	    "periods %llu, amp %s (switches %u); shm write_frames %u speaker_running %u volume_q16 %u",
	    hot_running ? "running" : "stopped",
	    (unsigned long long)hot_frames_ios, (unsigned long long)(hot_frames_ios * 1000ULL / HAKIOS_AUDIO_RATE),
	    (int)hot_peak, (unsigned long long)g_status.underruns, (unsigned long long)g_status.periods_written,
	    g_status.amp_enabled ? "ON" : (hot_amp_allowed ? "armed" : "unavailable"), hot_amp_switches,
	    g_shm != NULL ? __atomic_load_n(&g_shm->write_frames, __ATOMIC_ACQUIRE) : 0u,
	    g_shm != NULL ? __atomic_load_n(&g_shm->speaker_running, __ATOMIC_ACQUIRE) : 0u,
	    g_shm != NULL ? __atomic_load_n(&g_shm->volume_q16, __ATOMIC_ACQUIRE) : 0u);
	/* son5: jitter buffer, producer (HAL) timing and plugin telemetry */
	{
		uint64_t best_ms = jb_best_ms, best_rate = jb_best_rate;
		uint32_t rr[7] = { 0 };
		bool p5 = false;

		if (jb_burst_t1 > jb_burst_t0 + 500u && jb_burst_t1 - jb_burst_t0 > best_ms) {
			best_ms = jb_burst_t1 - jb_burst_t0;
			best_rate = (uint64_t)(jb_burst_w1 - jb_burst_w0) * 1000u / best_ms;
		}
		if (g_shm != NULL) {
			for (unsigned i = 0; i < 7u; i++) {
				rr[i] = __atomic_load_n(&g_shm->reserved[i], __ATOMIC_ACQUIRE);
			}
			p5 = rr[HOT_AUDIO_R_MAGIC] == HOT_AUDIO_STATS_MAGIC;
		}
		adsp_log_level(2, "davinci step 3 buffer: %s target %u ms, underruns %llu (iOS writing, ring empty), refills %llu, "
		    "tails %llu, trims %llu (%llu frames), level %u..%u ms, son4-style partial periods %llu; HAL writes: largest %u frames, "
		    "longest gap %llu ms, producer %llu frames/s over %llu ms (ADSP clock 48000); amp guard max %llu ms",
		    jb_off ? "OFF" : "on", jb_target * 1000u / HAKIOS_AUDIO_RATE, (unsigned long long)jb_starved,
		    (unsigned long long)jb_refills, (unsigned long long)jb_tails, (unsigned long long)jb_trims,
		    (unsigned long long)jb_trim_frames, jb_level_min == 0xffffffffu ? 0u : jb_level_min * 1000u / HAKIOS_AUDIO_RATE,
		    jb_level_max * 1000u / HAKIOS_AUDIO_RATE, (unsigned long long)jb_old_partial, jb_chunk_max,
		    (unsigned long long)jb_gap_max_ms, (unsigned long long)best_rate, (unsigned long long)best_ms,
		    (unsigned long long)jb_guard_max_ms);
		if (p5) {
			adsp_log_level(2, "davinci step 3 plugin: HotAudio son5 telemetry: Speaker WriteMix %u calls, frames last %u max %u, "
			    "HAL cycle discontinuities %u (%u frames); Actuator events %u, last peak %u, max peak %u, plugin writes "
			    "/dev/hakios-haptic %s (errno %u), forwarded by adspd %u",
			    rr[HOT_AUDIO_R_SPK_CALLS] - jb_r0[HOT_AUDIO_R_SPK_CALLS], rr[HOT_AUDIO_R_SPK_FRAMES] & 0xffffu,
			    rr[HOT_AUDIO_R_SPK_FRAMES] >> 16, rr[HOT_AUDIO_R_SPK_GAPS] - jb_r0[HOT_AUDIO_R_SPK_GAPS],
			    rr[HOT_AUDIO_R_SPK_GAP_FRAMES] - jb_r0[HOT_AUDIO_R_SPK_GAP_FRAMES],
			    rr[HOT_AUDIO_R_ACT_EVENTS] - jb_r0[HOT_AUDIO_R_ACT_EVENTS], rr[HOT_AUDIO_R_ACT_STATE] & 0xffffu,
			    jb_act_peak_max, (rr[HOT_AUDIO_R_ACT_STATE] & HOT_AUDIO_ACT_FD_OK) ? "yes" : "no",
			    (rr[HOT_AUDIO_R_ACT_STATE] >> 16) & 0xffu, jb_act_forwarded);
		} else {
			adsp_log_level(2, "davinci step 3 plugin: no son5 telemetry (HotAudio.driver before son5, or no Speaker/Actuator IO "
			    "since adspd started)");
		}
		/* son6: HAL timing seen from inside the plugin, devices iOS started, Actuator use, audiomxd log relay */
		if (g_shm != NULL) {
			uint32_t t[HOT_AUDIO_T_WORDS];
			const uint32_t *src = HOT_AUDIO_TELE(g_shm);
			uint32_t lk;

			for (unsigned i = 0; i < HOT_AUDIO_T_WORDS; i++) {
				t[i] = __atomic_load_n(&src[i], __ATOMIC_ACQUIRE);
			}
			lk = t[HOT_AUDIO_T_SHM_LOCK];
			adsp_log_level(2, "davinci step 3 plugin son6: %s; WriteMix max %u us, cycle lead min %d us max %d us, late cycles %u, "
			    "WriteMix gap max %u us, ZeroTimeStamp gap max %u us, last discontinuity at lead %d us after %u us, HAL lead %u frames "
			    "(nominal IO %u), ring mlock %s (%u); StartIO Speaker %u Hawking %u Actuator %u Codec %u Baseband %u; Actuator: "
			    "clients %u, property reads %u, WriteMix %u, IV reads %u; Speaker clients %u, last client pid %u",
			    t[HOT_AUDIO_T_MAGIC] == HOT_AUDIO_T_MAGIC_V ? "son6 IO seen" : "no son6 Speaker IO yet",
			    t[HOT_AUDIO_T_WM_MAX_US], (int32_t)t[HOT_AUDIO_T_LEAD_MIN_US], (int32_t)t[HOT_AUDIO_T_LEAD_MAX_US],
			    t[HOT_AUDIO_T_LATE_CYCLES], t[HOT_AUDIO_T_CALL_GAP_MAX_US], t[HOT_AUDIO_T_ZTS_MAX_GAP_US],
			    (int32_t)t[HOT_AUDIO_T_GAP_LEAD_US], t[HOT_AUDIO_T_GAP_CALL_US], t[HOT_AUDIO_T_HAL_LEAD_FR] & 0xffffu,
			    t[HOT_AUDIO_T_HAL_LEAD_FR] >> 16, lk == 1u ? "ok" : lk == 0u ? "unknown" : "FAILED", lk & 0xffu,
			    t[HOT_AUDIO_T_START_SPK], t[HOT_AUDIO_T_START_HAW], t[HOT_AUDIO_T_START_ACT], t[HOT_AUDIO_T_START_COD],
			    t[HOT_AUDIO_T_START_BBV], t[HOT_AUDIO_T_ACT_CLIENTS], t[HOT_AUDIO_T_ACT_PROPS], t[HOT_AUDIO_T_ACT_CALLS],
			    t[HOT_AUDIO_T_ACT_IV_READS], t[HOT_AUDIO_T_SPK_CLIENTS], t[HOT_AUDIO_T_LAST_CLIENT]);
		}
		adsp_log_level(2, "davinci step 3 audiomxd log: %s, %llu bytes read, %llu lines, %llu matched, %llu forwarded, %llu suppressed "
		    "(cap %u)", amx_fd >= 0 ? AMX_LOG_PATH " open" : AMX_LOG_PATH " absent (image without the son6 audiomxd stderr)",
		    (unsigned long long)amx_bytes, (unsigned long long)amx_lines, (unsigned long long)amx_matched,
		    (unsigned long long)amx_forwarded, (unsigned long long)amx_suppressed, AMX_MAX_LINES);
	}
	hot_peak = 0;
}
#endif
