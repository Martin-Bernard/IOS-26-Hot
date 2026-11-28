/*
 * SPDX-License-Identifier: APSL-2.0
 *
 * /dev/hakios-audio & /tmp/hot-audio.shm: shared PCM, volume & state ABI
 * between bsd/dev/rmx1931_audio.c, phone/audio/audio_plugin.c
 * (HotAudio.driver), and phone/adsp/adspd.
 * Adapted from HackiOS userland/src/hakios.audio.h (https://github.com/oosexgang/hackios-xnu-kernel).
 */
#ifndef _HOT_AUDIO_H_
#define _HOT_AUDIO_H_

#include <stdint.h>
#include <sys/ioccom.h>

#define HAKIOS_AUDIO_DEVICE         "/dev/hakios-audio"

/* 16-bit signed little-endian samples, left then right, at 48 kHz. */
#define HAKIOS_AUDIO_RATE           48000
#define HAKIOS_AUDIO_CHANNELS       2
#define HAKIOS_AUDIO_FRAME          4       /* bytes */

struct hakios_audio_volume {
	uint32_t below;                /* eighths of a dB below max */
	uint32_t muted;
};
#define HAKIOS_AUDIO_SET_VOLUME     _IOW('r', 1, struct hakios_audio_volume)

/*
 * Lockless shared-memory ring buffer between HotAudio.driver (mediaserverd)
 * and userland SM8150 LPASS ADSP daemon (/var/local/bin/adspd).
 */
#define HOT_AUDIO_SHM_PATH        "/tmp/hot-audio.shm"
#define HOT_AUDIO_SHM_MAGIC       0x48544155u /* 'HTAU' */
#define HOT_AUDIO_SHM_VERSION     1u
#define HOT_AUDIO_RING_FRAMES     32768u      /* ~682 ms stereo S16_LE @ 48 kHz */
#define HOT_AUDIO_MIC_RING_FRAMES 8192u       /* ~170 ms 4-ch S16_LE @ 48 kHz */

struct hot_audio_shm {
	uint32_t magic;             /* HOT_AUDIO_SHM_MAGIC */
	uint32_t version;           /* HOT_AUDIO_SHM_VERSION */
	uint32_t write_frames;      /* monotonic stereo frames written by HAL */
	uint32_t read_frames;       /* monotonic stereo frames consumed by adspd */
	uint32_t volume_q16;        /* 0..65536 linear gain (0 when muted) */
	uint32_t speaker_running;   /* 1 while Speaker IO is active */
	uint32_t baseband_voice_io; /* 1 while Baseband Voice IO is active */
	uint32_t codec_mic_source;  /* active selector ('mc01'..'mc04') */
	uint32_t mic_write_frames;  /* monotonic 4-ch frames written by adspd */
	uint32_t reserved[7];       /* son5: HotAudio.driver telemetry, HOT_AUDIO_R_* below (0 with older plugins) */
	int16_t  pcm[HOT_AUDIO_RING_FRAMES * HAKIOS_AUDIO_CHANNELS];
	int16_t  mic_pcm[HOT_AUDIO_MIC_RING_FRAMES * 4];
};

/*
 * son5 (davinci): telemetry and haptic hand-off written by HotAudio.driver into reserved[] (struct layout and
 * size unchanged). adspd clears HOT_AUDIO_R_MAGIC when it maps the ring; the plugin rewrites it on every
 * Speaker / Actuator IO, so a set magic means "a son5 plugin did IO during this boot".
 */
#define HOT_AUDIO_STATS_MAGIC       0x48533505u /* 'HS5', 5 */
#define HOT_AUDIO_R_MAGIC           0  /* HOT_AUDIO_STATS_MAGIC */
#define HOT_AUDIO_R_SPK_CALLS       1  /* Speaker WriteMix calls (monotonic) */
#define HOT_AUDIO_R_SPK_FRAMES      2  /* low 16: frames of the last call, high 16: largest call */
#define HOT_AUDIO_R_SPK_GAPS        3  /* Speaker cycles whose mOutputTime.mSampleTime did not follow the previous one */
#define HOT_AUDIO_R_SPK_GAP_FRAMES  4  /* frames skipped (or repeated) by those discontinuities, saturating */
#define HOT_AUDIO_R_ACT_EVENTS      5  /* Actuator WriteMix calls with a non-zero peak (monotonic) */
#define HOT_AUDIO_R_ACT_STATE       6  /* low 16: last Actuator peak, bits 16-23: open() errno, bit 31: plugin writes
                                          /dev/hakios-haptic itself (else adspd forwards the events) */
#define HOT_AUDIO_ACT_FD_OK         0x80000000u

/*
 * son6 (davinci): more HotAudio.driver telemetry in the LAST 128 bytes of mic_pcm (struct layout and size unchanged).
 * The mic ring is not fed on davinci (no microphone path in adspd) and the plugin only reads mic_pcm when
 * mic_write_frames moves, so these words are never played or read as audio. adspd zeroes them when it maps the ring.
 * A microphone path must move them first.
 */
#define HOT_AUDIO_T_WORDS           32u
#define HOT_AUDIO_TELE(s)           ((uint32_t *)(void *)&(s)->mic_pcm[HOT_AUDIO_MIC_RING_FRAMES * 4u - HOT_AUDIO_T_WORDS * 2u])
#define HOT_AUDIO_T_MAGIC_V         0x48533606u /* 'HS6', 6 */
#define HOT_AUDIO_T_MAGIC           0  /* HOT_AUDIO_T_MAGIC_V once a son6 plugin did IO this boot */
#define HOT_AUDIO_T_WM_MAX_US       1  /* longest Speaker WriteMix inside the plugin (us): a page-fault stall shows here */
#define HOT_AUDIO_T_LEAD_MIN_US     2  /* int32: smallest mOutputTime.mHostTime - now at Speaker WriteMix (us, < 0 = late) */
#define HOT_AUDIO_T_LEAD_MAX_US     3  /* int32: largest lead */
#define HOT_AUDIO_T_CALL_GAP_MAX_US 4  /* longest host time between two Speaker WriteMix of one IO run (us) */
#define HOT_AUDIO_T_LATE_CYCLES     5  /* Speaker WriteMix with lead < 0 */
#define HOT_AUDIO_T_GAP_LEAD_US     6  /* int32: lead at the last mSampleTime discontinuity */
#define HOT_AUDIO_T_GAP_CALL_US     7  /* host time since the previous WriteMix at the last discontinuity (us) */
#define HOT_AUDIO_T_HAL_LEAD_FR     8  /* low 16: mOutputTime - mCurrentTime sample lead of the last cycle, high 16: nominal IO size */
#define HOT_AUDIO_T_SHM_LOCK        9  /* 1: mlock of the ring ok; else 0x100 | errno */
#define HOT_AUDIO_T_START_SPK       10 /* StartIO calls per device (monotonic) */
#define HOT_AUDIO_T_START_HAW       11
#define HOT_AUDIO_T_START_ACT       12
#define HOT_AUDIO_T_START_COD       13
#define HOT_AUDIO_T_START_BBV       14
#define HOT_AUDIO_T_ACT_CALLS       15 /* Actuator WriteMix calls, silent ones included */
#define HOT_AUDIO_T_ACT_IV_READS    16 /* Actuator IV (sense) ReadInput calls */
#define HOT_AUDIO_T_ACT_CLIENTS     17 /* AddDeviceClient on Actuator */
#define HOT_AUDIO_T_SPK_CLIENTS     18 /* AddDeviceClient on Speaker */
#define HOT_AUDIO_T_ZTS_MAX_GAP_US  19 /* longest host time between two Speaker GetZeroTimeStamp calls while running (us) */
#define HOT_AUDIO_T_ACT_PROPS       20 /* property reads on the Actuator device or its streams */
#define HOT_AUDIO_T_LAST_CLIENT     21 /* pid of the last AddDeviceClient (any device) */

#endif /* _HOT_AUDIO_H_ */
