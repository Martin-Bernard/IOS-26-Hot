/*
 * Board selection for wland. Default build: Realme X2 Pro RMX1931 (SM8150), values unchanged.
 * -DWLAND_BOARD_DAVINCI (build-davinci.sh): Xiaomi Mi 9T "davinci" (SM7150, WCN3990 on the modem),
 * values from the stock ROM's device tree (davinci-miui.dts) and the V12.1.4.0 firmware.
 *
 * The SoC id (SMEM item 137, socinfo; qcom,msm-id of the DTB) guards against running one board's
 * binary on the other one: SM8150 = 339, SM7150 davinci = 365 (davinci-miui.dts: qcom,msm-id <0x16d>).
 * WLAND_ANY_SOC=1 in the environment skips the guard (manual tests only).
 */
#ifndef BOARD_H
#define BOARD_H

#define SOCID_SM8150		339u
#define SOCID_SM7150		365u

#ifdef WLAND_BOARD_DAVINCI
#define BOARD_NAME		"davinci (Xiaomi Mi 9T, SM7150)"
#define BOARD_SOCID_OK(id)	((id) == SOCID_SM7150)
/*
 * Low RAM that XNU does not manage on davinci (DRAM <0x80000000 2 GiB> + <0x1_00000000 ...>; XNU only takes
 * the high bank), kept to the 16 MiB at 0xE0000000 that the RMX1931 radio pool already used (the GPU v2
 * pool plan starts at 0xE1000000: never go past it):
 *   0xE0000000..0xE0C00000  radio pool (copy engines, HTT, WMI host memory: ~5.5 MiB used at most)
 *   0xE0C00000..0xE0F02000  rmtfs: 4 KiB guard + 3 MiB (2 MiB EFS + 1 MiB OEM) + 4 KiB guard
 *   0xE0F02000..0xE1000000  PAS metadata of modem.mdt (~9 KiB)
 * Android puts the rmtfs buffer (msm_sharedmem) and the PAS metadata (scm DMA) below 4 GiB; pm_alloc
 * memory is XNU's, above 4 GiB on davinci. WLAND_RMTFS_XNU=1 / WLAND_META_XNU=1 fall back to pm_alloc.
 */
#define BOARD_LOWRAM_PA		0xE0000000ull
#define BOARD_LOWRAM_END	0xE1000000ull
#define BOARD_POOL_SIZE		0x00C00000ull
#define BOARD_RMTFS_PA		0xE0C00000ull
#define BOARD_META_PA		0xE0F02000ull
#define BOARD_META_MAX		(BOARD_LOWRAM_END - BOARD_META_PA)
#else
#define BOARD_NAME		"RMX1931 (Realme X2 Pro, SM8150)"
#define BOARD_SOCID_OK(id)	((id) != SOCID_SM7150)
#endif

#endif
