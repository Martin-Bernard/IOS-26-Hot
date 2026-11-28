#!/bin/sh
# Build adspd for the Xiaomi Mi 9T "davinci" (SM7150) into phone/adsp/out/adspd-davinci (ad hoc signed).
# Same sources and flags as build.sh plus -DADSPD_BOARD_DAVINCI (adspd.h: davinci ADSP carve-out, APCS bits,
# firmware in /var/local/fw/adsp, PAS metadata in low RAM; step 1 only: ADSP boot + GLINK APR + Q6Core).
# Never install the RMX1931 build (out/adspd) on davinci. Runs only with the boot-arg davinciadsp=1.
set -e
cd "$(dirname "$0")"
mkdir -p out
../../work/userland/bin/ios-cc -O2 -Wall -Wextra -Wno-four-char-constants -Wno-unused-parameter -DADSPD_BOARD_DAVINCI \
	-Wl,-dead_strip -o out/adspd-davinci adspd.c adsp_hw.c max98927.c adsp_glink.c adsp_q6.c
strip -x out/adspd-davinci
codesign -f -s - --entitlements adspd-ents.plist out/adspd-davinci
ls -la out/adspd-davinci
