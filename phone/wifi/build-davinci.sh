#!/bin/sh
# Build wland for the Xiaomi Mi 9T "davinci" (SM7150) into phone/wifi/out/wland-davinci (signed ad hoc).
# Same sources and flags as build.sh, plus -DWLAND_BOARD_DAVINCI (board.h: davinci carve-outs, rails, SMMU
# stream, BDF naming). Never install the RMX1931 build (out/wland) on davinci.
set -e
cd "$(dirname "$0")"
mkdir -p out
../../work/userland/bin/ios-cc -O2 -Wall -Wextra -Wno-unused-parameter -DWLAND_BOARD_DAVINCI -o out/wland-davinci wland.c smem.c pmem.c glink.c link.c qrtr_mux.c qmi.c rmtfs.c pdmapper.c servreg.c tftp.c scm.c wlfw.c radio.c ipnet.c bridge.c autojoin.c gnss.c heure.c -framework CoreFoundation -framework Security
# v10w: entitlements for the keychain reader (`wland kc`, autojoin.c): keychain-access-groups apple, com.apple.wifi(d)
# (no "*": iOS 26 securityd rejects the wildcard for binaries Apple has not allowlisted, upstream HANDOFF.md:19)
codesign -f -s - --entitlements wland-ents.plist out/wland-davinci
ls -la out/wland-davinci
