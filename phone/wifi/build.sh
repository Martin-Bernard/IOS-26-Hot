#!/bin/sh
# Build wland for iOS 16 arm64 into phone/wifi/out (signed ad hoc).
set -e
cd "$(dirname "$0")"
mkdir -p out
../../work/userland/bin/ios-cc -O2 -Wall -Wextra -Wno-unused-parameter -o out/wland wland.c smem.c pmem.c glink.c link.c qrtr_mux.c qmi.c rmtfs.c pdmapper.c servreg.c tftp.c scm.c wlfw.c radio.c ipnet.c bridge.c autojoin.c gnss.c heure.c -framework CoreFoundation -framework Security
codesign -f -s - --entitlements wland-ents.plist out/wland
ls -la out/wland
