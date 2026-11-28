#!/bin/sh
# Build gnss-ios (davinci gps2: wland's GNSS fixes -> locationd's com.apple.locationd.simulation) into
# phone/gnss-ios/out/gnss-ios, signed ad hoc with gnss-ios-ents.plist (com.apple.locationd.simulation = true).
# Shipped in the cust partition (/private/var/local/bin/gnss-ios), started by wland: no launchd job, no new boot image.
set -e
cd "$(dirname "$0")"
mkdir -p out
../../work/userland/bin/ios-cc -O2 -fobjc-arc -Wall -Wextra -Wno-unused-parameter -o out/gnss-ios gnss-ios.m \
	-framework Foundation -framework CoreLocation
codesign -f -s - --entitlements gnss-ios-ents.plist out/gnss-ios
ls -la out/gnss-ios
