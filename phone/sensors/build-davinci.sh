#!/bin/sh
# Build sensord for the Xiaomi Mi 9T "davinci" (SM7150) into phone/sensors/out/sensord (ad hoc signed).
# sensord reads accelerometer / gyroscope / ambient light / proximity from the ADSP sensors PD (QMI SNS client svc 0x190,
# through adspd's QRTR relay /var/run/hot-qrtr-adsp.sock) and publishes them to iOS as built-in HID services
# (HIDVirtualEventService 0xff00/3 accel, /9 gyro, /4 light, /8 proximity). Started by adspd (adsp_relay.c).
set -e
cd "$(dirname "$0")"
mkdir -p out
../../work/userland/bin/ios-cc -O2 -Wall -Wextra -Wno-unused-parameter -fobjc-arc -framework Foundation \
	-Wl,-dead_strip -o out/sensord sensord.m
strip -x out/sensord
codesign -f -s - --entitlements sensord-ents.plist out/sensord
ls -la out/sensord
