#!/bin/sh
# Build btd (first Bluetooth step on the Xiaomi Mi 9T "davinci": WCN3990 over QUP0 SE3 UART, userland via /dev/pmem)
# into phone/bt/out/btd (signed ad hoc). The boot image has ~28 KB left: btd imports nothing (raw syscalls) and
# must stay in one __TEXT page; the CI fails above 22528 bytes or on any imported symbol.
set -e
cd "$(dirname "$0")"
mkdir -p out
../../work/userland/bin/ios-cc -Oz -Wall -Wextra -Wno-unused-parameter -ffreestanding -fno-stack-protector \
	-fno-unwind-tables -fno-asynchronous-unwind-tables -Wl,-dead_strip -o out/btd btd.c
strip -x out/btd 2>/dev/null || true
codesign -f -s - out/btd 2>/dev/null
ls -la out/btd
