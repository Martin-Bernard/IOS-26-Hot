#!/bin/sh
# Build btd (first Bluetooth step on the Xiaomi Mi 9T "davinci": WCN3990 over the QUP0 SE3 UART, userland via
# /dev/pmem, like wland) into phone/bt/out/btd, signed ad hoc like wland. btd imports nothing from libSystem (raw
# syscalls): the CI checks it. Note: even a trivial iOS arm64 executable is >= 32 KB (__TEXT starts on its 2nd page
# with this toolchain), too big for the ~28 KB left in the boot image: btd is delivered in the cust partition.
set -e
cd "$(dirname "$0")"
mkdir -p out
../../work/userland/bin/ios-cc -Oz -Wall -Wextra -Wno-unused-parameter -ffreestanding -fno-stack-protector \
	-fno-unwind-tables -fno-asynchronous-unwind-tables -o out/btd btd.c
codesign -f -s - out/btd 2>/dev/null
ls -la out/btd
