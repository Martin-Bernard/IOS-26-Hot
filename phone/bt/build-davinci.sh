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
# btd 3: libbtshim.dylib, inserted by the kernel (kern.exec_inject, appended by btd) into bluetoothd and BlueTool:
# their kernel-control HCI socket becomes a connection to btd's /private/var/run/btd-hci.sock (see btshim.c).
# btshim 4 also serves the BD address as the IORegistry "local-mac-address" (IOKit + CoreFoundation interposed).
# btshim 10 (btd 10 inserts it into Preferences too) answers NanoRegistry there through the ObjC runtime (-lobjc).
SDK=$(xcrun --sdk iphoneos --show-sdk-path)
if [ -e "$SDK/System/Library/Frameworks/IOKit.framework" ]; then
	IOKIT="-framework IOKit"
else
	echo "no IOKit.framework in the SDK: IOKit symbols left to dynamic lookup"
	IOKIT=""
	for s in IOServiceNameMatching IOServiceGetMatchingService IORegistryEntrySearchCFProperty \
		IORegistryEntryCreateCFProperty IORegistryGetRootEntry IOObjectRelease; do IOKIT="$IOKIT -Wl,-U,_$s"; done
fi
../../work/userland/bin/ios-cc -O2 -Wall -Wextra -Wno-unused-parameter -dynamiclib \
	-install_name /private/var/local/lib/libbtshim.dylib -Wl,-dead_strip -o out/libbtshim.dylib btshim.c \
	-framework CoreFoundation -lobjc $IOKIT
strip -x out/libbtshim.dylib
codesign -f -s - out/libbtshim.dylib 2>/dev/null
ls -la out/libbtshim.dylib
