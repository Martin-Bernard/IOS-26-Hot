#!/bin/sh
# rendu4: libhot_cc.dylib for iOS arm64 into phone/cc/out (signed ad hoc), inserted into SpringBoard by the kernel at exec
# (/private/var/local/inject.conf line "/usr/local/lib/libhot_cc.dylib SpringBoard").
set -e
cd "$(dirname "$0")"
ROOT=$(cd ../.. && pwd)
CC="$ROOT/work/userland/bin/ios-cc"
mkdir -p out

"$CC" -O2 -Wall -Wextra -Werror -Wno-unused-parameter -dynamiclib \
	-install_name /usr/local/lib/libhot_cc.dylib \
	-framework CoreFoundation -lobjc \
	-Wl,-dead_strip -o out/libhot_cc.dylib hot_cc.c
strip -x out/libhot_cc.dylib
codesign -f -s - out/libhot_cc.dylib 2>/dev/null
WEAK=$(nm -m out/libhot_cc.dylib | grep "weak external" | grep -v "dynamically looked up" || true)
if [ -n "$WEAK" ]; then
	echo "ERROR: unexpected weak external symbols in libhot_cc.dylib:" >&2
	echo "$WEAK" >&2
	exit 1
fi
ls -la out/libhot_cc.dylib
