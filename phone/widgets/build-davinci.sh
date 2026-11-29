#!/bin/sh
# widgets3/widgets4: libhot_widgets.dylib for iOS arm64 into phone/widgets/out (signed ad hoc), inserted into lsd and installd
# by the kernel (/private/var/local/inject.conf line "/usr/local/lib/libhot_widgets.dylib installd lsd").
set -e
cd "$(dirname "$0")"
ROOT=$(cd ../.. && pwd)
CC="$ROOT/work/userland/bin/ios-cc"
mkdir -p out

"$CC" -O2 -Wall -Wextra -Werror -Wno-unused-parameter -dynamiclib \
	-install_name /usr/local/lib/libhot_widgets.dylib \
	-framework CoreFoundation -lobjc \
	-Wl,-dead_strip -o out/libhot_widgets.dylib w3caps.c
strip -x out/libhot_widgets.dylib
codesign -f -s - out/libhot_widgets.dylib 2>/dev/null
ls -la out/libhot_widgets.dylib
