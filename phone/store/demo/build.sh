#!/bin/sh
# Build the open-source demo app Bonjour.app (UIKit, arm64, unencrypted) and pack it as
# phone/store/demo/out/Bonjour.ipa (Payload/Bonjour.app), for HotStore / hotstored on davinci.
set -e
cd "$(dirname "$0")"
ROOT=$(cd ../../.. && pwd)
CC="$ROOT/work/userland/bin/ios-cc"

rm -rf out
mkdir -p out/Payload/Bonjour.app

"$CC" -O2 -Wall -Wextra -Wno-unused-parameter -fobjc-arc \
	-framework UIKit -framework Foundation -framework CoreGraphics \
	-o out/Payload/Bonjour.app/Bonjour Bonjour.m
strip -x out/Payload/Bonjour.app/Bonjour
cp Info.plist out/Payload/Bonjour.app/Info.plist
plutil -lint out/Payload/Bonjour.app/Info.plist

# Icon: white "B" speech bubble on green, pure Python stdlib PNG writer.
python3 - <<'PY'
import math, struct, zlib

def png(path, size):
    rows = []
    for y in range(size):
        row = bytearray([0])
        for x in range(size):
            nx = (x - (size - 1) / 2.0) / (size / 2.0)
            ny = (y - (size - 1) / 2.0) / (size / 2.0)
            t = (x + y) / (2.0 * (size - 1))
            r, g, b = int(14 + 20 * t), int(140 - 40 * t), int(90 - 20 * t)
            a = 0.0
            # bubble: ellipse + tail
            if (nx / 0.62) ** 2 + ((ny + 0.06) / 0.48) ** 2 < 1.0:
                a = 1.0
            if -0.30 < nx < -0.05 and 0.30 < ny < 0.62 and ny - 0.30 < (nx + 0.30) * 1.2:
                a = 1.0
            # letter B cut out of the bubble (two bowls + stem)
            inb = False
            if -0.26 < nx < -0.14 and -0.34 < ny < 0.22:
                inb = True
            for cy, rr in ((-0.18, 0.16), (0.07, 0.17)):
                d = math.hypot(max(nx + 0.02, 0.0) * 1.0, ny - cy)
                if nx > -0.20 and abs(d - rr) < 0.055:
                    inb = True
            if -0.20 < nx < 0.0 and (abs(ny + 0.34) < 0.055 or abs(ny + 0.03) < 0.05 or abs(ny - 0.22) < 0.055):
                inb = True
            if a > 0 and inb:
                a = 0.0
            r = int(r + (255 - r) * a); g = int(g + (255 - g) * a); b = int(b + (255 - b) * a)
            row += bytes((r, g, b))
        rows.append(bytes(row))
    raw = b"".join(rows)
    def chunk(t, d):
        c = struct.pack(">I", len(d)) + t + d
        return c + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)
    data = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 2, 0, 0, 0))
    data += chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b"")
    open(path, "wb").write(data)

png("out/Payload/Bonjour.app/AppIcon60x60@2x.png", 120)
png("out/Payload/Bonjour.app/AppIcon60x60@3x.png", 180)
PY

codesign -f -s - out/Payload/Bonjour.app
(cd out && rm -f Bonjour.ipa && zip -qrX Bonjour.ipa Payload)
otool -l out/Payload/Bonjour.app/Bonjour | grep -A4 LC_ENCRYPTION_INFO || echo "no LC_ENCRYPTION_INFO (unencrypted)"
ls -la out out/Payload/Bonjour.app
