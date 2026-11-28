#!/bin/sh
# Build btd (first Bluetooth step on the Xiaomi Mi 9T "davinci": WCN3990 over QUP0 SE3 UART, userland via /dev/pmem)
# into phone/bt/out/btd (ad hoc signature). The boot image has ~28 KB left: btd imports nothing (raw syscalls) and
# must stay small; the CI fails above 22528 bytes or on any imported symbol.
# Several link variants are tried (ld default / ld_classic, codesign / linker signature, signature blob trimmed to its
# real length); the smallest one whose signature verifies is kept, the others are printed for the record.
set -e
cd "$(dirname "$0")"
mkdir -p out out/v
CFLAGS="-Oz -Wall -Wextra -Wno-unused-parameter -ffreestanding -fno-stack-protector -fno-unwind-tables -fno-asynchronous-unwind-tables"
cc() { ../../work/userland/bin/ios-cc $CFLAGS "$@" btd.c; }
trim() { python3 - "$1" <<'EOF'
import struct, sys
p = sys.argv[1]; b = bytearray(open(p, 'rb').read())
ncmds, = struct.unpack_from('<I', b, 16); off = 32; le = cs = None
for _ in range(ncmds):
    cmd, sz = struct.unpack_from('<II', b, off)
    if cmd == 0x19 and b[off + 8:off + 24].rstrip(b'\0') == b'__LINKEDIT': le = off
    if cmd == 0x1d: cs = off
    off += sz
doff, dsz = struct.unpack_from('<II', b, cs + 8)
real, = struct.unpack_from('>I', b, doff + 4)          # SuperBlob length (big endian)
new = (real + 15) // 16 * 16
assert new <= dsz and not any(b[doff + real:doff + dsz])
struct.pack_into('<I', b, cs + 12, new)
lfo, lfs = struct.unpack_from('<QQ', b, le + 40)     # fileoff, filesize of __LINKEDIT
assert lfo + lfs == doff + dsz == len(b)
struct.pack_into('<Q', b, le + 48, doff + new - lfo)
open(p, 'wb').write(bytes(b[:doff + new]))
print(f'{p}: signature {dsz} -> {new} o (SuperBlob {real} o), file {len(b)} -> {doff + new} o')
EOF
}
cc -o out/v/a-ld                           ; cp out/v/a-ld out/v/b-ld-cs ; codesign -f -s - out/v/b-ld-cs
# smaller codesign reservation, if this codesign knows the option
cp out/v/a-ld out/v/e-ld-ss-cs; codesign -f -s - --signature-size 1024 out/v/e-ld-ss-cs 2>&1 || rm -f out/v/e-ld-ss-cs
# __TEXT layout probes: header padding, older deployment target, trivial program
cc -Wl,-headerpad,0x40 -o out/v/f-hp; cp out/v/f-hp out/v/g-hp-cs; codesign -f -s - out/v/g-hp-cs
CL="$(xcrun -f clang) -arch arm64 -isysroot $(xcrun --sdk iphoneos --show-sdk-path)"
$CL -miphoneos-version-min=12.0 $CFLAGS -o out/v/h-ios12 btd.c 2>&1 && { cp out/v/h-ios12 out/v/i-ios12-cs; codesign -f -s - out/v/i-ios12-cs; } || true
printf 'int main(void){return 0;}\n' > out/t.c; $CL -miphoneos-version-min=16.0 -Oz -o out/v/z-trivial out/t.c
cc -Wl,-ld_classic -o out/v/c-classic 2>/dev/null || true
[ -f out/v/c-classic ] && { cp out/v/c-classic out/v/d-classic-cs; codesign -f -s - out/v/d-classic-cs; }
for v in b-ld-cs d-classic-cs g-hp-cs i-ios12-cs; do [ -f out/v/$v ] && { cp out/v/$v out/v/$v-trim; trim out/v/$v-trim; }; done
best=
for f in out/v/*; do
  sz=$(stat -f %z "$f"); ok=no; codesign -v "$f" 2>/dev/null && ok=yes
  tx=$(otool -l "$f" | awk '/segname __TEXT/{getline; getline; print $2; exit}')
  echo "variant $(basename $f): $sz o, __TEXT vmsize $tx, signature valid $ok"
  otool -l "$f" | grep -E -A4 'sectname __(text|cstring|const)' | grep -E 'sectname|addr|size' | tr '\n' ' '; echo
  case $f in *-cs|*-cs-trim) ;; *) continue;; esac   # keep a codesign signature (as wland), never the linker one
  if [ $ok = yes ] && { [ -z "$best" ] || [ $sz -lt $(stat -f %z $best) ]; }; then best=$f; fi
done
echo "kept: $best"
cp "$best" out/btd
ls -la out/btd
