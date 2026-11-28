#!/bin/bash
# Bench of the 0194 hot-growfs path on a real Apple HFS (macOS runner, sudo): a journaled HFSX volume with 4 KiB
# blocks at the START of a larger device (the davinci layout: iOSRoot at the start of userdata), grown online by
# fsctl(HFSIOC_RESIZE_VOLUME) = what the kernel's hot-growfs does with VNOP_IOCTL. Checks: refusal past the device
# (ENOSPC = the guard 0194 relies on, DKIOCGETBLOCKCOUNT), growth to the device rounded down to a block, idempotence,
# data intact, fsck_hfs clean, primary and alternate volume headers right. Last line BENCH_HOT_GROWFS_OK.
set -euo pipefail
SRC=$(cd "$(dirname "$0")/.." && pwd)/phone/tools/hot-growfs.c
W=${RUNNER_TEMP:-/tmp}/hgf; rm -rf "$W"; mkdir -p "$W"; cd "$W"
export HOT_GROWFS_NOCONSOLE=1
cc -O2 -Wall -Wextra -o hot-growfs "$SRC"
VOL0=$((256 * 1024 * 1024))          # volume at creation (phone: 30 064 771 072)
DEVB=999997440                       # device = "iOS window" = 244 140 blocks of 4096 (phone: 64 000 000 000 = 15 625 000)
python3 -c "f=open('v.img','wb'); f.truncate($VOL0)"
DEV=$(hdiutil attach -nomount -imagekey diskimage-class=CRawDiskImage v.img | awk 'NR==1{print $1}')
sudo newfs_hfs -s -J -b 4096 -v iOSRoot "$DEV"
hdiutil detach "$DEV"
python3 -c "f=open('v.img','r+b'); f.truncate($DEVB)"
DEV=$(hdiutil attach -imagekey diskimage-class=CRawDiskImage v.img | awk 'NR==1{print $1}')
MP=$(mount | awk -v d="$DEV" '$1 == d {print $3}')
[ -n "$MP" ] || { mount; echo "ECHEC: volume not mounted"; exit 1; }
mount | grep "$DEV"
sudo dd if=/dev/urandom of="$MP/data.bin" bs=1048576 count=64 2>/dev/null
S0=$(sudo shasum -a 256 "$MP/data.bin" | cut -d' ' -f1)
df -k "$MP"
echo "== 1. past the device, no clamp: HFS must refuse (ENOSPC)"
set +e; sudo HOT_GROWFS_NOCLAMP=1 HOT_GROWFS_NOCONSOLE=1 ./hot-growfs 2000000000 "$MP"; r=$?; set -e
[ "$r" = 1 ] || { echo "ECHEC: resize past the device not refused (exit $r)"; exit 1; }
echo "== 2. grow to the device (rounded down to 4096)"
sudo HOT_GROWFS_NOCONSOLE=1 ./hot-growfs 64000000000 "$MP" | tee grow.txt
grep -q 'done in' grow.txt || { echo "ECHEC: no growth"; exit 1; }
WANT=$(( DEVB / 4096 * 4096 ))
GOT=$(python3 -c "import os; s=os.statvfs('$MP'); print(s.f_blocks*s.f_frsize)")
echo "volume $GOT bytes, expected $WANT"
[ "$GOT" = "$WANT" ] || { echo "ECHEC: size $GOT != $WANT"; exit 1; }
echo "== 3. idempotent"
sudo HOT_GROWFS_NOCONSOLE=1 ./hot-growfs 64000000000 "$MP" | tee again.txt
grep -q 'already grown' again.txt || { echo "ECHEC: second run not a no-op"; exit 1; }
sudo dd if=/dev/urandom of="$MP/after.bin" bs=1048576 count=600 2>/dev/null   # uses the added space
sync
[ "$(sudo shasum -a 256 "$MP/data.bin" | cut -d' ' -f1)" = "$S0" ] || { echo "ECHEC: data changed"; exit 1; }
df -k "$MP"
hdiutil detach "$DEV"
DEV=$(hdiutil attach -nomount -imagekey diskimage-class=CRawDiskImage v.img | awk 'NR==1{print $1}')
sudo fsck_hfs -fn "$DEV" | tee fsck.txt
grep -q "appears to be OK" fsck.txt || { echo "ECHEC: fsck_hfs"; exit 1; }
hdiutil detach "$DEV"
python3 - "$DEVB" "$WANT" <<'EOF'
import struct, sys
devb, want = int(sys.argv[1]), int(sys.argv[2])
d = open('v.img', 'rb').read()
assert len(d) == devb, len(d)
def vh(o):
    sig, ver, attr = struct.unpack_from('>2sHI', d, o)
    bs, tot, free = struct.unpack_from('>III', d, o + 40)
    return sig, bs, tot, free
p = vh(1024); a = vh(want - 1024)
print('primary', p, 'alternate', a)
assert p[0] == b'HX' and p[1] == 4096 and p[2] * 4096 == want, p
assert a[0] == b'HX' and a[2] == p[2], a
assert want == devb
EOF
echo BENCH_HOT_GROWFS_OK
