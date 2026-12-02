#!/bin/bash
# Flash an application image through the stock FNIRSI "FNIRSI IAP" bootloader
# drive on macOS.
#
# The bootloader only programs data that arrives after a *.BIN entry exists in
# the root directory. macOS writes a file's data before its directory entry
# (and creates .fseventsd on mount), so a normal Finder/cp copy is silently
# ignored and the screen stays at "BootLoader 0%". This writes the raw sectors
# in the order the bootloader expects: root dir entry first, then the data.
#
# Put the device in bootloader mode (MENU + power, connect USB), then:
#   sudo tools/iap_flash_mac.sh dist/F2C23T-<version>-HW4.0-08007000.bin
#
# Tested on HW4.0 only.
set -euo pipefail
[ $# -eq 1 ] && [ -f "$1" ] || { echo "usage: sudo $0 <firmware.bin>"; exit 1; }
[ "$(id -u)" -eq 0 ] || { echo "must run as root: sudo $0 $1"; exit 1; }
FW="$1"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

python3 - "$FW" "$TMP" <<'EOF'
import struct, sys
fw = open(sys.argv[1], 'rb').read()
out = sys.argv[2]
# Same checks the in-app updater applies (src/fw_update.c vector_valid and
# FW_MIN_SIZE/FW_MAX_SIZE): rejects bootloader backups (boot_hw4.bin,
# boot_old.bin), whose reset vector points below the application slot.
if not 8192 <= len(fw) <= 0x79000:
    sys.exit(f"{sys.argv[1]}: size {len(fw)} is outside 8192..{0x79000}, not an app image")
sp, pc = struct.unpack('<II', fw[:8])
if not (0x20000000 <= sp <= 0x20036078 and pc & 1 and 0x08007000 <= pc & ~1 < 0x08080000):
    sys.exit(f"{sys.argv[1]}: vectors sp={sp:#010x} pc={pc:#010x} don't look like an app image")
def ent(name, attr, clus=0, size=0):
    e = bytearray(32); e[:11] = name; e[11] = attr
    struct.pack_into('<H', e, 26, clus); struct.pack_into('<I', e, 28, size)
    return e
root = bytearray(2048)
root[0:32]  = ent(b'FNIRSI IAP ', 0x08)
root[32:64] = ent(b'READY   TXT', 0x20)
root[64:96] = ent(b'F2C23T  BIN', 0x20, 2, len(fw))
open(out + '/root.bin', 'wb').write(root)
open(out + '/fw.bin', 'wb').write(fw + b'\xff' * (-len(fw) % 2048))
EOF

DISK=""
for d in $(diskutil list external physical | awk '/^\/dev\/disk/{print $1}'); do
  info=$(diskutil info "$d")
  if grep -q "Media Name:.*Msc iap" <<<"$info" && grep -q "(1048576 Bytes)" <<<"$info" \
     && grep -q "Device Block Size:.*2048 Bytes" <<<"$info"; then
    [ -z "$DISK" ] || { echo "more than one bootloader disk ($DISK, $d), not writing anything"; exit 1; }
    DISK="$d"
  fi
done
[ -n "$DISK" ] || { echo "bootloader disk not found, not writing anything"; exit 1; }
RAW="${DISK/disk/rdisk}"

diskutil unmountDisk "$DISK"
dd if="$TMP/root.bin" of="$RAW" bs=2048 seek=8  conv=notrunc   # root dir @ 0x4000
dd if="$TMP/fw.bin"   of="$RAW" bs=2048 seek=17 conv=notrunc   # data @ 0x8800
sync
echo "done, check the screen"
