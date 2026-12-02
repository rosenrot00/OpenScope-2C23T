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
FW="$1"
TMP="$(mktemp -d)"

python3 - "$FW" "$TMP" <<'EOF'
import struct, sys
fw = open(sys.argv[1], 'rb').read()
out = sys.argv[2]
assert struct.unpack('<I', fw[:4])[0] >> 28 == 2 and fw[7] == 0x08, "doesn't look like an app image"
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
