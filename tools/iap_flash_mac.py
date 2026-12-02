"""Flash an OpenScope HW4 release via the stock macOS IAP disk, not the in-app drive."""
import argparse
import os
import plistlib
import re
import struct
import subprocess
import sys
from pathlib import Path


BLOCK = 2048
ROOT = 8 * BLOCK
DATA = 17 * BLOCK  # Stock write handler, not a general purpose FAT writer.
APP_BASE = 0x08007000
MAX_IMAGE = 0x79000
DISKUTIL = "/usr/sbin/diskutil"


def load_image(path):
    with path.open("rb") as src:
        image = src.read(MAX_IMAGE + 1)
    if not 8192 <= len(image) <= MAX_IMAGE:
        raise ValueError("not an HW4 application image (size)")
    sp, reset = struct.unpack_from("<II", image)
    # OpenScope links Reset_Handler immediately after the vectors. The first
    # 4 KiB of the HW4 slot do not overlap the legacy slot at 0x08008000.
    if not (0x20000000 < sp <= 0x20036078 and sp % 8 == 0 and reset & 1
            and APP_BASE + 512 <= (reset & ~1) < APP_BASE + 0x1000):
        raise ValueError("not an OpenScope HW4 image (stack or reset vector); refusing to flash")
    handlers = struct.unpack_from("<127I", image, 4)
    if any(pc and not (pc & 1 and APP_BASE + 512 <= (pc & ~1) < APP_BASE + len(image))
           for pc in handlers):
        raise ValueError("exception vector outside the HW4 image")
    return image


def is_candidate(info, name):
    # Size is the whole disk; TotalSize is the mounted FAT volume (1024000 B).
    return (info.get("DeviceIdentifier") == name and info.get("WholeDisk") is True
            and info.get("Internal") is False and info.get("BusProtocol") == "USB"
            and info.get("Size") == 512 * BLOCK and info.get("DeviceBlockSize") == BLOCK
            and re.search(r"\bMsc iap(?: Media)?$", info.get("MediaName", ""), re.I) is not None)


def diskutil_plist(*args):
    return plistlib.loads(subprocess.check_output([DISKUTIL, *args]))


def find_disk():
    disks = diskutil_plist("list", "-plist", "external", "physical")
    candidates = []
    for item in disks["AllDisksAndPartitions"]:
        name = item["DeviceIdentifier"]
        if re.fullmatch(r"disk[0-9]+", name) and is_candidate(diskutil_plist("info", "-plist", name), name):
            candidates.append(name)
    if len(candidates) != 1:
        raise ValueError(f"expected exactly one HW4 IAP disk, found {len(candidates)}")
    return candidates[0]


def read_block(disk, offset):
    disk.seek(offset)
    data = disk.read(BLOCK)
    if len(data) != BLOCK:
        raise ValueError("short read while identifying the IAP disk")
    return data


def verify_volume(disk):
    boot = read_block(disk, 0)
    # Geometry and root entries returned by the HW4 bootloader in issue #10.
    if (boot[510:512] != b"\x55\xaa" or boot[54:62] != b"FAT16   " or
            struct.unpack_from("<HBHBHHBH", boot, 11) != (BLOCK, 4, 6, 2, 512, 512, 0xF8, 1)):
        raise ValueError("boot sector is not the expected HW4 IAP layout")
    root = read_block(disk, ROOT)
    entries = {(root[i:i+11].upper(), root[i+11]) for i in (0, 32)}
    if entries != {(b"FNIRSI IAP ", 0x08), (b"READY   TXT", 0x20)}:
        raise ValueError("IAP volume label or Ready.TXT missing; re-enter the bootloader")
    return root


def flash(disk, image):
    # Re-identify using the very same open descriptor we write to.
    root = bytearray(verify_volume(disk)[:64]) + bytearray(BLOCK - 64)
    root[64:76] = b"F2C23T  BIN\x20"
    struct.pack_into("<HI", root, 64 + 26, 2, len(image))
    disk.seek(ROOT)
    if disk.write(root) != BLOCK:
        raise OSError("short write to the IAP root directory")
    disk.seek(DATA)
    for i in range(0, len(image), BLOCK):
        if disk.write(image[i:i+BLOCK].ljust(BLOCK, b"\xff")) != BLOCK:
            raise OSError("short write to the IAP data area")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check-image", action="store_true", help="check the file only; never access a disk")
    mode.add_argument("--hw4", action="store_true", help="confirm the device is HW4 (stock 2.1.0) and flash")
    parser.add_argument("image", type=Path)
    args = parser.parse_args()
    image = load_image(args.image)
    if args.check_image:
        print("OpenScope HW4 image OK")
        return
    if sys.platform != "darwin" or os.geteuid() != 0:
        raise ValueError("flashing requires macOS and sudo")
    name = find_disk()
    raw = Path("/dev/r" + name)
    with raw.open("rb", buffering=0) as disk:
        verify_volume(disk)
    subprocess.run([DISKUTIL, "unmountDisk", name], check=True)
    with raw.open("r+b", buffering=0) as disk:
        flash(disk, image)
    print("Image sent. Wait for Success on the device before restarting it.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as err:
        sys.exit(str(err))
