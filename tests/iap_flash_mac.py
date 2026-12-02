import io
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import iap_flash_mac as iap


def iap_disk():
    disk = bytearray(512 * 2048)
    struct.pack_into("<HBHBHHBH", disk, 11, 2048, 4, 6, 2, 512, 512, 0xF8, 1)
    disk[54:62] = b"FAT16   "
    disk[510:512] = b"\x55\xaa"
    disk[0x4000:0x400c] = b"Ready   TXT\x20"
    disk[0x4020:0x402c] = b"FNIRSI IAP \x08"
    return disk


class FlashTests(unittest.TestCase):
    def test_image_by_contents_not_name(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "renamed.bin"
            data = bytearray(8192)
            for vector, ok in ((0x08007201, True), (0x08008201, False),
                               (0x08000101, False), (0x08007200, False)):
                struct.pack_into("<II", data, 0, 0x20036078, vector)
                path.write_bytes(data)
                if ok:
                    self.assertEqual(iap.load_image(path), data)
                else:
                    with self.assertRaises(ValueError):
                        iap.load_image(path)
            struct.pack_into("<II", data, 4, 0x08007201, 0x0800f001)
            path.write_bytes(data)
            with self.assertRaisesRegex(ValueError, "exception vector"):
                iap.load_image(path)

    def test_reject_unknown_volume_without_writing(self):
        for offset in (11, 13, 14, 16, 17, 19, 21, 22, 54, 510,
                       0x4000, 0x400b, 0x4020, 0x402b):
            data = iap_disk()
            data[offset] ^= 1
            target = io.BytesIO(data)
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                iap.flash(target, b"firmware")
            self.assertEqual(target.getvalue(), data)

    def test_writes_directory_then_aligned_image_only(self):
        class LoggedDisk(io.BytesIO):
            def write(self, data):
                writes.append((self.tell(), len(data)))
                return super().write(data)
        writes = []
        before = iap_disk()
        disk = LoggedDisk(before)
        fw = b"X" * 2049
        iap.flash(disk, fw)
        self.assertEqual(writes, [(0x4000, 2048), (0x8800, 2048), (0x9000, 2048)])
        after = disk.getvalue()
        self.assertEqual(after[:0x4040], before[:0x4040])
        self.assertEqual(after[0x4040:0x404c], b"F2C23T  BIN\x20")
        self.assertEqual(struct.unpack_from("<HI", after, 0x4040+26), (2, len(fw)))
        self.assertEqual(after[0x8800:0x9800], fw.ljust(4096, b"\xff"))

    def test_selection_requires_exactly_one_physical_candidate(self):
        def plist(cmd, *args):
            if cmd == "list":
                self.assertEqual(args, ("-plist", "external", "physical"))
                return {"AllDisksAndPartitions": [{"DeviceIdentifier": n} for n in devices]}
            return dict(devices[args[-1]], DeviceIdentifier=args[-1])

        info = dict(Whole=True, Internal=False, BusProtocol="USB", MediaName="Artery Msc iap Media",
                    TotalSize=1048576, DeviceBlockSize=2048)
        with patch.object(iap, "diskutil_plist", plist):
            devices = {"disk2": info}
            self.assertEqual(iap.find_disk(), "disk2")
            for key, value in dict(Whole=False, Internal=True, BusProtocol="SATA", MediaName="Flash",
                                   TotalSize=8388608, DeviceBlockSize=512).items():
                devices = {"disk2": dict(info, **{key: value})}
                with self.subTest(key=key), self.assertRaises(ValueError):
                    iap.find_disk()
            devices = {"disk2": info, "disk3": info}
            with self.assertRaises(ValueError):
                iap.find_disk()


if __name__ == "__main__":
    unittest.main()
