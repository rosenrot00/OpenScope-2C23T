"""Regression tests for the stock calibration backup guard (no hardware needed)."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

CHECK = Path(__file__).resolve().parents[1] / "tools" / "check_layout.py"
RESERVED = 0x080FE800


def check(app, size, stage, image="--layout-only"):
    return subprocess.run([sys.executable, CHECK, image, hex(app), hex(size), hex(stage)],
                          capture_output=True, text=True)


class CalibrationGuard(unittest.TestCase):
    def test_current_layouts_are_quiet(self):
        for args in ((0x08008000, 0x38000, 0x08040000),
                     (0x08007000, 0x79000, 0x08080000)):
            result = check(*args)
            self.assertEqual((result.returncode, result.stderr), (0, ""))

    def test_headroom_is_measured_to_exclusive_end(self):
        for gap in (2049, 2048, 0):
            result = check(0x08007000, RESERVED - 0x08084000 - gap, 0x08084000)
            self.assertEqual(result.returncode, 0, result.stderr)
            if gap == 2049:
                self.assertEqual(result.stderr, "")
            else:
                self.assertIn(f"only {gap} bytes", result.stderr)
                self.assertIn("Back up and verify", result.stderr)

    def test_either_slot_is_blocked_independently_of_image_size(self):
        with tempfile.TemporaryDirectory() as tmp:
            image = Path(tmp) / "small.bin"
            image.write_bytes(b"\0")
            for mode in ("--layout-only", image):
                for slot, args in (
                    ("staging", (0x08007000, RESERVED - 0x08080000 + 1, 0x08080000)),
                    ("application", (0x08080000, RESERVED - 0x08080000 + 1, 0x08000000)),
                    ("staging", (0x08008000, 0x2000, RESERVED)),
                ):
                    result = check(*args, image=mode)
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn(f"BLOCKED: {slot}", result.stderr)
                    self.assertIn("0x080FE800..0x080FFFFF", result.stderr)
                    self.assertIn("Back up and verify", result.stderr)


if __name__ == "__main__":
    unittest.main()
