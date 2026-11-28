from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "tools/fpga"))
from legacy_trigger import patched
from pack import pack, read_image


def decode(encoded, size):
    return subprocess.run([sys.argv[1], str(size)], input=encoded, stdout=subprocess.PIPE)


for data in [b"", b"AA", bytes(range(256)), b"A"*128 + b"B"*129 + b"C"*258,
             bytes(range(127)) + b"zzzz", read_image(root / "src/fpga_bitstream.c"),
             patched(), read_image(root / "src/fpga_bitstream_hw4.c")]:
    result = decode(pack(data), len(data))
    assert result.returncode == 0 and result.stdout == data
for truncated, size in [(b"\x80", 1), (b"\x01A", 2), (b"\xffA", 127), (b"\x00A", 2)]:
    assert decode(truncated, size).returncode == 1
print("FPGA stream: all three images byte-identical; boundary and invalid packets passed")
