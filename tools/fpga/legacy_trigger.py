"""Build the legacy trigger image offline. Only one 46,808-byte image is linked."""
from pathlib import Path
import hashlib
import re
import sys

HERE = Path(__file__).resolve().parent


def verify(data, sha):
    if len(data) != 46808 or hashlib.sha256(data).hexdigest() != sha:
        raise ValueError("unexpected legacy FPGA payload")


def patched():
    src = (HERE.parents[1] / "src/fpga_bitstream.c").read_text()
    body = src.split("fpga_bitstream[] = {", 1)[1].split("};", 1)[0]
    data = bytearray.fromhex(" ".join(re.findall(r"0x([0-9a-fA-F]{2})\b", body)))
    verify(data, "7c9ad508c29df5f4df77fd7759fc7aa58eaebcc927843b294a5ac4dacce8edd5")
    for name, sha in (
        ("pretrigger", "06b334363b40a90f5addf616ea8583d7fc130209b888b62b7f649ec6fdcc1d57"),
        ("force", "8666cec0364d913df8e444f298546d7ec5d533ec421435e308e88af169506a5b"),
        ("ready", "2fcb60910dbe01b819476685f9b76e444ae0da39ab1c5e7e2b28537439028b88"),
    ):
        end = 0
        for line in (HERE / f"legacy-{name}.xor").read_text().splitlines():
            addr, delta = line.split()
            off, changes = int(addr, 16), bytes.fromhex(delta)
            if off < end or off + len(changes) > len(data):
                raise ValueError("invalid XOR span")
            for n, v in enumerate(changes, off):
                data[n] ^= v
            end = off + len(changes)
        verify(data, sha)
    return data


if __name__ == "__main__":
    data = patched()
    out = Path(sys.argv[1])
    with out.open("w") as f:
        f.write('#include "fpga_bitstream.h"\nconst uint8_t fpga_bitstream[] = {\n')
        for i in range(0, len(data), 16):
            f.write(",".join(f"0x{v:02x}" for v in data[i:i+16]) + ",\n")
        f.write("};\nconst unsigned int fpga_bitstream_len = sizeof(fpga_bitstream);\n")
