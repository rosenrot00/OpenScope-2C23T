"""Generate the flash representation of a configuration image (128-byte packets)."""
import hashlib
import re
import sys
from itertools import groupby
from pathlib import Path


# Both images must implement the DDS hold bit expected by the MCU.
IMAGE_SHA256 = {
    "fpga_bitstream.c": "d66b18edced07b1696b73d192738ca6208f82005a136be8d36912c4bc1024b38",
    "fpga_bitstream_hw4.c": "b4111c6dd9a6e40d6c477accc5d9ff63cd8e1d102415d103644caa393dd3095d",
}


def pack(data):
    out = bytearray()
    literal = bytearray()

    def flush():
        if literal:
            out.append(len(literal) - 1)
            out.extend(literal)
            literal.clear()

    for byte, group in groupby(data):
        count = sum(1 for _ in group)
        if count >= 3:
            flush()
        while count >= 3:
            n = min(count, 128)
            out.extend((0x80 | (n - 1), byte))
            count -= n
        for _ in range(count):
            literal.append(byte)
            if len(literal) == 128:
                flush()
    flush()
    return bytes(out)


def read_image(path):
    source = path.read_text()
    body = source.split("fpga_bitstream[] = {", 1)[1].split("};", 1)[0]
    fields = body.strip().rstrip(",").split(",")
    if not all(re.fullmatch(r"\s*0x[0-9a-fA-F]{2}\s*", field) for field in fields):
        raise ValueError(f"invalid byte array in {path}")
    raw = bytes(int(field, 16) for field in fields)
    size = re.search(r"fpga_bitstream_len\s*=\s*(\d+)\s*;", source)
    if size and int(size[1]) != len(raw):
        raise ValueError(f"wrong array length in {path}")
    if hashlib.sha256(raw).hexdigest() != IMAGE_SHA256.get(path.name):
        raise ValueError(f"unexpected FPGA image in {path}")
    return raw


if __name__ == "__main__":
    raw = read_image(Path(sys.argv[1]))
    data = pack(raw)
    rows = [",".join(f"0x{byte:02x}" for byte in data[i:i+16]) for i in range(0, len(data), 16)]
    Path(sys.argv[2]).write_text(
        '#include "fpga_bitstream.h"\nconst uint8_t fpga_packed[] = {\n' +
        ",\n".join(rows) + "\n};\nconst unsigned fpga_packed_size = sizeof(fpga_packed);\n" +
        f"const unsigned fpga_image_size = {len(raw)};\n")
    print(f"FPGA image: {len(raw)} -> {len(data)} bytes")
