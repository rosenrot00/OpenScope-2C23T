"""Decode the two modified AG1K LUTs; exercise the independent force/channel bits."""
from pathlib import Path
import itertools
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/fpga"))
from legacy_trigger import patched

image = patched()
widths = (34,34,34,108,34,34,34,34,34,34,108,34,34,16)
heights = (20,) + (68,)*8 + (20,)


def lut(x, y, cell):
    positions = (30,27,29,28,63,62,64,61,98,95,97,96,131,130,132,129)
    value = 0
    for i, k in enumerate(positions):
        row, col = divmod(cell*136 + (136 if cell >= 8 else 0) + k, 34)
        bit = 76*8 + (sum(heights[y+1:])+row)*640 + sum(widths[x+1:])+33-col
        value |= (1-((image[bit//8] >> (7-bit%8)) & 1)) << i
    return lambda a,b=0,c=0,d=0: (value >> (a+2*b+4*c+8*d)) & 1


shift, sel = lut(6,5,13), lut(6,7,0)
ready_data = lut(6,6,0)
write_data = lut(6,6,10)
# Model a clock-enable that remains high for an additional edge on ARM
# release. No READY without posttrigger DONE, even for that extra edge.
for arm, done, previous in itertools.product(range(2), repeat=3):
    for enabled in (arm or done, True):
        q = ready_data(done,0,0,arm) if enabled else previous
        wr = write_data(done,0,0,arm) if enabled else 1-previous
        assert wr == 1-q
        if arm or not previous and not done: assert not q
        if done and not arm: assert q
edge, prev, filt, gate = lut(6,7,4), lut(6,7,1), lut(4,7,14), lut(6,7,14)
for force, channel, falling in itertools.product(range(2), repeat=3):
    for level in range(256):
        word = falling << 9 | level << 1 | force
        q, ch = 1023, 1-channel
        for i in reversed(range(10)):
            data = (word >> i) & 1
            q = ((q << 1) | shift(data,0,q&1,1)) & 1023
            ch = sel(data,0,ch,1)
        # No shift strobe during the final high-arm channel setup.
        assert shift(channel,0,q&1,0) == force
        ch = sel(channel,0,ch,1)
        assert q == word and sel(1-channel,0,ch,0) == channel

for level_at_arm, force in itertools.product(range(2), repeat=2):
    p = f = t = 0
    for prefilled in [0]*20+[1]*4:
        t,p,f = edge(f,p,t,gate(0,prefilled)), prev(f,force), filt(level_at_arm,level_at_arm,f,force)
        if not prefilled: assert not t
    assert t == force
print("Legacy image: independent source/FORCE, both steady levels, prefill gate and LUTs OK")
