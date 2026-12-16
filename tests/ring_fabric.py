"""Decode the legacy trigger LUTs, burst reader and DDS start controls."""
from pathlib import Path
import itertools
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "tools/fpga"))
from pack import read_image

image = read_image(root / "src/fpga_bitstream.c")
widths = (34,34,34,108,34,34,34,34,34,34,108,34,34,16)
heights = (20,) + (68,)*8 + (20,)


def tile_bit(x, y, k):
    row, col = divmod(k, widths[x])
    bit = 76*8 + (sum(heights[y+1:])+row)*640 + sum(widths[x+1:])+widths[x]-1-col
    return image[bit//8] >> (7-bit%8) & 1


def lut(x, y, cell):
    positions = (30,27,29,28,63,62,64,61,98,95,97,96,131,130,132,129)
    value = 0
    for i, k in enumerate(positions):
        value |= (1 - tile_bit(x, y, cell*136 + (136 if cell >= 8 else 0) + k)) << i
    return lambda a,b=0,c=0,d=0: (value >> (a+2*b+4*c+8*d)) & 1


shift, sel, peak_latch = lut(6,5,13), lut(6,7,0), lut(5,5,1)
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
mono_latch = lut(5, 5, 9)
for force, channel, falling, peak, mono in itertools.product(range(2), repeat=5):
    for level in range(256):
        word = (1-mono) << 11 | (1-peak) << 10 | falling << 9 | level << 1 | force
        q, ch, mode, deep = 1023, 1-channel, 1-peak, 1-mono
        for i in reversed(range(12)):
            data = (word >> i) & 1
            deep = mono_latch(1, mode, deep)
            mode = peak_latch(q >> 9, 1, mode)
            q = ((q << 1) | shift(data,0,q&1,1)) & 1023
            ch = sel(data,0,ch,1)
        # No shift strobe during the final high-arm channel setup.
        assert shift(channel,0,q&1,0) == force
        ch = sel(channel,0,ch,1)
        assert q == word & 1023 and sel(1-channel,0,ch,0) == channel
        assert mode == peak and peak_latch(q >> 9, 0, mode) == peak
        assert deep == mono and mono_latch(0, 0, deep) == mono

for level_at_arm, force in itertools.product(range(2), repeat=2):
    p = f = t = 0
    for prefilled in [0]*20+[1]*4:
        t,p,f = edge(f,p,t,gate(0,prefilled)), prev(f,force), filt(level_at_arm,level_at_arm,f,force)
        if not prefilled: assert not t
    assert t == force
print("Legacy image: independent source/FORCE, both steady levels, prefill gate and LUTs OK")


def field(x, y, offsets):
    return ''.join(str(tile_bit(x, y, b)) for b in offsets)


def check_cells(spec, func, registered=True):
    # Each entry is tile X,Y, hex slice index, then the physical LUT pins
    # in argument order. Exercise unused pins as both 0 and 1, too.
    for cell in spec.split():
        x, y, i = (int(k, 16) for k in cell[:3])
        if registered:
            assert field(x, y, range(1088, 1096)) == "10000000"
            assert field(x, y, (1118,1117,1116,1115)) == "1000"
            assert field(x, y, (1152,1151,1150,1149)) == "1001"
        value = lut(x, y, i)
        for args in itertools.product(range(2), repeat=4):
            assert value(*args) == func(*(args["abcd".index(pin)] for pin in cell[3:])), cell


# Never publish a partial four-byte bin. The pipeline contains data from ARM
# initially; wait for four additional bins of prefill in Peak Detect only.
check_cells("630bca", lambda a0, a1, peak: a0 and (a1 or not peak), False)
check_cells("578ab", lambda a4, peak: a4 or not peak, False)
check_cells("67dabcd", lambda half, valid, prev, arm: not arm and (prev or (half and valid)))
check_cells("560da", lambda a2, delayed: a2 ^ delayed)
check_cells("460a 260a", lambda start: start)
check_cells("""461ac 462ac 463ba 464ba 465ac 466ac 467ba 468ca
               261ac 262ad 263bc 264bd 265ac 266cd 267bc 268ad""", lambda raw, on: raw and on)

# Four unsigned comparisons, swapping the operands for the two minima.
check_cells("""475cdba 479acdb 484dbca 486abcd 574bcad 575acdb 584cadb 586acbd
               274abdc 275dabc 288abdc 28adbca 174cadb 175dacb 184acdb 186dacb""",
            lambda a,b,c,d: a+2*b > c+2*d, False)
check_cells("""47aadbc 485bdca 487cdba 576dcab 585cabd 587acbd
               276bcda 289abdc 28bdbca 176acdb 185abcd 187dacb""",
            lambda a,b,c,d: a+2*b == c+2*d, False)
check_cells("47bbad 488cba 577bca 588abc 277bca 28ccba 177bca 188cba",
            lambda hi,eq,lo: hi or (eq and lo), False)
check_cells("489adbc 589acbd 28dadbc 189abdc", lambda hi,e3,e2,lo: hi or (e3 and e2 and lo), False)
check_cells("""470badc 471badc 472badc 474dabc 480adbc 481adbc 482adbc 483abdc
               570dabc 571adbc 572dabc 573dabc 580abdc 581abdc 582adbc 583abdc
               270badc 271adbc 272badc 273badc 284adbc 285dbac 286adbc 287abdc
               170adbc 171badc 172adbc 173dabc 180abdc 181abdc 182abdc 183adbc""",
            lambda adc, wins, start, acc: adc if wins or start else acc)
check_cells("""451dac 452dac 453bac 454bac 440abc 441adc 442abc 443adc
               552dbc 553abc 555dbc 556abc 540dbc 541abc 542abc 543dbc
               230dac 231abc 232adc 233bac 240abc 241dbc 242abc 243abc
               150dbc 151abc 154bdc 155dbc 140dac 141abc 142bac 143abc""",
            lambda acc, start, snapshot: acc if start else snapshot)
check_cells("""561bda 562cab 564cab 565adc 566abc 567acb 568bca 569cbd
               160abd 161bcd 162abd 163bad 164cab 165adb 166acb 167acb""",
            lambda lo, hi, a1: hi if a1 else lo)
check_cells("""28ebadc 455bcda 28fbdac 278abcd 456dabc 557cabd 279dacb 680acbd
               27aabcd 457cabd 27bbcad 27cbcad 458acbd 558badc 27dacbd 681badc""",
            lambda raw, extrema, peak, mute: 0 if mute else extrema if peak else raw)
print("Legacy Peak Detect: register clocks, prefill, selection, extrema and completion LUTs OK")


# The eight ADC selectors and the low RAM address bit are registered.
# Keep the high-speed phase net untouched. In single-channel mode mute
# the unused ADC before the final selector, then OR the two data lanes.
check_cells("559bac", lambda peak, strobe, q: peak if strobe else q)
check_cells("469ab", lambda mono, ch: mono and ch, False)
check_cells("46aab", lambda mono, ch: mono and not ch, False)
assert tile_bit(7, 6, 679)  # OMUX14
assert field(7, 6, (753,787,754,788,755,789,756,757,791,790)) == "1000000100"
assert field(6, 6, (1976,2010,1975,2009,1974,2008,1973,1972,2006,2007)) == "0000010100"
assert field(6, 6, (570,604,569,603,568,602,567,601,566,565,599,600)) == "000000001001"
rmux17 = (140,174,139,173,138,172,137,136,170,171)
for x, route in ((4, "1000000010"), (5, "0000001100")):
    assert field(x, 6, (2044,2078,2043,2077,2042,2076,2041,2040,2074,2075)) == route
    assert field(x, 5, rmux17) == "0001000001"
assert field(3, 6, (6701,6809,6700,6808,6699,6807,6698,6697,6805,6806)) == "0100000010"
assert field(2, 6, (820,854,819,853,818,852,817,816,850,851)) == "0000010100"
assert field(2, 8, rmux17) == "1000000001"
assert field(7, 6, (549,583,550,584,551,585,552,553,587,586)) == "1000000100"
assert field(6, 6, (209,243,210,244,211,245,212,213,247,246)) == "0000010100"
assert field(6, 7, (1908,1942,1907,1941,1906,1940,1905,1904,1938,1939)) == "0000001010"

# LUT input names for channel 1, channel 2 and the phase selector.
address_bit = lut(6, 6, 4)
for x, y, cell, pins in (
    (2,8,0,"acd"), (2,8,1,"bcd"), (2,8,2,"bcd"), (2,8,3,"cbd"),
    (4,5,0,"dab"), (4,5,14,"bcd"), (5,5,0,"cdb"), (6,7,11,"cbd"),
):
    base = 136 * (cell + (cell >= 8)) + (68 if pins[2] == 'd' else 0)
    mux = field(x, y, (base + k for k in (26,60,25,59,24,58,23,57,22,21,55,56)))
    assert mux == ("000000010001" if x == 6 else "000010000010")
    select = lut(x, y, cell)
    for phase, ch1, ch2, mono, src in itertools.product(range(2), repeat=5):
        wa = address_bit(0, phase)
        inputs = dict(zip(pins, (ch1 and not lut(4,6,9)(mono,src),
                                 ch2 and not lut(4,6,10)(mono,src), phase)))
        data = select(*(inputs.get(pin, mono) for pin in 'abcd'))
        assert wa == phase and data == (ch1, ch2)[src if mono else wa]
print("Legacy ADC: all selectors follow address bit 0 or the single-channel latch")


# L6,4.Q1 to L9,8.CE0: OMUX03, RMUX09, RMUX38, RMUX60, CtrlMUX02.
assert tile_bit(6, 4, 169) == 1
assert field(7, 4, (345,379,346,380,347,381,348,349,383,382)) == "0100000100"
assert field(7, 8, (966,1000,965,999,964,998,963,962,996,997)) == "0010000001"
assert field(10, 8, (5190,5298,5191,5299,5192,5300,5193,5194,5302,5301)) == "0000100010"
assert field(9, 8, (1205,1171,1206,1172,1207,1173,1208,1174,1209,1175,1210,1176)) == "000001000100"
assert field(9, 8, (1223,1222,1221)) == "101"  # inverted CtrlMUX02
for x, y, polarity in ((6,4,"1001"), (9,8,"1000")):
    assert field(x, y, range(1088,1096)) == "00001000"  # SCK, not CS
    assert field(x, y, (1118,1117,1116,1115)) == polarity

# Model the serializer register chain, not the data-dependent MISO LUTs.
# The bypass inputs on slices 2, 10 and 15 pass the previous phase through.
q1 = q7 = q3 = q2 = q6 = q10 = q11 = q15 = 0
inv15, inv1 = lut(6,4,1), lut(6,4,7)
for bit in range(1, 8 * (4096 + 2) + 1):
    q1, q7, q3, q2, q6, q10, q11, q15 = inv15(0,d=q15), inv1(0,d=q1), q7, q3, q2, q6, q10, q11
    assert (not q1) == (bit % 8 == 0)
print("Legacy SPI: shared SCK, opposite edges, one address enable per 8 clocks")

# DDS tuning bit 29 (L7,4.Q3 via L8,4.RMUX15) must reset both halves
# together. Sync input 1 is inactive: never parallel-load floating inputs.
assert field(9, 4, (1578,1612,1577,1611,1576,1610,1575,1574,1608,1609)) == "0010000010"
assert field(9, 4, (1442,1476,1441,1475,1440,1474,1439,1438,1472,1473)) == "0010000010"
assert field(9, 5, (2054,2088,2053,2087,2052,2086,2051,2050,2084,2085)) == "0000001010"
for y, ctrl in ((4, "010000000001"), (5, "000010000001")):
    assert field(9, y, (1216,1182,1215,1181,1214,1180,1213,1179,1212,1178,1211,1177)) == ctrl
    assert field(9, y, (1189,1188,1187)) == "010"
    assert field(9, y, (1155,1154,1153)) == "001"
    for cell in range(16):
        assert tile_bit(9, y, cell*136 + (136 if cell >= 8 else 0) + 134)

# The same control disables read port B of every waveform RAM during upload.
assert field(11, 4, (1646,1680,1645,1679,1644,1678,1643,1642,1676,1677)) == "0000100010"
assert field(11, 5, (1229,1263,1230,1264,1231,1265,1232,1233,1267,1266)) == "0000001010"
for y, rmux in enumerate(("0000001001", "0000010001", "0000100001", "0001000001"), 1):
    assert field(11, y, (481,515,482,516,483,517,484,485,519,518)) == rmux
    assert field(10, y, (3807,3699,3806,3698,3805,3697,3804,3696,3694,3695,3802,3803)) == "000010000100"
    assert field(10, y, (3701,3700,3702)) == "101"
print("Legacy DDS: synchronous phase reset and all four waveform read enables OK")
