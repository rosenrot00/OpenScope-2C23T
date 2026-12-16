# FPGA images

The two source arrays contain the complete configurations. The build verifies
and compresses only the selected image; the MCU streams it to the FPGA.
No FPGA tools or external files are needed to build the firmware.

| Target | Image | Transfer | Trigger |
| --- | --- | --- | --- |
| Before HW4 | `src/fpga_bitstream.c` | SPI | FPGA ring |
| HW4 | `src/fpga_bitstream_hw4.c` | Parallel | Software |

## Legacy ring trigger

Credit: [Lebensgefahr's pretrigger implementation at a40b11c](https://github.com/Lebensgefahr/OpenScope-2C23T/blob/a40b11cabea6e84a2942e3d4f1d881f2c2064df3/docs/fpga-hwtrigger.md).

The final serial shift bit Q0 (L6,5 slice13) was redundant with the separate
channel latch. It now selects FORCE. The MCU presents the actual channel to
PC1 *after* the last rising strobe, with arm held high for the setup interval.
Q1 through Q9 select level and slope. Q10 selects Sample (1) or Peak
Detect (0); Q11 selects interleaved (1) or single-channel (0). FORCE makes the filtered
level high and its previous value low; the original prefill gate still
inhibits triggering until half the ring has been written. No fake ADC points
are generated. AUTO checks READY before its timeout and rearms for **one**
unconditional record when necessary. That record isn't reported as locked.
Roll uses unconditional point captures, as do the calibration/autoset paths.

Force changes relative to the cited image, in Rodinia tile coordinates:

```
L6,5 OMUX39=1 -> L7,5 RMUX75=1
  -> L7,7 RMUX20=14 -> B3,7 RMUX91=8 -> L7,7 RMUX78=12 -> L6,7 IMUX05=10
  -> L7,6 RMUX20=13 -> L4,6 RMUX75=7 -> L4,7 RMUX05=13 -> L4,7 IMUX59=11
L6,7 LUT01: aaaa -> 2222 (previous = filtered AND NOT force)
L4,7 LUT14: e8e8 -> ffe8 (filtered = force OR majority)
```

Both destination pins and all other routed primitive input drivers were
compared against the parent using Rodinia's AG1K wire database. This is
structural verification, not static timing analysis. There is still dead
time during prefill, readout and rearm. User-requested redraws can rearm an
unfinished acquisition at LCD-sensitive timebases; background status updates
must not continuously disarm an otherwise waiting SINGLE.

### READY and the frozen ring

The counter driving the eight acquisition RAMs' read ports is L9,8. Its
parallel load uses the stopped write address. On the legacy bench, reading
the same held record both by absolute address and by ring address showed
that the SPI rotation was repeatable even for an incorrect record. Bad
records repeatedly began at the reset pointer; arming on constant DC also
produced false READY. Qualifying only READY still allowed stale RAM data
at a valid stop address.

L6,6 slices 0 (READY) and 10 (RAM write-enable) share the clock enable
`ARM || DONE`. Previously their data inputs were `!ARM` and `ARM`.
Now both receive the already routed posttrigger DONE signal (L6,3 slice 3)
on input A, with ARM still on D. IMUX00 and IMUX40 select 15; LUT00
is `00aa` and LUT10 is `ff55`. Thus an extra enabled clock at ARM release
cannot publish a record **or** disable writing without DONE.

Legacy loopback at 50 MS/s, 50 ns/div, CH1 rising within a 1 kHz square:
the finished image found the sampled rising edge in 641/641 AUTO and
641/641 NORM records. SINGLE held exactly one new record for each of four
shots alternating between 2.4 V and 3.2 V generator settings. In each case
the completed 76,800-pixel LCD transfer corresponded to the captured frame
ID. There were no false shots in 100 rearms on constant DC. These checks
do not establish minimum detectable pulse width or HW4 compatibility.

### Adaptive acquisition on the legacy ring

With two channels each has 2048 samples. The MCU requests 150, 125, 100 or 80 samples
per division (1800, 1500, 1200 or 960 per screen). Both sides of the window
must fit around the trigger, allowing 32 samples for the anchor search and
four for rounding. At 50 MS/s the physical clock limits faster timebases,
e.g. to 1200 samples at 2 us/div in the center. HOLD keeps the record's
original timing. Timer ROLL and calibration do not use this plan.

The same Q20 increment determines the FPGA sample rate, the displayed
window and the measurement interval. The display aggregates samples per
column; neither interpolation nor the 300-point USB trace increases depth.

In single-channel Y-T Sample mode, including FFT, the DMA transfer stays
4096 bytes but every byte belongs to one ADC. The targets and anchor
search radius double. At 5 us/div the centered window contains 3000
samples at 50 MS/s; at 10 us/div it contains 3600 at 30 MS/s. A Q20
increment of 0x80000 is the upper limit in this layout because the
RAM byte clock runs twice as fast as an ADC. The rate used for the time
axis and measurements is twice the interleaved rate at a given increment.

L5,5.Q9 shifts in the previous inverted SAMPLE bit, becoming MONO.
L4,6 slices 9 and 10 mute the unselected lane at the registered raw/peak
selectors. The eight output LUTs combine the lanes in MONO and retain
their original address phase paths otherwise. No new combinational
logic lies in the fast address-to-selector path. PC1 must select the
active channel even for unconditional captures. Both-input processing,
Peak Detect, autoset, calibration and ROLL use interleaved capture.

### Peak Detect (legacy only)

The arm word is 12 rising PC2 strobes, MSB first: DUAL, SAMPLE, falling,
level[7:0], FORCE. PC1 still selects the channel during the final high
interval. The extra stage (L5,5.Q1) latches the inverted SAMPLE bit.
On entry to timer ROLL the first arm shifts twelve ones. Subsequent arms
need just one strobe to keep DUAL, SAMPLE and FORCE asserted.

In Y-T at 50 us/div through 20 ms/div, Peak Detect accumulates each ADC's
unsigned minimum and maximum on the FPGA clock, independent of the
decimated RAM write rate. L5,6.Q0 detects a transition of address bit 2.
On the delayed boundary the previous extrema are latched while the next
accumulators start with the new reading. A1 selects low or high and A0
selects the channel. The ordinary and envelope paths meet in a registered
selector before the original channel muxes. No bitstream reload or DDS
restart is required.

The DMA payload is still 4096 bytes: 1024 bins of
`min1,min2,max1,max2`. Each bin covers two normal sample intervals.
L5,7 slice 8 qualifies L6,7.Q13 with write address bit 4 in peak mode.
This adds four bins of prefill before the earliest trigger, so stale
pipeline contents cannot survive at the ring origin. L6,3 slice 0
qualifies DONE with both low address bits to end on a complete bin.
Normal acquisition still stops on an odd byte.

The FPGA edge trigger remains independent. For display alignment the
MCU compares adjacent maxima on rising edges or adjacent minima on
falling edges. Within a bin there is no relative timing information.
HOLD, cursor gates and LCD columns preserve whole bins; the existing
300-byte-per-channel USB waveform carries 150 alternating low/high pairs
in this mode. Frequency is reported as zero (unavailable) over USB.
Only Vmin, Vmax and Vpp are valid measurements. FFT, math, XY, Bode,
autoset, calibration and timer ROLL use ordinary samples.

### Fractional trigger alignment

In magnified Y-T views the MCU estimates the threshold crossing between
the two bracketing ADC codes and stores its position in Q12 sample units
with the frame. Both channels, the math trace and the 300-point USB view
use the same fractional origin. No shift is applied without a sampled
crossing. Measurements use acquired samples, including only samples inside
the selected gate. This does not change the FPGA trigger or the raw data.

### ADC write alignment

The registered write address bit 0 (L6,6.Q4) used to feed the eight
registered channel selectors. Data lagged the address by one clock. With
repeated writes the final odd address could still contain CH1 when DONE
stopped capture. With alternating one- and two-clock writes no fixed byte
shift could separate the channels.

The selectors now take the same phase (L7,6.Q4) as the address register.
The RAM address, write enable, trigger and read counter are unchanged.
Routes from L7,6.OMUX14, in Rodinia coordinates:

```
RMUX43 -> L6,6 RMUX95 -> IMUX17 (address bit 0, unchanged)
       -> L4,6 RMUX73 -> L4,5 RMUX17 -> IMUX01, IMUX59
       -> L5,6 RMUX73 -> L5,5 RMUX17 -> IMUX01
       -> B3,6 RMUX79 -> L2,6 RMUX25 -> L2,8 RMUX17 -> IMUX03,07,11,15
RMUX26 -> L6,6 RMUX19 -> L6,7 RMUX89 -> IMUX47
```

In dual Sample mode DMA reads 2048 complete pairs at every rate, without replacing the
first pair. To check the intermediate rates, ground CH2 and feed a 500 kHz
square into CH1. Expect 60 samples per period at 5 us/div in the center
(30 MS/s) and 80 at 2 us/div at either edge (40 MS/s). Check the whole
CH2 record, including sample 2047, not just the visible part.

### Continuous scope read

The 12-bit address counter at L9,8 supplies the read port of all eight
capture RAMs. Originally it advanced on CS. It now clocks on rising SCK
with the existing falling-edge serializer's active-low byte phase as
its clock enable. No gated clock, extra divider or change to the RAM
write path is needed. The seven changed fields, in Rodinia coordinates:

```
L6,4 Q1 -> OMUX03=1 -> L7,4 RMUX09=1 -> L7,8 RMUX38=16
  -> B10,8 RMUX60=11 -> L9,8 CtrlMUX02=13 -> TileClkEnMUX00=101 (inverted)
L9,8 SeamMUX00=00001000 (SCK), TileClkMUX00 stays non-inverted
```

PC2 loads the stopped pointer. Advance two bytes to the oldest pair
with CS held low, then read either
one pair (timer ROLL) or the entire block (SPI3 via DMA2 channels 1/2).
ROLL retains its guard delays. A running block is prefetched into the
back bank during the idle loop. Only a completed transfer can be handed
to the trigger and measurement code. If READY arrives too late to prefetch,
the foreground finishes the same DMA operation. Rearm, bus writes and
mode changes invalidate prefetched data. There is no byte-read fallback.

The phase and mux checks in `tests/ring_fabric.py` are structural, not
a substitute for physical verification at the configured SPI clock.

## Generator startup

The generator and the table loader share one 2048-byte waveform memory.
Starting the DDS before the upload plays a partly written table. A zero
increment only freezes the last address; it does not return to phase zero.

Both images reserve tuning bit 29 (2 MHz uses at most 27 bits). On an OFF
to ON transition send the target increment with bit 29 set, upload the whole
waveform, then send the same increment with bit 29 clear. Retunes and scope
rearms do not reset phase.

### Legacy

The hold signal synchronously clears all 32 phase bits and disables the read
port of the four waveform RAMs. The write port remains live.
The timing strobe carries the first byte of the new word:
using zero exposes a temporary zero MSB when selecting the timing port.

Routes from L7,4.Q3 via L8,4.RMUX15:

```
L9,4 RMUX59 -> L9,4 CtrlMUX03=25
L9,4 RMUX69 -> L9,5 RMUX77 -> L9,5 CtrlMUX03=28
L9,4 and L9,5: TileSyncMUX00=010, TileSyncMUX01=001, BYPASSEN00..15=1
L11,4 RMUX62 -> L11,5 RMUX50 -> L11,y RMUX18 -> B10,y CtrlMUX03=12
B10,y (y=1..4): TileClkEnMUX01=101 (inverted)
```

To verify on a legacy board, connect the generator to CH1, arm rising
SINGLE at mid-level with 500 ns/div, then start a 500 kHz, 50% square.
Check the first crossing against the trigger and count the samples to
the first falling edge: 1 us corresponds to 50 samples at 50 MS/s.

### HW4

On the GW1N-2, tuning bit 29 (R7C8.Q0) crosses into the DDS clock domain
through two registers (R5C9.Q2 and Q3 on GB00). Q3 drives synchronous
reset on the phase accumulator (R5C4.Q0 through R5C9.Q1) and RESETB of the
waveform RAM at R10C5. Port A still accepts writes. The two capture RAMs
at R10C14 and R10C17 are independent.

To check the first pulse on HW4, arm an external scope before enabling
the generator. The built-in software trigger can miss the first edge.
At 500 kHz, expect 0.5, 1 and 1.5 us high at 25, 50 and 75% duty.
