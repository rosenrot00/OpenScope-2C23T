# Legacy FPGA ring trigger

The standard <HW4 release uses the 50 MS/s clock profile and ring trigger.
HW4 keeps its own bitstream and trigger implementation. The build packs
one image per target; the MCU decompresses it directly into its FPGA writer.
Use `make legacy-ring-test` only to enable the additional USB bench commands.

Credit: [Lebensgefahr's pretrigger implementation at a40b11c](https://github.com/Lebensgefahr/OpenScope-2C23T/blob/a40b11cabea6e84a2942e3d4f1d881f2c2064df3/docs/fpga-hwtrigger.md).
The first XOR file reproduces that exact selectable-edge image from the
stock array. The second adds FORCE without replacing the FPGA at runtime.
The third qualifies READY and BRAM write-enable with posttrigger completion.
Rows are hex byte offsets and XOR bytes, including the AGM CRC. The builder
checks the SHA-256 at each stage; the instrument stores only the final image.

The final serial shift bit Q0 (L6,5 slice13) was redundant with the separate
channel latch. It now selects FORCE. The MCU presents the actual channel to
PC1 *after* the last rising strobe, with arm held high for the setup interval.
The upper nine bits still select level and slope. FORCE makes the filtered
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
cannot publish a record **or** disable writing without DONE. No clock,
counter, SPI framing, comparator threshold or anchor-search width changes.

With the legacy bench probes enabled, `BENCH:RING?` reports cumulative
confirmed/missing sampled edges, last drawn SINGLE frame ID, completed
LCD DMA pixel count for that shot, and CH1 pixel rows at the quarter points.
`BENCH:ORIGIN:0` / `:1` compare a held SINGLE against a second absolute /
ring read of the same BRAM. Fields: frame ID, valid, byte rotation, matching
fingerprint points, differing interior bytes, rising count and last sample,
falling count and last sample, display anchor. The fastest MCU sampling
ranges shift the incoming bytes by one; exclude the synthetic first pair
when comparing.

Legacy loopback at 50 MS/s, 50 ns/div, CH1 rising within a 1 kHz square:
the finished image found the sampled rising edge in 641/641 AUTO and
641/641 NORM records. SINGLE held exactly one new record for each of four
shots alternating between 2.4 V and 3.2 V generator settings. In each case
the completed 76,800-pixel LCD transfer corresponded to the captured frame
ID. There were no false shots in 100 rearms on constant DC. These checks
do not establish minimum detectable pulse width or HW4 compatibility.

HW4 has a separate bitstream, parallel interface and pinout. Its READY pin
is not evidence of an edge-trigger engine. Its build keeps the software
trigger until a native threshold/arm/force/ring protocol is verified.
