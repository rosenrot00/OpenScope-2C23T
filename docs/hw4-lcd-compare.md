# Issue 36: LCD timing at 100 and 200 us/div (HW4.0 only)

Both test builds include the same USB raw data and the T4A FPGA read clock.
Their only scope timing difference is when the MCU sends pixels to the LCD:

| Timebase | Q500A (normal timing) | Q100B |
| --- | --- | --- |
| 100 and 200 us/div | Normal LCD writes | LCD writes between captures |
| 500 us/div | LCD writes between captures | Same as Q500A (control) |

In the **R1** pair, both builds use samples 2 through 2045 (inclusive) for
the normal Y-T trace and require both sides of a trigger edge to be in that
range. Vpp already used that range. `$TAIL` still reports all 16 original
samples, including 2046 and 2047. A CH1-like value at CH2[2047] in that log
does not mean the trace was drawn or triggered from it.

1. Unzip on the computer. Install **only one HW4.0 BIN** at a time, starting
   with Q500A. Check `$VER` and re-enable the generator after each update.
2. Use the same 1 kHz sine, generator amplitude, 2 V/div on both channels,
   Y-T and free-running AUTO settings as in the T5A test. Close the menus.
   Connect CH1 to ground and CH2 to the generator; then swap them and repeat.
3. For each wiring, record USB logs at 100, 200 and 500 us/div. Skip the
   first three distinct frame IDs after a change, then log for at least
   20 seconds and collect at least 25 distinct IDs. Keep the host timestamps,
   `$VER`, `$GEN`, `$SCOPE`, `$CH2RAW`, `$TAIL` and `$WAVE` lines. Repeat with
   Q100B and label each log with the build, wiring and timebase.
4. Compare the raw tail at 2032-2046; track sample 2047 separately. To
   compare **accepted captures per second**, divide the change in frame IDs
   (16-bit, wraps at 65536) by elapsed host time at fixed settings. USB can
   repeat or skip frames; counting lines is not a panel refresh measurement.
   Please also note any visible difference in responsiveness.
