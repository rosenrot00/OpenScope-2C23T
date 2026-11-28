# HW4 CH2 capture test (T3R)

Unzip the archive and install the BIN on **HW4.0 only**. Check that the USB
version response is `$VER,v2026.11.10-T3R,HW4.0`.

Keep CH1 on the 1 kHz DDS sine, short CH2 directly to scope ground, leave both
channels at 2 V/div, and keep the same trigger settings. In normal Y-T view,
record about 20 distinct frame IDs at each of **100, 200 and 500 us/div**.
These use the same 5, 10 and 25 ms post-arm pauses as T3. No USB command is
needed. Please share the serial log, including the timebase in each `$SCOPE`
line, the following `$CH2RAW` line, and `$WAVE,2` when available.

```text
$CH2RAW,frame,min_adc,min_index,max_adc,max_index,visible_first,visible_last,raw_vpp_mV
```

- Min/max are the **unfiltered 8-bit ADC codes from this capture**. Indices
  are zero-based samples within CH2, not interleaved byte offsets. As in the
  Vpp calculation, the scan includes indices **2 through 2045** out of 2048.
  For tied extrema, the first occurrence is reported.
- The visible bounds are inclusive and refer to the same capture as
  `$WAVE,2`. A peak outside those bounds need not be visible on screen.
- `raw_vpp_mV` uses this capture alone. Compare it with `vpp2` in the
  immediately preceding `$SCOPE` line, which uses filtered extrema from the
  measurement history. The two lines are queued together.
- A repeated frame ID means no new capture was accepted; IDs wrap from 65535
  to 0. Look for **distinct IDs**, not just consecutive USB reports.

Rebuild this diagnostic variant with `make hw4-ch2raw`. Regular builds do not
include the extra telemetry.
