# Internal Flash Layout

The AT32F403A has 1 MiB of internal flash. The application shares it with the
factory bootloader, a staging area used by the in-app updater, and the settings
pages.

| Region | `<HW4.0` | `HW4.0` |
| --- | --- | --- |
| Bootloader | `0x08000000`–`0x08008000` | `0x08000000`–`0x08007000` |
| Application slot | `0x08008000`–`0x08040000` (224 KiB) | `0x08007000`–`0x08080000` (484 KiB) |
| Update staging | `0x08040000`–`0x08078000` | `0x08080000`–`0x080F9000` |
| Stock boot logo (BMP, end exclusive) | `0x080C0000`–`0x080E5848` | Same; overlaps the staging slot |
| Spare (whole erase pages) | `0x08078000`–`0x080C0000`, `0x080E6000`–`0x080FE800` | `0x080F9000`–`0x080FE800` |
| Settings journal B | `0x080FE800`–`0x080FF000` | `0x080FE800`–`0x080FF000` |
| Stock config page (read only) | `0x080FF000`–`0x080FF800` | `0x080FF000`–`0x080FF800` |
| Settings journal A | `0x080FF800`–`0x08100000` | `0x080FF800`–`0x08100000` |

`APP_BASE`, `APP_FLASH_SIZE` and `FW_STAGE_BASE` in the Makefile set this per
target; the build passes them to the code as `APP_BASE_ADDR`,
`APP_FLASH_SIZE_BYTES` and `FW_STAGE_BASE_ADDR`. The staging area is always the
same size as the application slot, because it has to hold a complete image.

Stock 2.0.2 and 2.1.0 import `logo2c23.bmp` from the root of the W25Q drive
before displaying the internal logo. The OpenScope updater checks the erase
pages for the actual image length in both slots. At exactly 256 KiB on HW4.0,
staging ends before the logo; even one more byte requires a verified W25Q
backup before staging begins. The legacy slots do not currently reach it.
If a file named `logo2c23.bmp` already exists, OpenScope trusts it without reading
the file contents or the internal logo. Otherwise it reads the internal BMP and
verifies the new copy byte for byte before publishing it. If a failed update has
already overwritten the internal logo, it can be retried with the existing W25Q
copy. For an already affected HW4.0 unit see the
[tested stock recovery procedure](https://github.com/rosenrot00/OpenScope-2C23T/issues/61).

On legacy hardware, when there are no valid OpenScope settings, the loader
checks stock 2.0.2 config words 0 and 65 for `0x12345678` and `0x12345679`.
It imports only the nine 12-bit DAC zero codes per channel (words 42–50 and
51–59). Both tables must fit the DAC range; otherwise both channels keep the
defaults. The next normal settings save persists the import without touching
stock flash. Each channel records its origin: default, stock, OpenScope
baseline, or unknown for older saved settings. A successful baseline replaces
only the selected channels. Legacy stock has no slope or gain tables to import.

HW4 follows the same first-install rule with the stock 2.1.0 layout. Words 0
and 87 must both be `0x12345678`. Words 42–59 are the DAC zero codes, 60–77
the slopes used as `zero + position * slope / 100`, and 83–86 the four
binary32 voltage gains in CH1 low/high, CH2 low/high order. The low group is
20–200 mV/div and the high group is 500 mV/div–10 V/div (before probe scaling).
Stock converts ADC codes to mV using `(raw - 128) * 1000000 / (255 * gain * range_code)`.
These layouts and the group boundary are visible in the 2.1.0 binary at file
offsets `0x4A08` (defaults), `0x12D8` (DAC) and `0x18B4` (sample conversion).
An invalid table leaves the existing defaults in use. Previously saved OpenScope
settings are never backfilled. A new OpenScope baseline changes only the zero
codes and their origin; slope and gain provenance is tracked separately per channel.

## Settings recovery

Starting with v2026.12.9, OpenScope appends complete settings snapshots to
one journal page at a time. It verifies the payload and CRC32 by readback
before writing the sequence number and commit marker. On startup it selects
the newest committed snapshot with a valid CRC across both pages. When a
page fills, the other page is erased first, preserving the last good copy.
The intervening stock page is never written. Older signed settings on page A
are still readable; the first new save after upgrading uses page B. Older
firmware cannot read the new journal format.

## The flash is two banks

Bank 1 covers `0x08000000`–`0x08080000`, bank 2 covers
`0x08080000`–`0x08100000`, and each is programmed through its own register set.
Bank 1 uses the registers at `FLASH_R_BASE`; bank 2 uses a second set 0x40 bytes
further on:

| Register | Bank 1 | Bank 2 |
| --- | --- | --- |
| `UNLOCK` | `FLASH_R_BASE + 0x04` | `FLASH_R_BASE + 0x44` |
| `STS` | `FLASH_R_BASE + 0x0C` | `FLASH_R_BASE + 0x4C` |
| `CTRL` | `FLASH_R_BASE + 0x10` | `FLASH_R_BASE + 0x50` |
| `ADDR` | `FLASH_R_BASE + 0x14` | `FLASH_R_BASE + 0x54` |

**An erase or a program aimed at a bank 2 address through the bank 1 registers
reports success and does nothing.** `EOP` is set, no error flag is raised, and
only reading the target back shows that the flash never changed. Code that
writes internal flash therefore has to pick the register set from the address --
`FLASH_KEYR_OF()` and friends in `src/internal_flash.h` -- and read back
what it wrote.

Keeping the staging area inside a single bank is the other half of that:
`tools/check_layout.py` fails the build when it straddles `0x08080000`, so a
future layout change cannot bring back an update that stages half an image and
reports success.

## Build-time checks

**Before enlarging the application or update staging slot:** the last 6 KiB
(`0x080FE800` through `0x080FFFFF`, inclusive) belong to the individual
instrument. The middle page contains stock calibration. The two outer pages
contain OpenScope settings, including any newer baseline. The bootloader export
contains none of them. Before reclaiming these pages, provide a migration that
reads all three pages while the old layout is still intact, keeps an off-device
backup for each instrument, and verifies that the values can be restored.
Do not rely on the new application to take the first backup: staging its
update can already erase the originals.

`tools/check_layout.py` checks the configured slots before compilation, even
in a reused build directory. At one erase page (2 KiB) of clearance or less
it prints a backup warning; any overlap stops the build, even for a tiny image.
Ending exactly at `0x080FE800` is safe: slot ends are exclusive.

The check runs again as part of the `.bin` rule. It refuses an image
larger than its slot, an application slot that runs into the staging area,
either region entering the stock/OpenScope settings pages or leaving the 1 MiB of flash, and a
staging area that straddles the bank boundary. It also reports how full the slot
is and warns from 90% on:

```
layout: f2c23t_hello.bin 269018 B / 495616 B app slot (54.3%)
layout: app 0x8007000..0x8080000  stage 0x8080000..0x80f9000  bank 2
```

## RAM cost of staging

Staging records what has already reached flash, so that a host rewriting a
sector -- or a filesystem driver writing the directory entry twice -- does not
try to program the same halfword twice, which the flash would reject. One bit
per halfword costs `APP_FLASH_SIZE / 16` bytes of RAM: 30 976 bytes for the
484 KiB slot, against roughly 25 KiB of RAM left over by the application. One
bit per 512-byte sector plus a single sector held in RAM costs 728 bytes, which
is what makes the larger slot possible at all. `tests/fw_update.c` asserts the
budget so it cannot creep back up.

A sector is held in RAM until every one of its bytes has arrived. It counts
as staged only after a single full comparison with flash, including words
that should have been left erased. Rewriting a page also verifies its other
previously staged sectors as they are restored.
