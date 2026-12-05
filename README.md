# sh2a-eps-emu — SH-2A (SH72A0) EPS controller emulator

A research emulator for Renesas **SH72A0 / SH-2A** automotive electric-power-steering controllers. It boots **a firmware
image that you supply** on a strict C SH-2A core with modelled peripherals (INTC, MTU timers, A/D, CAN, SBI, SCI, WDT,
flash/EEPROM, ports, DMA), replays CAN logs you supply, and lets you check a modified build before it is ever flashed.

> The repository contains **no firmware, no calibration tables, no EEPROM/RAM dumps, no manufacturer keys or ciphers and
> no vehicle logs.** Everything of that kind is a run-time input. Use it only on hardware and firmware you own.

## Supported targets

The 2025 Mazda CX-5 has an [experimental boot profile](#2025-mazda-cx-5-boot) in `boot.py`.
The Honda and Acura targets below use the family bench.

| flash | family | vehicle | part number (`CAR` key in `family.py`) |
|---|---|---|---|
| 0x60000 | `civic` | Clarity | `TRW-A020` (`TRW`) |
| 0x60000 | `civic` | Civic | `TBA-A030` (`A030`), `TBA-C020` (`C020`), `TBA-C120` (`C120`), `TEG-A010` (`TEG`, Japan), `TGG-A120` (`TGG`, hatch) |
| 0x60000 | `civic` | Civic 1.5T sedan, automatic, top trim with driver assistance (Asian market) | `TEA-H020` (`H020`) |
| 0x60000 | `civic` | Civic 1.5T sedan, automatic, luxury trim without driver assistance (Asian market) | `TEA-H510` (`H510`) |
| 0x80000 | `crv` | CR-V | `TLA-A040` (`A040`), `TLA-A220` (`A220`) |
| 0x80000 | `crv` | Insight | `TXM-A040` (`TXM`) |
| 0x80000 | `thr` | RDX | `TJB-A220` (`TJB`) |
| 0x80000 | `thr` | Odyssey | `THR-A020` (`THR`) |
| 0x80000 | `thr` | Fit | `T5R-A030` / `T5R-C030` (`T5R`) |
| 0x80000 | `thr` | not identified (non-LKAS EPS) | `T7T-M020` (`T7T`), `T7W-A020` (`T7W`) |

CR-V and Insight run at 100 MHz f(SYS): set `SH2A_XIN_HZ=12500000`.

`sh2a_emu/family.py` holds the loader layouts, the per-car default variant key and the EEPROM key-block offsets.
A collection image whose loader areas are erased gets them from a donor image of the same family (you provide it).

## Layout
| path | what |
|---|---|
| `sh2a_emu/sh2a_core.c`, `sh2a.py` | strict SH-2A interpreter in C + ctypes wrapper (built on first import with `cc`) |
| `sh2a_emu/periph.py`, `periph_core.c` | peripheral models (Python + C fast path); stand-ins are listed in `periph.PLACEHOLDERS` |
| `sh2a_emu/sh72a0_regdb.json` | register address/name/reset-value database (hardware-manual facts) |
| `sh2a_emu/boot.py`, `replay.py`, `timing.py`, `sensors.py` | boot runner; log replay with torque/resolver sensor drivers and frame timing |
| `sh2a_emu/plant.py`, `plant2.py`, `tjb_plant.py`, `tjb_power.py`, `family_current.py` | steering plant, THR-family plant and power-stage models, motor-current models |
| `sh2a_emu/family.py` | per-car image assembly, keyed EEPROM, THR bench |
| `sh2a_emu/rlog_extract.py` | turn openpilot rlogs into the replay-log pickle (needs an openpilot checkout, `OPENPILOT_DIR`) |
| `tools/boot_probe.py`, `stress_run.py` | boot-only probe per car; chip-level stress run |
| `tests/test_smoke.py` | smoke test, **no firmware needed** |

## Quick start
```bash
python3 -m pip install -r requirements.txt
python3 tests/test_smoke.py                   # no firmware required
```
With your own files:
```bash
export SH2A_IMAGE=/path/to/image.bin            # <= 0x80000 bytes, padded with 0xFF
export SH2A_EEPROM=/path/to/eeprom_32k.bin      # data MAT dump H'80100000-H'80107FFF (variant key at 0x5800/0x6800)
export SH2A_SRAM_DUMP=/path/to/sram_64k.bin     # optional: SPI partner frame (offset 0x8880)
export SH2A_ADC_LIVE=/path/to/adc_live.json     # optional: {"AD1:16": 31808, ...} ADC constants (default mid-scale)
python3 sh2a_emu/boot.py --ms 300 --eeprom $SH2A_EEPROM          # boot, report stop reason / interrupts
python3 sh2a_emu/replay.py data/seg.pkl --start 0 --dur 10 --ke 118.5   # needs a replay log (see below)

# family bench (see family.py for the SH2A_IMG_<CAR> / SH2A_LOADER_* / SH2A_DONOR_EEPROM variables)
export SH2A_IMG_C020=... SH2A_LOADER_CIVIC=... SH2A_DONOR_EEPROM=...
python3 tools/boot_probe.py C020 --ms 1500
```
`replay --amap` needs `SH2A_ANGLE_TABLE` (JSON `{"x": [...], "y": [...]}`) taken from your image's own steering-angle
table. Environment reference: `sh2a_emu/paths.py`, `examples/env.sh.example`.

### 2025 Mazda CX-5 boot

```bash
python3 sh2a_emu/boot.py --target mazda-cx5 --img /path/to/cx5_flash.bin \
    --sram-init /path/to/cx5_sram.bin --ms 300
```

Use a complete 384 KiB flash dump. The profile maps it at address zero and starts from the image's reset vectors.
For a cold boot, omit `--sram-init`. With a 48 or 64 KiB SRAM dump, the runner seeds the first 48 KiB at `0xFFF80000`
before executing the reset vector. The supplied 64 KiB capture had a repeated word in its final 16 KiB, so the runner
leaves that window zero-filled.

The Mazda profile uses the SBI0 master stand-in to signal frame readiness on PG02 and clock the 13 words requested by
DMA4. It replays the words from `0xFFF8A826` in the `--sram-init` snapshot, or 13 zero-valued words for a cold boot. The
frame timing uses the generic stand-in's placeholders. `SH2A_SRAM_DUMP` supplies the generic profile's SPI frame.

With one 2025 CX-5 flash/SRAM pair and the default 80 MHz system clock, the C backend completed the startup SBI0 transfer
and refreshed the watchdog again at 32.407 ms. The captured words reached the DMA buffer intact and the firmware
rejected their checksum. Cold and SRAM-seeded runs both reached SCI1 and stopped at the modeled watchdog underflow at
163.479 ms. Use `--no-spi-master` to reproduce the earlier PG02 wait and 162.645 ms underflow with this image.

The SCI1 routine at `0x37680` performs a 37-byte clock-synchronous exchange. In both runs it wrote `0x00` as the first
byte and waited at `0x376F8`–`0x376FC` for `SC1SR.RBFF` before reading `SC1RB`. The snapshot's 37-byte SCI1 receive buffer
at `0xFFF8A8C9` contained only `0xFF`. The SCI1 peer and its timing remain unknown. The Python peripheral backend stops
earlier at an unmodeled AD1 interrupt conversion.

### 2025 Mazda CX-5 CAN replay

Extract a saved openpilot segment with a checkout that provides `cereal`, then replay the extracted log with your flash
and SRAM dumps.

```bash
export OPENPILOT_DIR=/path/to/openpilot
"$OPENPILOT_DIR/.venv/bin/python" sh2a_emu/rlog_extract.py /path/to/rlog.zst cx5.pkl
python3 sh2a_emu/replay.py cx5.pkl --target mazda-cx5 --img /path/to/cx5_flash.bin \
    --sram-init /path/to/cx5_sram.bin --start 10 --dur 30 --out out/cx5-replay.pkl
```

Replay uses the C peripheral backend. The SCI1 stand-in repeats the 37 bytes from the snapshot using the emulated SCI
clock. Incoming CAN frames come from recorded bus 0 and its transmit echoes, with the EPS outputs `0x086`,
`0x240`, and `0x241` excluded from CAN RX. Positions within a log batch estimate individual frame times. The
output pickle includes the emulated transmissions, CAN receive counts, and the sources of the modeled sensor inputs.

The sensor model converts changes in logged `0x086` angle to the two excitation-dependent resolver ADC channels.
Logged `0x240` driver torque drives complementary ADC channels and supplies the matching SBI0 torque bytes. The
angle is relative to the start of the replay window. The SBI0 replay recomputes the last byte so the firmware's
13-word checksum passes. Use `--no-sensors --no-spi-cksum-fix` to reproduce the raw snapshot replay.

The saved logs validate the input model through the firmware's internal angle and driver torque calculations. The
captured SBI0 sequence and self-test data still trigger companion diagnostics. In the tested replays the firmware
published fallback CAN values for angle, angle rate, and torque, and kept steering assist inhibited.

### Replay logs
Pickle produced by `rlog_extract.py`: a dict with `can0`, `sendcan0`, `bus`, `carState`, ... lists (see its docstring).
**Only unpickle files you created** (pickle executes code).

## What is modelled, and what is a stand-in
Modelled from the hardware manual / traced firmware behaviour: core ISA and manual cycle counts, interrupt controller and
priority, MTU/CMT timers, A/D scan + DMA, CAN mailboxes, SBI/SCI, watchdog, data-MAT EEPROM and flash command unit,
ports, reset/power-up sequence.
Stand-ins (see `periph.PLACEHOLDERS`, `replay.py` `--standin-*`/`--supply-model`): external SPI "partner" ASIC, analog
front end (constants), supply sequence, motor/inverter (first-order current model), resolver and torque sensor
(driven from logged CAN fields), EEPROM contents (your dump).

## Limits
- Cycle counts are manual best case (no flash wait states / pipeline stalls): timing margins are optimistic.
- Several firmware-trace addresses (state words, fault cells, scheduler PCs) in `replay.py`/`stress_run.py` describe the
  Clarity-family application builds this was developed on; other families need their own.
- Boot of every family is exercised only with images you provide; this repository cannot demonstrate it without them.
- The payload encoding and security-access algorithms of the manufacturer are not included.

## License
MIT, see `LICENSE`.
