# sh2a-eps-emu — SH-2A (SH72A0) EPS controller emulator

A research emulator for Renesas **SH72A0 / SH-2A** automotive electric-power-steering controllers. It boots **a firmware
image that you supply** on a strict C SH-2A core with modelled peripherals (INTC, MTU timers, A/D, CAN, SBI, SCI, WDT,
flash/EEPROM, ports, DMA), replays CAN logs you supply, and lets you check a modified build before it is ever flashed.

> The repository contains **no firmware, no calibration tables, no EEPROM/RAM dumps, no manufacturer keys or ciphers and
> no vehicle logs.** Everything of that kind is a run-time input. Use it only on hardware and firmware you own.

## Supported targets

The 2025 Mazda CX-5 has an [experimental boot profile](#2025-mazda-cx-5-boot) in `boot.py`, and the 2022 CX-5 EPS
(R5F72A07, 384 KiB code flash, same boot and app) has flash tooling with a boot-mode and CCP harness in `mazda/flash/`
(see [Code flash reprogramming](#code-flash-reprogramming)). The Mazda3 application has its own harness in `mazda/`.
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
| `sh2a_emu/mazda_companion.py`, `mazda_power.py`, `mazda_plant.py`, `mazda_compare.py` | 2025 Mazda CX-5: companion IC, power stage and motor, closed-loop column, replay comparison |
| `sh2a_emu/flash_model.py` | code flash (user MAT) program/erase model: block map, page state, lock bits, Table 30.25 timing |
| `sh2a_emu/mazda_flash_harness.py`, `stub_driver.py`, `stub_demo.py`, `flash_selftest.py` | CX-5 boot-mode harness (UDS on emulated time, power cycles, external watchdog), stub RAM driver, demo and self-test; see `FLASH_EMU.md` |
| `mazda/` | Mazda3 application (G0H7W21A) harness on the Python backend, see `mazda/README.md` |
| `mazda/flash/` | CX-5 flash tooling: key and cipher from your image, RAM flash driver, update containers and UDS flasher, CCP client, emulator integration runs; see `mazda/flash/README.md` |
| `sh2a_emu/rlog_extract.py` | turn openpilot rlogs into the replay-log pickle (needs an openpilot checkout, `OPENPILOT_DIR`) |
| `tools/boot_probe.py`, `stress_run.py` | boot-only probe per car; chip-level stress run |
| `tests/test_smoke.py` | smoke test, **no firmware needed** |
| `tests/test_spi_gate.py` | request-driven SPI partner for A220 (`family.setup_spi_gate`), **no firmware needed** |

## Quick start
```bash
python3 -m pip install -r requirements.txt
python3 tests/test_smoke.py                   # no firmware required
python3 tests/test_spi_gate.py                # no firmware required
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

With the C backend the profile models the three things the firmware checks before it will run:

- **Companion IC** (`mazda_companion.py`). SBI0 carries a question/answer watchdog, 13 words per 4 ms pass. The
  companion raises PG02 when idle, the MCU arms SBI0 and pulls PG01 low, the companion clocks the frame and keeps
  PG02 low until PG01 is released. The model serves sync, the question sequence, the expected answer, status and
  checksum, and echoes the relay and gate-driver enable requests in its flags byte. It does not compute the
  answers (a signature of the MCU's instruction self-tests): a scratch boot asks each of the 15 questions once and
  records what the firmware replies. `--no-companion` replays the snapshot frame instead.
- **Power stage** (`mazda_power.py`). The bridge voltage on AD1DR16 follows the pre-charge pin, the two relay pins
  and the companion's relay enable, and PE0/PE4 follow the bridge voltage. The firmware's relay test, pre-charge
  checks and gate test pass and it reaches RUN with the PWM pins on. Pre-charge charges to the full supply with a
  98 ms time constant, which reproduces the bench snapshot (11.89 V at the firmware's 192 ms log point, settled at
  13.86 V). The supply is the panda's logged voltage when the extract has it.
- **Motor** (`mazda_power.MotorDrive`). The image drives MTU3/4 like the Honda targets, so the existing PMSM model
  closes its current loop. R = 0.076 ohm and L = 141 uH come from the image: its sensorless back-EMF observer
  (`0x46348`) and its current-PI zero give the same L to 1 %. Flux (6.5 mWb) is fitted to `0x240` byte 1, the
  firmware's own supply-current estimate, on two drives that agree.

Two defaults are set for this target only: the sensor supply ADC (AD1DR17) reads 5 V instead of mid-scale, and SCI1,
a clock-synchronous master, receives an idle line (the firmware used to wait at `0x376F8` until the watchdog fired).
The resolver interrupt conversion is sampled at its own conversion end (`pm_tjb_adcsync`); without that about one
sample in twenty lands on the wrong excitation half.

The data flash holds the vehicle configuration word that selects the LKAS variant. Without `--eeprom` the firmware
runs with LKAS disabled. A dump from another unit of the same model works.

The Python peripheral backend stops earlier at an unmodeled AD1 interrupt conversion.

### 2025 Mazda CX-5 CAN replay

Extract a saved openpilot segment with a checkout that provides `cereal`, then replay the extracted log with your flash
and SRAM dumps.

```bash
export OPENPILOT_DIR=/path/to/openpilot
"$OPENPILOT_DIR/.venv/bin/python" sh2a_emu/rlog_extract.py /path/to/rlog.zst cx5.pkl
python3 sh2a_emu/replay.py cx5.pkl --target mazda-cx5 --img /path/to/cx5_flash.bin \
    --sram-init /path/to/cx5_sram.bin --eeprom /path/to/cx5_dataflash.bin \
    --start 0 --dur 60 --out out/cx5-replay.pkl
python3 sh2a_emu/mazda_compare.py cx5.pkl out/cx5-replay.pkl --from 2
```

Start at the beginning of a drive. The firmware only lets LKAS in after it has seen a zero torque request for 60
passes following its own boot, so a replay that starts while the camera is already steering stays blocked.

Replay uses the C peripheral backend. The SCI1 stand-in repeats the 37 bytes from the snapshot using the emulated SCI
clock. Incoming CAN frames come from recorded bus 0 and its transmit echoes, with the EPS outputs `0x086`,
`0x240`, and `0x241` excluded from CAN RX. Positions within a log batch estimate individual frame times. The
output pickle includes the emulated transmissions, CAN receive counts, and the sources of the modeled sensor inputs.

The sensor model converts changes in logged `0x086` angle to the two excitation-dependent resolver ADC channels.
Logged `0x240` driver torque drives complementary ADC channels and the companion's two ADC bytes, at the firmware's
own scale (`0x4E66 / 2**17` counts per ADC step) and at the middle of each logged count (byte 0 is a floor). Both series are
de-jittered and smoothed first (`--raw-sensors` turns that off): the log has them at CAN resolution with host batch
timestamps, which otherwise puts 12 degree electrical steps on the resolver. The angle is relative to the start of
the replay window, so emulated `0x086` carries a constant offset.

Captures have holes: the panda records nothing for about a second while openpilot takes over. The replay bridges a
hole by continuing each periodic ID at its own period, advancing counter and checksum on `0x242` and `0x243`
(`--no-gap-fill` turns that off). Without it the firmware reports a camera timeout the real EPS did not have.

`mazda_compare.py` pairs each emulated `0x086`, `0x240` and `0x241` frame with the logged one. On the first minute
of three CX-5 drives, with one flash image and another unit's data flash, the firmware latched no fault and entered
and left LKAS within 30 ms of the real EPS:

| signal | correlation | mean abs error (raw counts) |
|---|---|---|
| `0x241` LKAS_EFFECTIVE | 1.000 | 1.2 to 1.7 (LSB 4) |
| `0x241` LKAS_REQUEST echo | 0.998 to 0.999 | 1.9 to 3.9 |
| `0x241` STEER_ANGLE_RATE | 0.989 to 0.999 | 4 to 8 |
| `0x240` STEER_TORQUE_SENSOR | 0.998 to 0.999 | 0.4 to 0.5 |
| `0x240` supply current (byte 1) | 0.981 to 0.998 | 0.01 to 0.17 (LSB 1/8 A) |
| `0x240` SENSOR1 (measured Iq) | 0.994 to 0.998 | 0.1 to 0.3 |
| `0x240` STEER_TORQUE_MOTOR | 0.989 to 0.999 | 14 to 25 |
| `0x086` STEER_ANGLE | 1.000 | constant offset, see above |

Known gaps: the hands-off flag (`0x241` byte 6 bit 3) comes about 3 s late in the one drive that has it. The
detector (`0x4A860`) band-passes the driver torque against 3..15 internal counts, finer than one logged count
(25.6), and the 12 ms log aliases road vibration the EPS filters at full rate, so the log does not carry what it
needs. The companion IC's own fault reactions are not modelled, nor are the relay and discharge time constants
(neither moves PIG in a replay). A 60 s replay takes about 90 s.

### 2025 Mazda CX-5 closed loop (`--plant`)

`--plant` replaces the logged torque and angle with a steering column (`mazda_plant.py`, the mechanics of
`mazda/mz_plant.py`): the torque sensor reads the torsion bar, the resolver reads the column, `0x082` carries the
hand-wheel angle, and the motor torque comes from the PMSM model's q current (`--plant-input command` uses the
firmware's assist + LKAS word `0xFFF850DE` instead). Everything else (speed, camera frames, the other ECUs) is the
log. Driver models: `--driver hold`, `off`, `steps` (torque steps of 1, 2 and 3 Nm both ways), `log` (the logged
torque as hand torque, `--release T` lets go at log time T). `--lkas-request zero` or `T:REQ,...` rewrites the
`0x243` request with a valid checksum.

```bash
python3 sh2a_emu/replay.py cx5.pkl --target mazda-cx5 --img cx5_flash.bin --sram-init cx5_sram.bin \
    --eeprom cx5_dataflash.bin --start 0 --dur 60 --plant --driver steps --lkas-request zero --out steps.pkl
```

The output pickle adds `plant_trace` (4 ms: speed, hand and column angle, torsion, driver and motor torque) and
`plant_fw` (10 ms: LKAS state, hands-off flag and counters, driver torque, assist, assist + LKAS, LKAS torque).
The mechanical and driver parameters are placeholders (`PLANT_<NAME>` overrides them), and one `0x240` count is
taken as 0.1 Nm. Runs at about a quarter of real time.

### Code flash reprogramming

`FLASH_EMU.md` describes the ROM P/E model and the boot-mode harness; `mazda/flash/README.md` the tools and what is
and is not proven. In short: a full UDS flash of the CX-5 EPS and its restore run on the unit's own boot code with
our RAM driver in the emulator, byte for byte; nothing has run on hardware. The security-access secret, the download
byte tables and the CCP key constant are read from your image at run time and are not stored in the repository.

```bash
export SH2A_IMAGE=... SH2A_SRAM_DUMP=... SH2A_EEPROM=...
python3 sh2a_emu/flash_selftest.py
python3 -m pytest -q mazda/flash        # also runs without inputs, on a stand-in image
```

### Replay logs
Pickle produced by `rlog_extract.py`: a dict with `can0`, `sendcan0`, `bus`, `carState`, ... lists (see its docstring).
**Only unpickle files you created** (pickle executes code).

## What is modelled, and what is a stand-in
Modelled from the hardware manual / traced firmware behaviour: core ISA and manual cycle counts, interrupt controller and
priority, MTU/CMT timers, A/D scan + DMA, CAN mailboxes, SBI/SCI, watchdog, data-MAT EEPROM and flash command unit,
ports, reset/power-up sequence. Code flash ROM P/E mode (FCU program/erase commands, block map of the R5F72A07,
lock bits, Table 30.25 timing) when a `flash_model.RomFlash` is attached, as the flash harness does; the external
watchdog on PA5 in the flash harness.
Stand-ins (see `periph.PLACEHOLDERS`, `replay.py` `--standin-*`/`--supply-model`): external SPI "partner" ASIC, analog
front end (constants), supply sequence, motor/inverter (first-order current model), resolver and torque sensor
(driven from logged CAN fields), EEPROM contents (your dump).
The placeholder SPI partner free-runs one 28-word frame per millisecond. Apps that request each frame on a pin (CR-V
A220: PG2) need `family.setup_spi_gate(boot, car)`, or they can join a frame halfway and read shifted data.

## Limits
- Cycle counts are manual best case (no flash wait states / pipeline stalls): timing margins are optimistic.
- Several firmware-trace addresses (state words, fault cells, scheduler PCs) in `replay.py`/`stress_run.py` describe the
  Clarity-family application builds this was developed on; other families need their own.
- Boot of every family is exercised only with images you provide; this repository cannot demonstrate it without them.
- No manufacturer secret, cipher table or key constant is included. `mazda/flash/image_secrets.py` reads them from
  your image at run time; the generic LFSR key algorithm and the CCP key formula are code.

## License
MIT, see `LICENSE`.
