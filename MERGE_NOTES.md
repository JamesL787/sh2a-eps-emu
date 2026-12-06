# Notes for the `mazda` branch maintainers

This branch brings the 2025/2022 Mazda CX-5 line (boot profile, replay, companion IC, power stage, closed-loop column,
and the code-flash work) onto `mazda`, merged with the Mazda3 harness in `mazda/`. It overlaps open PR #1
(yummydirtx `mazda-cx5-boot`): the CX-5 boot and replay commits at the start of this branch are that PR's, and the
companion/power/motor commits were merged into that branch earlier. If PR #1 lands first, the shared commits drop out
of this diff.

## 1. The merge

| from `mazda` | result |
|---|---|
| `mazda/` (README, `mz_app`, `mz_canfifo`, `mz_drive`, `mz_hw`, `mz_plant`, `mz_inject_lkas`, `diag_*`, `trace_*`, `compare_gates_car_vs_emu`) | taken unchanged |
| `periph.py` MTU CCLR=3/7 synchronous clearing (`MTUChannel._sync_period`) | taken; now also in the C backend (below) |
| `periph.py` CAN CTLR/STR byte access | the CX-5 line had the same fix written differently; kept that one. Byte and word access behave identically |
| `periph.py` `live_spi_frame()` reading a file under the home directory, `ADC_LIVE` hard-coded | not taken: back to the `SH2A_SRAM_DUMP` / `SH2A_ADC_LIVE` inputs, so it runs on any machine. With `SH2A_ADC_LIVE` unset the `mz_drive` log is byte-identical to the hard-coded constants |

The CX-5 support lives in `sh2a_emu/` (C backend), the Mazda3 harness in `mazda/` (Python backend, `mz_canfifo` sets
`periph.C_PERIPH = False`). Neither imports the other.

## 2. Emulator changes on top of the merge

- **MTU** (`periph_core.c`, `periph.py`): CCLR=3/7 synchronous clearing outside the MT0 carrier group is ported to
  the C backend (your `_sync_period`), with a test that runs both backends. Both backends also keep the carrier-law
  count of channels that one TSTR write stops together with MT0; before, they advanced those channels on their own
  after MT0 stopped and hit "not modeled" stops. Mazda's CCP flash kernel does exactly that write in its timer init.
- **Code flash** (`flash_model.py`, FCU in `periph.py`, `sh2a_set_block` in the core): ROM P/E mode with the
  R5F72A07 block map, page state, lock bits and Table 30.25 timing, active only when a `RomFlash` is attached.
  Without one, FENTRY0=1 stays a strict stop, so `mazda/` scripts and replays are unchanged.
- **Flash harness** (`mazda_flash_harness.py`): boots the CX-5 image with power cycles, the external watchdog on
  PA5, UDS on emulated time, and a stub RAM driver. Its `Transport.recv` deadline uses the same 1e-12 s tolerance as
  `advance_to` (it could spin with time frozen).

Regression: `tests/test_smoke.py` passes. A 30 s CX-5 replay (stock image, another unit's data flash) gives 7699 TX
frames identical in time, mailbox and bytes, and identical final RAM, to the same replay before any of these
changes. Your Mazda3 run `HW=1 PLANT=1 T_REQ=6.5 mz_drive.py 10 300 80` reaches state 6 at 6.01 s with LKAS_EFF 348
and command -446, as in your README.

## 3. Two models of the same hardware

Each stays under its own entry point. Which is closer to the board, with the evidence:

| hardware | CX-5 (`sh2a_emu/`, C backend) | Mazda3 (`mazda/`, Python) | closer to the board |
|---|---|---|---|
| SBI0 partner = Q&A watchdog | `mazda_companion.py`: companion raises PG02 when idle, MCU arms SBI0 then pulls PG01 low (0x5CDA0..0x5CE1A), companion clocks only then; flags byte echoes relay/gate requests | `mz_hw.QAPartner`: free-running master on PG2 with frame timing workarounds | CX-5: the request handshake is read from the firmware and removes the need for the timing workarounds |
| Q&A answers | learned from a scratch boot | computed from the image (0x5B124 list, 0x5D65C) | Mazda3: independent of the MCU under test, so it would catch a broken self-test. Worth porting to the CX-5 |
| torque sensor AD0DR3/5 | `0x8000 -+ delta`, sensor supply AD1DR17 = 5 V | `0x7E60 +- d` from the relay rail | same firmware scale; the rail vs 5 V reading of AD1DR17 is open. CX-5 replay matches logged 0x240 at corr 0.998-0.999 |
| motor currents AD0DR0-2 | PMSM model, R/L from the image's observer | standstill constants | CX-5 |
| relay / DC link | PA3 pre-charge, relay = PD7 + PG12 + companion request, pre-charge tau 98 ms fitted to a bench snapshot | PC9 pre-charge, PG11 relay, PG12 + PD7 = discharge | both pass their firmware's power-up test; the pin readings come from different images and need the board |
| CAN FIFO | mailboxes in FIFO mode with RFCR.RFE=0; RFE=1 strict-stops | full RX and TX FIFO (Python) | Mazda3 is more complete; the CX-5 never enables the FIFOs |
| AD1 interrupt conversion | sampled at its own conversion end | converted with every scan | CX-5 (one sample in twenty lands on the wrong excitation half otherwise) |
| column plant | `mazda_plant.ColumnPlant` | `mz_plant.Plant` | same mechanics; CX-5 drives the motor from the PMSM q current |

## 4. Addresses the plant touches, Mazda3 vs CX-5 (KSD5)

| role | Mazda3 | KSD5 |
|---|---|---|
| driver torque word | 0xFFF84284 | 0xFFF84284, same scale and sign |
| motor command (assist + LKAS) | 0xFFF850DA | 0xFFF850DE (assist alone 0xFFF850DC) |
| LKAS torque | 0xFFF85038, clamp +-485 | 0xFFF85038 before buzz, 0xFFF8503C final, +-2208 |
| LKAS state block | 0xFFF85BFC | 0xFFF85C20, same layout |
| hands-off flag | 0xFFF85C14 (state 6 -> 3) | 0xFFF85C38 (sets BLOCK=2 only, state stays 6) |
| resolver gearing | G = 120, calibrated to 0x241 | 101.67 from the firmware's conversion at 0x2928A |
| 0x082 STEER checksum | `~(((W & 0x7F00) >> 8) + W + (b5 & 0xF))` | `~(((W >> 8) & 0x7F) + (W & 0xFF) + (b5 >> 4))` |

## 5. Corrections and additions for `mazda/README.md`

- **0x082 checksum.** On 4000 logged CX-5 frames our form matches 4000/4000, the README's form 249/4000. The Mazda3
  frames you injected have a zero low nibble in b5 and the counter in the high nibble, which is why both forms
  passed there. Either the two apps differ or 0x3D186 was misread; worth checking against a Mazda3 log.
- **Resets after `10 02`.** The application does not reset itself: it writes 0xAA551002 to data flash 0x6000, stops
  toggling PA5, and the external watchdog IC resets the MCU (about 116 ms plus the IC's timeout); the boot then
  answers `50 02`. Without an external-watchdog model the app never resets after `10 02` or `11 01`.
- **Part.** "A 0x60000-byte read of the EPS MCU" is the whole code flash: the CX-5 part is the R5F72A07 with
  384 KiB (0x00000-0x5FFFF), five 64 KiB blocks above eight 8 KiB ones. There is no 0x60000-0x7FFFF.
- **Clocks.** f(SYS) 80 MHz. The boot runs f(PBA) = 10 MHz and notifies the FCU with PBAN 0x0A; the application and
  the CCP kernel run 40 MHz with PBAN 0x28. Anything that programs flash or times peripherals has to use its own
  context's value.
- **Hands-off.** On the Mazda3 the flag ends state 6; on KSD5 it only sets BLOCK=2, with a minimum speed of 8 km/h.
- **LKAS window.** KSD5 engages from 2 to 360 (1-180 km/h) and drops out below 1, so there is no 45 km/h lockout.

## 6. What this branch does not settle

- Plant mechanics and driver parameters are placeholders (yours, unchanged).
- The pin assignments where the two lines disagree (section 3) need the board.
- The flash tooling (`mazda/flash/README.md`) has run in the emulator only.
