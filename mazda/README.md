# Mazda Skyactiv EPS (SH72A0) app in sh2a_emu

Firmware this was developed against: a 0x60000-byte read of the EPS MCU. ID strings in it:

| where | string | what |
|---|---|---|
| flash 0x008A0 | `G0H7W11B` | boot block |
| flash 0x0A000 | `G0H7W21A` (+ `W20AL` at 0x0A010) | application header (pointer refs 0x5AA8, 0x4759A) |
| flash 0x20800, 0x40954, 0x40960 | `G0H7500B` | calibration / software ID (0x40954/60 referenced at 0x30E4C/50) |
| flash 0xAE1B | `TSH72A0_CCP` | CCP kernel |
| flash 0x43BF8 | `J36AMC_J53` | CCP station / ECU ID (RAM copy `MC_J53` at 0xFFF8B0F4) |
| RAM 0xFFF84C71 | `G0H7S00A` | built at run time (`G0H7` + `S00A` at 0xFFF84C75, length byte 0x0B before it) |

The EPS data flash also holds an 8-character per-unit string next to the config record (RAM mirror 0xFFF87928); it
comes from the car, not the software, so it is not listed. No Mazda service part number (`xxxx-67-88x`) is stored as
text in flash or RAM. No firmware or dumps ship here: bring your own.

    export SH2A_IMAGE=/path/to/eps_flash.bin        # 0x60000 flash image (G0H7W21A)
    export SH2A_SRAM_DUMP=/path/to/eps_sram.bin     # 64 KiB car RAM dump (config mirror for mz_drive)
    export MAZDA_DBC=/path/to/opendbc/dbc/mazda_2017.dbc
    HW=1 PLANT=1 T_REQ=6.5 python3 mazda/mz_drive.py 10 300 80     # unmasked, steering plant: LKAS active, wheel moves

`mz_canfifo.py` adds FIFO-mode CAN to the base CAN model. Run from the repo root:

    python3 mazda/mz_app.py 1.0            # run 1 s, print CAN/DMA/SCI state
    python3 mazda/mz_inject_lkas.py 2.0 300 # op-format CAM_LKAS 0x243 @100 Hz, decode 0x241

What it took (all in the harness, nothing in periph.py):
1. **SBI0 slave + frame line = PG2** (Clarity uses PG01). Init waits for PG2=1 three reads, the DMA4-done
   handler 0x5CEAA waits for PG2=0, flag 0xFFF8A8EE bit0 = SPI transfer busy (spin at 0x5CE32). Clarity's
   placeholder master (`Boot(spi_master=True)`) is moved from ("G",1) to ("G",2). Frame data is Clarity's
   (placeholder); the Mazda DMA counts (DMA4 RX, DMA5 TX) differ, so the content is not meaningful.
2. **SCI1 (H'FFFF6100) clocked-synchronous partner** (SC1MD=0x80): the 37-byte exchange loop at 0x37660
   waits RDRF after every TDR write. Minimal model: TX completes at once, reply 0x00, RDRF set. Peer chip unknown.
3. **AD1 interrupt conversion** (AD1ICEN0=0x10, channel 4) bypassed: strict stop suppressed, conversion
   runs as a normal scan. Not modeled properly.

CAN0 result: TX 0x086, 0x240 STEER_TORQUE, 0x241 STEER_RATE every ~12 ms (MB49-51).
RX mailboxes MB0-18: 0x7DF 0x730 0x6B0 0x49C 0x485 0x40A **0x243** 0x242 0x21C 0x215 0x211 0x202 0x130 0x09F
0x09E **0x082** 0x079 0x078 0x025. Injected 0x243 (op checksum) is accepted and echoed in 0x241 LKAS_REQUEST;
LKAS_BLOCK=1 / LKAS_EFFECTIVE=0 with no other car frames fed (speed etc. still to supply).

## LKAS_BLOCK trace (12-04)

Chain (all RAM, found with write watches; scripts `trace_*.py`):
0x241 byte6 (built 0x218A6-0x218CE: bits5:4 = TRACK, bits3:2 = BLOCK/HANDS_OFF) <- 0xFFF8A044/45 (copy at 0x22DD2)
<- 0xFFF8A19C/9D (0x28744) <- **LKAS state machine struct 0xFFF85BFC**: +0 state, +1 sub, +2 TRACK, +3 BLOCK.

State machine = FUN_0x4ADA8 (called every task tick), states 0-7, init writer 0x4B6F6 (state 0, block 1).
Inputs: +4 = FUN_21670(FUN_2FE00()), +0xA = flags 0xFFF85C61, +0xB = mode 0xFFF85C10, +0xC/+0xF = 0xFFF8504D/4E
(prev values kept at +0xD/+0x10), +0xE = 0xFFF8A0C2. Any state -> **7 (latched; default handler 0x4B1F4 never
leaves)** when flags61 bit3 or bit4 set, or mode 0xFFF85C10 == 2/3. State 7 = BLOCK 1, TRACK 2.

flags61 built at 0x4B528 from the **fault struct 0xFFF81040** (bit3 = OR of masked bytes +0/+2/+3/+4/+6/+7/+8w/
+0xAw/+0xD/+0xEw/+0x12w/+0x14w; bit4/1/2/0 other masks). Fault struct bits set by the generic DTC engine at
0x11F90: DTC record word +0xC = (byte+1)<<4 | bit, set when record status == 2 (confirmed).

Emulator: flags61 = 0x08 at t = 0.050 s -> state 7 at 0.055 s. Confirmed records:
- 0x1c168 (byte7 b4, t 0.048): detector 0x5C0C8 reads word at *0xFFF819B0 = 0xFFF8A822 = SBI0/DMA4 SPI RX buffer
  (partner-chip status). Still confirms with the car's SRAM SPI frame swapped in (fires before frames matter).
- 0x1c08c / 0x1c0a0 (byte2 b2/b3, t 0.232): FUN_1463A ADC plausibility windows 0x200..0x300 on the analog struct
  *0xFFF81980 (= 0xFFF8A578, DMA0 ADC buffer), gated by *0xFFF81984+2 in 0x800..0x1180. Emulator ADC = Clarity values.
- 0x1c1f4 / 0x1c208 (byte4 b5/b0) confirm too but are outside the bit3 masks.

**Car SRAM dumps (eps_sram, eps_up_sram) are ALSO in state 7** (0xFFF85BFC = 07 02 02 01, flags61 0x1D, fault
struct 4e 06 00 00 00 09 ...), so the dumps were taken with LKAS latched off: no healthy reference yet.
So LKAS_BLOCK is NOT caused by missing car CAN frames here; it's the EPS self-diagnosis latching LKAS off.

## LKAS gates, static map (12-04, FUN_4ADA8 + exit checks FUN_4B288 + mode FUN_4B3E2)

States: 0 off/init, 1 armed, 2 wait-cruise, 3 standby, 4 ready, **6 ACTIVE (BLOCK=0, TRACK=0)**, 5 suspend,
7 latched unavailable. Path to active: 0 -> 1 -> (2) -> 3 -> 4 -> 6.

| step | condition (all addresses RAM) | source | car SRAM | emu |
|---|---|---|---|---|
| any -> 7 | flags 0xFFF85C61 b3/b4 (DTC fault struct 0xFFF81040) | self-diag DTCs | 0x1D | 0x08 |
| 0 -> 1 | 0xFFF87D30 b16 set AND **0xFFF8504C in 1..4** (b16 set + 504C outside 1..4 -> **7**) | 504C = (cfg >> 9) & 7, cfg = 0xFFF8AD64 = config record bytes 0xFFF8793A..3C (0x5A marker + sum at 0x793D) | cfg 0x00010200 -> 1 | cfg 0x00FFFFFF -> **7** |
| 1/2 -> 3 | 0xFFF8A0C2 in {1,2} (0 -> wait in 2) | **0x21C CRZ_CTRL byte0 & 7** (RX buf 0xFFF8ABCD, decoder 0x21C16) | 0 | 0 |
| 3 -> 4 | mode 0xFFF85C10 == 1 AND 0xFFF85C48 == 1 | see below | 0 / 0 | 0 / 0 |
| 4 -> 6 | 0xFFF85008 == 0 (and 0xFFF85009 != 1, else 5) | 0xFFF8A1A8 +0xD/+0xE (FUN_231D4 struct, copy 0x4942C) | 1 | 1 |
| 4/5/6 -> 3 or 2 | flags b1/b2/b0, Vbatt 0xFFF8A5F4 outside 0xA00..0x1000 (10-16 V, 1/256 V), 0xFFF8A014 b15 set, 0xFFF8A0C2 == 0, 504E edge into 2/3, 0xFFF85C14 / 5C4C / 5C50 == 1 | | | |

mode 0xFFF85C10 (FUN_4B3E2; once non-zero it holds): needs 0xFFF8A85D b2 set, 0xFFF8A168 == 0 (speed valid),
**speed 0xFFF8A13E >= 20**, fault+0x16 & 0x18 == 0, flags & 0x18 == 0, then **op LKAS_REQUEST raw 0xFFF8A0AA ==
0x800 (zero torque) for 60 ticks -> mode 1 (ready)**. Non-zero request for 60 ticks first -> mode 2 -> state 7 latched.
0xFFF85C48 = 1 after N ticks (cal word 0x56438) in state 3 with **0xFFF85C5C in 100..360** (likely speed, writer 0x4A7B8),
0xFFF85C14 == 0 and FUN_23180 struct bytes 0-2 == 0.

Speed 0xFFF8A138 (FUN_23174): +6 = 0xFFF8A05E * 1311 >> 16 (= /50), clamp 0..600; status 0xFFF8A152 == 3 = valid,
else after 250 ticks substitute 200 and 0xFFF8A168 = 1. Car SRAM: A13E = 200, A168 = 1 -> **speed invalid when the
dump was taken** (bench / not moving), matching its state 7. CAN ID feeding 0xFFF8A05E: OPEN (generic copy code).

op 0x243 decoder 0x481C6..: 0xFFF8A0A8 CTR, A0AA LKAS_REQUEST raw, A0B2 STEERING_ANGLE raw, A0B5 checksum,
A0B8 accepted request, A0BA status.

What blocks the emulator, in order: (1) config record missing -> 504C = 7 -> state 7 at once; (2) placeholder ADC +
SPI-status DTCs -> flags b3; (3) no CRZ_CTRL 0x21C; (4) no speed. op itself only has to send zero torque first.

## Reaching LKAS active (12-05, `mz_drive.py`, `diag_mask_hw_dtcs.py`)

`mz_drive.py` = config mirror (car SRAM 0xFFF87900-0xFFF879FF injected at 0x2618C/0x261A8/0x261CC, after the
fallback BSR 0x26214 refill) + vehicle frames packed from opendbc mazda_2017.dbc + op CAM_LKAS.
Vehicle-side findings:
- **ENGINE_DATA 0x202 byte1 bits1:0 = speed status, must be 3** (0x22628 -> 0xFFF8A060 -> 0xFFF8A152; else 0xFFF8A168=1
  speed invalid). opendbc's RPM (7|16) covers those two bits. SPEED (0.01 kph) -> 0xFFF8A05E.
- CRZ_CTRL 0x21C: MSG_1=1 (byte0 bits2:0 = 1) satisfies 0xFFF8A0C2.
- 0xFFF85C5C = speed in 0.5 kph; LKAS window 100..360 = **50-180 kph** (op minimum 52).
- **0x243 decode** (GBR 0xFFF8A0A8): REQ=(b0&F)<<8|b1, b2 fields (b2>>6, b2>>3&7 -> 0xFFF8A0AD = 0xFFF85008, b2&7),
  b3>>6, **W = (b3&0x3F)<<6 | b4>>2 (hidden 12-bit field, neutral 0x800; op's BIT_1 is its MSB)**, ANG=(b4&3)<<10|b5<<2|b6>>6,
  b6>>4&3, b7 checksum. Validity 0xFFF8A0BA: b7 counter stuck, **b6 checksum bad**, b4 rate/range.
  EPS checksum = ~(ctr+hi+lo+b2+((b3>>6)&3)<<4+W+(W>>8&0xF)+(ANG>>6)+((ANG&0x3F)<<2|(b6>>4&3))) & 0xFF.
  **op's formula equals this only with BIT_1=1** (op copies it from the camera; real camera frame b3=0x60). With
  BIT_1=0 the checksum fails -> 0xFFF8A0BA b6 -> 0xFFF85008 stuck 1 -> state 4 never reaches 6.
- op must send zero torque until mode 0xFFF85C10 = 1 (60 ticks at 0x800 with speed >= 20 i.e. 10 kph).

Result with the hardware-DTC flags masked (diagnostic): 0 -> 1 -> 3 (0.16 s) -> mode 1 (0.95 s) -> 4 (6.0 s, after
speed rate-limits up into the window and 5C48's cal delay) -> **6 ACTIVE at 6.01 s: 0x241 BLOCK=0 TRACK=0**.
LKAS_EFFECTIVE stayed 0 after REQ 300 in that run: see the torque path below (needs camera 0x485).
Unmasked, state 7 still latches at 0.05 s from the placeholder SPI/ADC DTCs (hardware models, not vehicle data).

## LKAS torque path (12-05, `trace_lkas_torque.py`, `trace_torque_paths.py`, `MASK_5C12=1 diag_mask_hw_dtcs.py`)

0x241 LKAS_EFFECTIVE (12-bit, 0x800 neutral) = 0xFFF8A042 << 2, built at 0x22D86:
`A042 = clamp(0..1023, (A19A * 5912 >> 15) + 512)`, **forced to 512 when 0xFFF8A19F != 0**.
- 0xFFF8A19A = -word 0xFFF85038 (copy fn 0x286E2, +0x16); 0xFFF8A19F = 0xFFF85C12 (+0x1B).
- 0xFFF85C12 (0x4B674..0x4B6F4) = 1 when any masked bit of the fault struct 0xFFF81040 is set. In the emulator the
  placeholder SPI/ADC faults keep it 1 (2613 of 2617 evaluations), so EFF reads neutral even with torque flowing.

0xFFF85038 = torque command, computed at 250 Hz by FUN_4A3D8 (state 6) or cleared by 0x48720 (other states):
`5038 = clamp(+-cal 0x56624 = 485, FUN_366B8(...) >> 15 + ...)`. Its inputs are each scaled by the
**authority gain 0xFFF85052** (`x * gain >> 10`). op's request enters as 0xFFF85062 (REQ 300 -> -1292, REQ 80 -> -439).
Gain ramp FUN_4A2AC/FUN_4A216 (struct 0xFFF85050): mode 0xFFF85051 0 = gain 0, 1 = ramp to 1024 (~2 s from 0),
2 = hold 1024, 3 = ramp down. It only ramps up when **enable 0xFFF8505A != 0**.
- 505A <- 0xFFF85138 (0x48FA8) <- 0xFFF8A1C4 (0x48BCC, FUN_231D4 struct +0x1C) <- set at 0x240F0:
  if 0xFFF8A014 bit 15 (battery >= 0x680 for 25 ticks; FUN_21670 returns 1 when SET):
  **0xFFF8A0BE == 3 -> enable 1; == 2 -> 0; else hold**.
- **0xFFF8A0BE = (0x485 byte2 >> 1) & 7** (0x21B92, on each new 0x485 into buffer 0xFFF8AB48). 0x485 =
  opendbc **CAM_SETTINGS** (camera): bits 17..19 = ILKAS_NTERVENTION_ON2 (17), BIT3 (18), unnamed (19). Value 3 = both
  set. Upstream panda forwards the camera's 0x485 to the EPS (only 0x243/0x440 are blocked), so a real car has it.
  The bench SRAM dump has an empty 0x485 buffer (no camera), A0BE = 0 and gain 0, consistent.
  Without 0x485 the EPS reaches state 6 (BLOCK=0, TRACK=0) yet applies **no** torque: 5038 = 0 forever.

`mz_drive.py` now sends CAM_SETTINGS every 100 ms (period assumed), env `CAM_LKAS` (default 3, -1 = off).
Results (hw DTC flags masked, REQ from 6.5 s, 80 kph):
- enable latches at 0.16 s (state 3); ramp starts at state 6 (6.01 s); gain 1024 by ~8.5 s.
- REQ 300: 5038 saturates at -485 (cal clamp) -> A042 0x257 -> **0x241 LKAS_EFF +348** (with MASK_5C12=1).
- REQ 80: 5038 -165 -> A042 0x21D -> **LKAS_EFF +116**. Not proportional to REQ: an offset or another term is in 5062 (OPEN).
- Without MASK_5C12 the same runs show EFF 0 because of 0xFFF8A19F, although 5038/A19A are identical.

## Hardware models: unmasked LKAS active (12-05, `mz_hw.py`, `HW=1 mz_drive.py`)

Without `diag_mask_hw_dtcs.py`, `HW=1 T_REQ=6.5 mz_drive.py 10 300 80` has no
hardware DTCs and **reaches state 6 at 6.01 s with 0x241 LKAS_EFF ramping 8/12 ms to ~348 for REQ 300**. Remaining
confirmed records: 0x1c1f4/0x1c208 only (fault byte 4 = 0x21, outside every 5C12 mask).
Note: the car SRAM dump was taken **faulted** (state 7, 5C12 = 1, relay off), so it is not a healthy power-stage reference.

What `mz_hw.install` models (all harness-side, `emu/` and `periph.py` untouched):
- **Static ADC**: car AD0/AD1 values, with AD1 ch4/ch5 indexed by TIOC0A. Clarity defaults tripped the phase-sum window (0x1c03c).
- **Main relay** = PG11 (FUN_30B20, A85D b6). When on: AD1 ch17 (relay output) = 0xCF60, AD0 ch3/ch5 (torque
  sensor main/sub, powered from the rail) = 0x7E60 each at zero torque (V3 + V5 = V17 +- 114, each in [77, 0x500-77]),
  SPI partner RX b10/b11 = its own torque-sensor
  reading (cross-check 0x5C1AC).
- **DC link** AD1 ch16 -> A5EE (1/256 V, inference). Precharge via PC9 (tau 150 ms to 12.6 V), discharge via PG12
  (tau 20 ms), slow leak otherwise. The manager FUN_34B0C sequence:
  - 0x30900 pulses PC9.
  - Discharge test, sub-state B0B2: state 1 = PG12 + PD7 on, state 2 = off. Each needs A5EE <= 0x580 for 12 calls, else
    fault 0x52.
  - FUN_307D8 turns PC9 on.
  - FUN_129CC then needs > 0x400 and steady FUN_12AA0 needs > 0x700, else fault 0x57.
  - Constant link values fail one way or the other.
- **SPI partner (SBI0, frame line PG2)**: 16 us words + 200 us lead + a frame-hold.
  - With instant words the placeholder frame finished (ISR busy clear 0x5CF24) before start routine 0x5CDA0 set busy
    0x5CE04. 0x5CE32 then spun until the WDT reset at 1.66 s.
  - Slow words alone misaligned frames (0x1c4c4.., 0x1c488). The hold re-anchors frame start while the slave is disabled.
  - Separately, the PGR fast-path cache for PG2 now expires at the master's next edge.
- **CAN RX** (19 mailboxes: 7DF 730 6B0 49C 485 40A 243 242 21C 215 211 202 130 09F 09E 082 079 078 025). Without them
  you get 250-tick timeouts (A0D0 -> A14C DTCs). `mz_drive` sends `RX_OTHER` every 20 ms. Content checks:
  - STEER 0x082: counter + checksum.
  - 0x079 b0>>6 in {1,3}.
  - 0x09E b0>>6 == 3 (else 0x1cadc).
  - 0x242 CAM_LANETRACK: counter + checksum (else 0x1ca64/78 -> state 7).
  - **0x40A must be absent**: 50 receptions -> 0x1c758 -> flags61 b2.

### Hands-off exit (stock behaviour)
Unmasked state 6 drops to **3 at 8.15 s (TRACK 1, BLOCK 2)**, about 2.1 s after engage, and EFF ramps down:
- FUN_4B288 branch 0x4B37C fires on **0xFFF85C14 == 1**.
- 5C14 is written at 0x4AB7E by FUN_4A79C, a hands-off detector with three counters (0..2500, trip 2000, cal 0x56400..):
  - Inputs: speed >= 100 (GBR+0x60), plus the history of 0xFFF8500A = filter(0xFFF84284).
  - 0xFFF84284 is the driver-torque word, built at 0x29180 from the 5-sample ring of AD0 ch3/ch5 (0x28E76 ->
    0xFFF8A7FA..), the torque sensor.
  - So it is an ordinary torque-based hands-off timer. 0xFFF8500E (rate modifier) = -CAM_LANETRACK
    LANE_CURVE (0x23046, +-1339); a zero byte 3 saturates it at -1339 (neutral b3 ~0x80; untested).
- Static equal ch3/ch5 means "no hands". `HANDS=256` adds a +-256-count antisymmetric 2 Hz wobble to ch3/ch5, which
  keeps state 6 to 10 s with EFF ~348 and no faults.
- `HANDS=` was a stand-in; `PLANT=1` (below) replaces it. Correction 12-05: ch3/ch5 were first read as H-bridge
  terminal voltages and the detector as back-EMF based; perturbation shows they are the torque sensor.

## Motor plant (12-05, `mz_plant.py`, `PLANT=1`)

Signals, found by perturbation (RAM snapshot diffs, deterministic runs) rather than by assumption:
- **Torque sensor** = AD0 ch3/ch5 (above). Not AD1 ch24/ch31: those are thermistors (A620/A622 = table lookup at
  0x304A8, clamp -3200..12800); ch28 -> A5F2, AD0 ch4 = battery (A5F4).
- **Motor resolver** = AD1 ch4/ch5 (excited by TIOC0A). A sin/cos sweep gives a clean wrapping angle 0xFFF8A590 =
  0x8000 - theta_r*65536/360, constant magnitude 0xFFF8A58A = 2340, no faults at any angle. Car dump: theta_r = 39.2 deg.
- **Motor command** = 0xFFF850DA (s16), the only word that changes with both LKAS (REQ 300 -> -358, then the gain ramp
  to the -485 clamp) and driver torque (assist +17 for +156 at 80 kph).
- **0x241 STEER_ANGLE_RATE** comes from the resolver (unchanged with 0x082 frozen, doubles with resolver gearing).
- SCI1 is a RAM monitor (TX = RAM bytes at 0xFFF83000 + addresses from the RX bytes), not a sensor; the SBI0 partner
  is the Q&A watchdog.

Model (torque level, no inverter electrics; units 1/256 Nm at the column for fw torque and command, ASSUMED):
hand wheel J_h, torsion bar k_tb (115 Nm/rad), column + reflected motor J_p, aligning k0 + k2 v^2, viscous and
Coulomb friction (implicit). Input = 0xFFF850DA, sampled per advance. Outputs: ch3/ch5 = rail +- torsion-bar torque,
AD1 ch4/ch5 = resolver at theta_r = 39.2 + RES_SIGN * G * column angle, 0x082 STEER_ANGLE = -hand angle every 10 ms.
G = 120 and RES_SIGN = -1 are CALIBRATED: 0x241 then equals the hand-wheel rate in opendbc units and sign (it read
1/7.5 of it, inverted, at G = 16). Every parameter can be overridden with `PLANT_<NAME>` (see the module docstring).
Driver: `DRIVER=hold` (hand impedance holding 0 + 0.08 Nm tremor) or `DRIVER=off`.

Results, unmasked, 80 kph, REQ from 6.5 s:
| scenario | result |
|---|---|
| hold, REQ 300 | state 6 at 6.01 s; wheel to 5.7 deg left, driver resists 0.84 Nm, command -446 (LKAS -485 + assist +37); no faults |
| off, REQ 300 | wheel to 11 deg; stock hands-off exit at 9.01 s (BLOCK 2), EFF ramps down, wheel returns |
| hold, REQ 0 | state 6 held to 20 s (tremor keeps the hands-off detector quiet) |
| 0x241 rate vs plant | equal within ~0.5 deg/s, same sign |

Limits: mechanical and driver parameters are placeholders (no car log fitted); phase currents (AD0 ch0-2) stay at the
standstill values, so the firmware's current loop never sees current; gear ratio vs resolver pole pairs is only known as
their product. A car route with STEER/STEER_RATE/STEER_TORQUE logged would let `plant_fit`-style fitting replace them.
