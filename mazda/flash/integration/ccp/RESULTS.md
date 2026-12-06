# CCP route against the real code in the emulator: results (2026-12-05)

Emulator only. Nothing was sent to an ECU, panda or CAN device. Tags: **[tested]** = observed by running the real
image (boot + app + kernel) in the strict emulator, **[read]** = our disassembly, **[inferred]** = reasoning.

These runs used a CX-5 2022 image (sha a7cb3861...) and two targets of our own that are not in this repository: a
plain one changing blocks 0x10000, 0x30000 and 0x50000 (sha 2838bc3c...) and its sum-neutral form (03db51fa...).
The scripts now take the image from `SH2A_IMAGE` and the target from `MAZDA_TARGET_IMAGE`, or build one with
`ccp_emu.target()`. The client fixes found here are applied in `../../ccp/`.

Run from this directory (`python3 <script>`) with `SH2A_IMAGE`, `SH2A_SRAM_DUMP` and `SH2A_EEPROM` set. Every script
prints, or writes JSON next to it, the output quoted below. Outputs (`work/`, `*.json`, `*.out`) are not committed.

| file | what |
|---|---|
| `ccp_emu.py` | glue: harness, Transport (rx 0x6B1), `Raw` CCP framing, `target()`, client factory |
| `probe_harness.py` | `ProbeHarness(FlashHarness)` subclass: PC probes with timestamps, `Sampler` (PA5, WDT reloads, FENTRYR, RAM) |
| `step1_reads.py`, `step1b_dflash.py` | step 1 (`step1.out`, `step1b.out`) |
| `step23_entry.py`, `step3_handover.py`, `step3_race.py`, `step3_gate.py`, `step3_prog0.py` | steps 2-3 (`*.out`, `step3_trace_8.pkl`) |
| `step4_e2e.py` | step 4, client end to end (`step4_*.json`, `step4_*.log`, `work/result_*.bin`) |
| `step7_quirks.py`, `step7_guard_alias.py` | step 7 (`step7_quirks.json`, `step7_guard_alias_{before,after}.out`) |
| `step6_cut.py` | step 6 driver, **not completed** (see step 6) |

## Emulator gap found here, now fixed in the emulator

The kernel's timer init (0xA8C8) writes MT01234STR 0xFFFF8280 = 0 and MTU2S TSTR 0xFFFF9280 = 0 while MTU2/3/4 follow
the MT0 carrier. The MTU model advanced those channels on their own once MT0 had stopped in the same write and stopped
on modes it does not model ("MT2 CCLR=3 synchronous clearing not modeled", then MD=13 for MT3). The runs below used a
harness work-around at that point. `sh2a_emu/periph.py` and `periph_core.c` now keep the carrier-law counts of
channels stopped together with MT0, with a smoke test, and the work-around is gone. Rerun without it: the
sum-neutral flash lands byte-identical (step 4, last row). The kernel uses only MTU1 afterwards (restarted by itself
at 0xA928) [read].

## Step 1. CCP bring-up and reads against the running app: PASS

```
01 01 11 17 -> ff 00 01 fe 11 17 00 00  (3.25 ms)
1b 02 02 01 -> ff 00 02 02 01 ..          CCP 2.1
17 03 ..    -> ff 00 03 08 00 43 41 86    id_len 8 (NOT 6), avail 0x43, prot 0x41; id = "MC_J53  "
```
One CRO per 4 ms main-loop pass: a sequential UPLOAD read runs at 1.25 KB/s (0x1000 bytes in 3.28 s) [tested].

Alias [tested, confirms CCP_ROUTE 1.1 / 6]:
- SET_MTA 0 + sequential UPLOAD 0x1000: equals the image. SET_MTA 0xFC00 + 0x800 sequential across 0x10000: equals
  the image (true 0x10000 bytes). Sequential UPLOAD does not translate.
- CAL locked: SET_MTA 0x10000 / 0x2A000 / 0x3F000 read back MTA0 0x50000 / 0x5A000 / 0x5F000 and the bytes are
  0x5xxxx's. SHORT_UP 0x12340 and 0x3ABC0 also return the 0x5xxxx alias.
- SET_MTA 0x5FC00 / 0x5FC04 / 0x5FDEC -> MTA0 = RAM pointers 0xFFF84C48 / 0xFFF84C4A / 0xFFF87E38 (the table word).
- After CAL unlock: SET_MTA 0x10000 / 0x2A000 read back unchanged and read true bytes; 0x5FC00 still -> RAM.

Data flash 0x80100000 [tested]: readable through app UPLOAD, equal to the live emulated data flash, two passes equal,
**but only while the app's NVM manager is idle**. While it is in EEPROM P/E mode (FENTRYR 0x0080) CPU reads return the
FSTATR0 value (0x00 / 0x80), not data: at t = 1 s a read of 0x80100000 returned all zeros. In the emulator NVM P/E
intervals run from boot to 6.9 s (66 intervals, 4-71 ms each). A data-flash dump must be two passes, compared per
block, taken well after start-up; any differing block is re-read.

Code flash 0x60000+ [tested]: app UPLOAD has no range check (the read at 0x60000 is issued by pc 0x39B2E); the emulator
stops ("unmapped read 0x60000"). The MCU is the R5F72A07 (384 KB), so there is no 0x60000-0x7FFFF region.

## Step 2. Seed/key unlock: PASS [tested]

Client `ccp_key` accepted for CAL (0x01) and PGM (0x40). Wrong key -> `FF 35` and a new seed. After unlock GET_SEED
returns status 0 (seed bytes still present). UNLOCK reply byte 3 = cumulative mask (0x01, then 0x41). RAM 0xFFF8029D =
0x41, 0xFFF84C5A = 0x55AA after CAL unlock. Client `Ccp.unlock` True for both.

## Step 3. Kernel entry: PASS, with one watchdog finding

Trace of CLEAR_MEMORY at MTA0 0x10000, t = 8.23 s, 0.1 ms sampling (`step3.out`), times after the frame is on the bus:

| ms | event |
|---|---|
| 3.65 | app dispatcher takes the CRO; NVM record 0x18 queued (0x24D7A); no DTO (accepted) |
| 3.68 | 0xFFF80000 = 0x10 (CRO buffer) |
| 115.6 / 119.6 / 123.6 | last app TX of 0x240 / 0x241 / 0x086 |
| **123.71** | NVM write-complete callback 0x25100(2) -> 0x3A38C -> **0x88B2**: NVM latency ~120 ms = ~30 passes |
| 123.71-123.85 | sys_init, periph_init, port_init, section copy, CAN init (0x6B0/0x6B1), wdt init, rk_entry, rk_main, flash_init |
| 124.03 | kernel dispatches the CRO buffer: CLEAR_MEMORY -> `flash_erase_block(0x10000)` |
| 124.13-524.40 | erase 0x10000+0x10000 (400 ms, typ timing) |
| 524.40 | first kernel DTO `ff 00 77 00 ..` |

- First act is the erase at MTA0 [tested]. Data flash 0x80107000 = "FlashReq" afterwards.
- Motor outputs: in this emulated state (no vehicle CAN) the bridge is never powered (PIG 0 V, 0xFFF8A85D = 0x05, PWM
  bit 0x80 clear) and 0xFFF8A88E = 0x55 already has bit6 set before CLEAR_MEMORY, so the PWM-off write is not observable
  here. CAN TX of 0x086/0x240/0x241 stops at the hand-over; afterwards only DTOs [tested].
- **Watchdogs during entry and erase [tested]**: PA5 edges every 4 ms in the app, the longest gap is 4.8 ms at the
  hand-over (120.38 -> 125.18 ms), then every 1.0 ms in the kernel (max gap 1.10 ms over 4 s, including the 400 ms
  erase). Internal WDT reloaded at least every 4.01 ms (WDTCR0 0xDE, period 131 ms). Margins: 20 ms ext watchdog
  4.2x, 50 ms 10x, 200 ms 42x. No reset in any run.
- **Watchdog finding, PROGRAM size 0 [tested + read]**: the end-of-session command erases the **whole 2 KB data-flash
  block 0x80107000-0x801077FF** (`20 D0` at 0xAD3A) and polls FRDY with no watchdog service (0xACF0-0xAD4C). PA5 stops
  for **70.5 ms** (typ erase). With 20 ms and 50 ms external-watchdog timeouts the harness resets the MCU in the middle
  of a data-flash erase (FlashEmuError: data-flash indeterminate is not modelled); only 200 ms survives (second DTO at
  70.44 ms). Block 0x7000 holds only the "FlashReq" record (the app's own record write had already erased the
  block's other 1989 bytes). Without PROGRAM 0, "FlashReq" stays and the app boots and runs normally [tested:
  step4 `_noend` runs]. **Recommendation: do not send PROGRAM 0; make `end_session=False` the default.**
- Gate 0xFFF8A85D bit1 [tested]: clear (0x05) in the emulated no-vehicle-CAN state; set (0xFE) at the end of all three
  drive replays (stock29, stock2a, op279: bridge powered). Forced set -> app answers `FF 33` (a DTO on refusal). The
  real vehicle state in which it clears (IG on, engine off?) is still unknown: ladder step 4 must read it.
- **Race entry [tested]**: client `race_entry=True, race_only=True` at RACE_DELAY 6 ms: app answers TEST at once, the
  kernel re-dispatches the TEST from 0xFFF80000 116 ms later, nothing erased, flash unchanged, EXCHANGE_ID len 10,
  BUILD_CHKSUM(0x10000, 64 KB) = 0x22D4 = stock. The NVM latency (~120 ms, ~30 passes) is 10x the 3 passes the route
  needs, so the race window is wide in the emulator. On hardware the latency depends on real data-flash timing and on
  other pending NVM records [inferred].
- Kernel FCU status 0xFFFFA900 = 0x80, kernel UPLOAD of data flash = live contents [tested].

### Companion IC (SBI0 Q&A watchdog): separate risk from PA5

- The SBI0 partner is the question/answer watchdog (`origin/mazda:mazda/README.md`, `mz_hw.py` QAPartner; CX-5
  `mazda_companion.py`): partner is SPI master, one 13-byte exchange per 4 ms pass, the MCU must answer each question
  with an image-dependent signature; the MCU's TX also carries the relay-enable (byte 2 bit 3) and gate-driver-enable
  (bit 4) requests [read].
- **Neither the kernel (0x8000-0xBFFF) nor the boot (0x0-0x7FFF) has any access to SBI0 (0xFF62xxxx)** [read: 0
  references each; the app has them, e.g. 0x5CDF6]. The kernel masks interrupts and `port_init` rewrites the port
  function registers, so from the hand-over on the companion sees no answers.
- Nothing in the code or the emulator authors' notes says how the companion reacts to silence (relay/gate drop only,
  or MCU reset, and after how long). The emulator's companion model never resets anything, so the emulator cannot
  answer it [inferred].
- Evidence it does not reset: the boot never answers Q&A either, yet runs indefinitely in its default session and
  Mazda's own IDS reflash runs in it for minutes [read/inferred]. Counter-point: the boot starts after a reset, when
  the companion may not yet be armed; the kernel starts with the Q&A armed by the app. The app resets itself by
  stopping PA5, not by stopping Q&A answers, which weakly suggests Q&A loss alone is not the reset path [inferred].
- Consequence: the race entry (ladder step 7) is the first non-destructive hardware test of exactly this risk. Hold it
  60 s as planned; if the kernel goes silent, the companion resets it.

## Step 4. Client end to end against the real app + kernel: PASS

All: `--timing typ`, FCU model strict, boot block untouched, flash byte-identical to the target, then power cycle ->
app runs (0x086/0x240/0x241 239 frames each in 3 s), CCP CONNECT and EXCHANGE_ID answer, image checks all true.

| run | erased | pages | CROs | emulated time | sha256 of result |
|---|---|---|---|---|---|
| sum-neutral, ext WDT 200 ms, with PROGRAM 0 | 0x10000, 0x50000 | 385 | 21 223 | 10.1 s | 03db51fa... |
| sum-neutral, ext WDT 50 ms, no PROGRAM 0 (client before guard fix) | 0x10000, 0x50000 | 385 | 21 222 | 10.0 s | 03db51fa... |
| **sum-neutral, ext WDT 50 ms, no PROGRAM 0, final patched client** | 0x10000, 0x50000 | 385 | 21 222 | 10.0 s | 03db51fa... |
| plain (3 blocks), ext WDT 50 ms, no PROGRAM 0 | 0x10000, 0x30000, 0x50000 | 641 | 34 261 | 14.9 s | 2838bc3c... |
| sum-neutral form of `ccp_emu.target()`, emulator MTU fix, **no harness work-around**, no PROGRAM 0 | 0x10000, 0x50000 | 385 | 20 152 | 7.8 s | 31b6ab9e... (equals the target) |

The CRO count equals the dry run's 21 223. Emulated time assumes zero host latency (CAN frame times only); on a panda
add the per-exchange round trip (CCP_ROUTE 4.4).

Compensation words [tested]: `replay.py` of a 181 s drive with the sum-neutral vs the plain target (direct load): 45 449 TX frames each, **identical in time and payload on all three ids**, final RAM identical (0 bytes differ).
F188 is not in the cyclic TX, so nothing had to be excluded.

## Step 5. kernel_model.py vs the real code

| # | model said | real code [tested] | action |
|---|---|---|---|
| 1 | app EXCHANGE_ID id_len 6 | **8** ("MC_J53  ") | **client bug: `_identify` raised FatalStop "unknown CCP slave" against the real app.** Fixed (app = id_len 8 and avail 0x43); model fixed |
| 2 | NVM latency 3 passes (12 ms) | 123.7 ms (~30 passes) | model default 31 |
| 3 | kernel init 15 ms | 0x88B2 -> first dispatch 0.32 ms (FCU firmware is a placeholder in the emulator) | model 0.4 ms |
| 4 | 64 KB erase 1.2 s | 400 ms (emulator FCU typ; real silicon unmeasured) | model 0.4 s |
| 5 | PROGRAM 0 data-flash erase 20 ms, no watchdog concept | whole 2 KB block, 70 ms typ, PA5 silent | model 70 ms; route: drop PROGRAM 0 |
| 6 | app read of data flash returns stored data | returns FSTATR0 while the app's NVM is in P/E mode | documented (dump procedure) |
| 7 | app UPLOAD >= 0x60000 reads 0 | no range check; region absent on the R5F72A07 | documented |
| 8 | frame firewall: CLEAR_MEMORY only if the read-back equals the SET_MTA address | the read-back **resynced** the tracker, so an aliased read-back (0x50000) satisfied the check; on the real kernel this **erased 0x50000** (step7_guard_alias_before.out) | **firewall bug, fixed** (tracks the SET_MTA address separately); regression test added |
| 9 | refused CLEAR_MEMORY: DTO with 0x33; accepted: no DTO | same | none |
| 10 | race: kernel re-runs CRO buffer | same (TEST answered twice, 116 ms apart) | none |
| 11 | kernel EXCHANGE_ID 10/0x41, GET_SEED 0, version 2.1, CONNECT reply FE 11 17 | same | none |
| 12 | PROGRAM 0 two DTOs | same (0.22 ms and 70.4 ms) | none |

Applied in `../../ccp/`: `eps_ccp_flash.py` (#1 and #8), `kernel_model.py` (#1-#5 numbers), `tests/test_ccp_flash.py`
(+1 test), and `Options.end_session` now defaults to False (#5), with a test for PROGRAM 0 on request:
`python3 -m pytest -q mazda/flash/ccp/tests` **52 passed**.

## Step 6. Interruption campaign: NOT COMPLETED

`step6_cut.py` (10 cases: CLEAR_MEMORY before hand-over, mid-erase / mid-page / between pages of 0x10000, between
blocks, same for 0x50000, validity page, CAN loss) was started for the first five cases. After 94 min wall and
42 CPU-min each (a whole flash takes ~4 CPU-min) none had produced output, on a machine shared with other
replays. We stopped it. Cause not diagnosed: likely the client's post-cut retries
(T_ERASE 6 s x up to 10 TESTs) plus `probe_state` running a hung image (sum loop) at full instruction rate, both
slow to emulate [inferred]. The interruption table in CCP_ROUTE 4.2 therefore remains **verified against the model
only**. What is shown on real code: a completed sum-neutral flash leaves "FlashReq" in data flash and the app still
boots and answers CCP, and the kernel keeps running with no timeout (it sat idle for seconds in steps 3 and 7) [tested].
Critical question still open: is there any cut point after which neither CCP nor the boot window answers. To rerun:
one case at a time, `--no-resume`, and shorten the client timeouts for the post-cut probe.

## Step 7. Kernel quirks and client guards: PASS (`step7_quirks.json`)

Kernel entered by race (nothing erased), raw CROs:
- CLEAR_MEMORY ignores size [tested]: MTA0 0x20000, size 0x30000 -> only 0x20000+0x10000 erased, 0x30000 untouched,
  MTA0 not moved.
- BUILD_CHKSUM [tested]: size 1 -> sum of 128 bytes, size 0x81 -> 256 bytes, MTA0 not moved; from 0x5FF80 with size
  0x1000 -> stops at 0x5FFFF.
- Page buffer [tested]: 126 bytes then a byte for another page -> the partial page is programmed at once, padded with
  FF. A resent PROGRAM_6 after 252 bytes completes the page early with the wrong tail (`..bdc4cbd2` instead of
  `..e7eef5fc`) and spills 2 bytes into the next page (MTA0 0x20302). Exactly 256 in order -> one program, buffer
  empty, RAM_PAGE = P/E alias 0x80820400.
- PROGRAM advances MTA0 on failure: [read] only (0x97C6-0x97EC adds n unconditionally); a FCU program failure cannot
  be produced in the strict model (re-sending to a programmed page only refills the buffer).
- No address check [tested]: SET_MTA 0x6000 + CLEAR_MEMORY in the kernel erases the boot block (BootBlockTouched).
- Client guards, public API, live kernel [tested]: `_erase(0xA000)`, `_program_page(0xB000)`, raw CLEAR_MEMORY after
  SET_MTA 0x6000 with read-back, PROGRAM_6 after SET_MTA 0x8000, DNLOAD, and a Flasher target differing at 0x9000 are
  all refused before any erase/program frame leaves (only the SET_MTA / SHORT_UP reads went out). Alias trap: refused
  after the fix (#8), went through before it.

## Verdict

The CCP route **works end to end in the emulator** on the real app and Mazda's kernel with a strict FCU model:
sum-neutral and plain images both land byte-identical, boot block never touched, app back after a power cycle; the
kernel keeps PA5 and the internal WDT fed through 64 KB erases (max PA5 gap 4.8 ms).

Unproven for hardware: the companion IC's reaction to Q&A silence; real erase/program times and CAN round trip; the
vehicle state in which 0xFFF8A85D bit1 is clear; real NVM latency (race window); the interruption table on real code
(step 6 not completed); the external watchdog's real timeout (it only matters for PROGRAM 0, which should be dropped).

Changes made to CCP_ROUTE.md and the client from these results:
1. Section 1.3 / 2 / 8: **do not send PROGRAM 0**; end with a power cycle; set `end_session=False` by default. PROGRAM 0
   blanks the whole 2 KB data-flash block 0x80107000 with PA5 silent for ~70 ms; a leftover "FlashReq" is harmless.
2. Section 1.1 / ladder step 1: app EXCHANGE_ID id_len is 8, not 6.
3. Section 3 / 8: the firewall bug (#8) is fixed; note that before the fix only the Flasher's own read-back check
   stood between an aliased MTA0 and an erase of 0x50000.
4. Section 6: ladder step 7 (race) is now emulator-validated with a ~120 ms window; promote it as the first kernel
   contact on the car, because it also tests the companion Q&A risk without erasing anything. Steps 0/9: R5F72A07,
   384 KB, no 0x60000 region; take the data-flash dump only after the app's NVM is idle (>10 s after start), two passes.
5. Section 9: move "compensation words never read" to tested; keep the interruption table as model-only until step 6
   is rerun.
