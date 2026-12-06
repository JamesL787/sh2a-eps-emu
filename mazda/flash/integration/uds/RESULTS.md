# UDS flash integration on the real KJ01 boot (emulator), 2026-12-05

Emulator only: nothing was sent to an ECU, panda, car or network device; `transport_panda.py` was never imported
(the container's pytest was always run with `-k "not panda"`). Tags: **[tested]** ran here, **[read]** from the boot
code, **[inferred]**.

These runs were made with a CX-5 2022 image (boot KJ01-3210X-A-00, app KSD5-3210X-C-00, sha a7cb3861...) as the
source and a target image of our own (sha 2838bc3c..., 127 bytes changed in 0x10000, 0x30000 and 0x50000) that is not
part of this repository. The scripts now take the source from `SH2A_IMAGE` and the target from `MAZDA_TARGET_IMAGE`,
or build one with `synth.make_target()` (see `emu_common.py`). The fixes found here were patch files at the time and
are now applied in `container/` and in `sh2a_emu/mazda_flash_harness.py`; where this file says "patched flasher" or
"monkeypatch", that is today's code. `work/` outputs are not committed.

Harness: real boot block + application, strict FCU model, ext. watchdog 50 ms, timing `typ` unless noted.

## Critical findings

1. **A guard erase that stops partway, then a cut in the Writ-less window, boots a broken application.** (v1.0
   flasher. Closed by the guard-first resume in step 8.) The boot's
   validity test is only 0xC000 = 4837, 0x5FFFE = B7C8/4837 and no Writ (no CRC). A constructed state (0x50000-0x57FFF
   erased, 0x5FFFE still B7C8, no Writ) is started by the real boot and resets on the external watchdog every
   72.3 ms with no CAN. It needs two faults, and the partial-erase cell state itself is not modelled [inferred].
   `recover()` gets in through the boot's start-up window and the full re-flash completes [tested].
2. **Lock bits are unknown and flashdrv never writes FPROTR.** If 0x50000 (or any target block) is protected, the
   erase fails cleanly with param err 0x91A0. Writ stays set and the source is intact [tested, lock bit forced]. The
   escape (driver, 34, 37, 0304, 11 01) returns to the stock app [tested].
3. The emulator's `Transport.recv` could hang with emulated time frozen (rounding at 1e-12). It hid the step 6 results
   until fixed; see step 6. The fix is in `sh2a_emu/mazda_flash_harness.py`.

## Files

| file | what |
|---|---|
| `emu_common.py` | paths, image/VBF builders, `EmuTransport` (the container `Transport` over `FlashHarness`), `harness()` |
| `probe.py` | raw UDS client for probes |
| `step1_flash.py` | steps 1 and 4: `EpsFlasher.flash` over the harness, all requirement checks, dumps in `work/<dir>_<driver>_<timing>/` |
| `step2_compare.py`, `step2_probe.py` | step 2: same session on `boot_model` and on the real boot; edge-case probes |
| `step3_replays.sh`, `step3_compare.py` | steps 3/4: five drive replays on a flashed dump (drives from `SH2A_DATA`), checks with pass/fail |
| `timeline.py` | reference run that records request, data-flash and code-flash operation times (cut targets) |
| `campaign.py` | step 5: power cuts / CAN loss / corruption / S3 / wrong key / tester crash, then re-flash |
| `whatif_df.py` | step 5: power cuts inside data-flash commands (not modelled by the emulator), by construction |
| `double_fault.py` | step 5: cut during the guard erase, then cut in the resume's Writ-less window |
| `driver_checks.py` | flash/driver/DESIGN.md section 10 checks for the real `flashdrv.bin` |
| `step6_recovery.py` | step 6: crashing application, start-up window width, recover() + full reflash |
| `review_checks.py` | step 8: review fixes on the real boot (`diag`, `guard`, `guardcut [DT]`, `ffcut DT`, `pim`) |
| `review_m4.py` | step 8: crash-looping app with valid words, reset-loop entry, recover() + full flash through the guard path |
| `run_all.sh` | step 7 |

## Step 1: stock -> patched over UDS, real boot [tested]

Command: `python3 step1_flash.py --dir patch --driver stub` and `--driver real --lock-bits unlocked` (+ `--timing max`).

| driver | timing | flasher | code flash sha256 | boot block touched | Writ after | blocks changed | emulated s |
|---|---|---|---|---|---|---|---|
| EMU stub | typ | success, app reports KSD5-3210X-Z-00 | 2838bc3cec5b1d4e... | False | cleared (FF..) | 0x10000, 0x30000, 0x50000 = expected | 43.6 |
| flashdrv.bin | typ | success, -Z-00 | 2838bc3cec5b1d4e... | False | cleared | same | 46.7 |
| flashdrv.bin | max (Table 30.25) | success, -Z-00 | 2838bc3cec5b1d4e... | False | cleared | same | 55.3 |

- 28k frames; 193 x `36` (0x402 bytes, CF gap 1 ms), every `37` CRC equal to the VBF CRC (driver 00BE / stub F4EA,
  7DB8, 3314, 8E0B), post-verify FF01 over all 9 entries equal to target, `0304` -> `10 02`.
- Real driver with the model's default (lock bits unknown) stops at the first erase, verbatim:
  `STRICT: FLASH: erase of block 0x50000 with FPROTR.FPROTCN=0: this unit's lock bit is unknown, so the outcome
  (PRGERR/ERSERR or success) cannot be predicted. Set FPROTR=H'5501 after entering ROM P/E mode (as Mazda's CCP
  kernel does at 0x991E) or give lock_bits. (pc=0xfff80164)`. All real-driver runs below use `lock_bits` = all
  blocks not protected (`--lock-bits unlocked`). See finding C2.
- Data flash: the whole 2 KB block 0x6000-0x67FF ends erased (the boot erases it when it takes the app's
  0xAA551002 request at t=1.628, again on FF00 #2/#3 and in 0304). In the UART dump this block holds 1994 non-FF
  bytes of high-entropy content and no "Writ"/request word, which looks like erased-and-undefined data flash
  (§25.6.2 (3)) rather than data [inferred]. 0x6800+ (vehicle configuration) is never touched [tested].

## Step 2: real boot vs boot_model.py [tested]

`step2_compare.py` (same flasher session on both) and `step2_probe.py` / `work/inv*.py` (probes). Full output in
`work/step2_probe.txt`, `work/step2_compare_real.txt`.

Same on both: identification DIDs (F188, F111, F170, D100, F18C, F162), seed/key flow, `27 02` wrong key 0x35 (no
lockout after 4 wrong keys across sessions), `27 02` without seed 0x24, unlocked `27 01` -> `67 01 00 00 00`, NRCs
0x33/0x22/0x31 for FF00/FF01/34 before unlock / before driver / outside table, `10 03` 0x12, `34` while active
0x22, 36 wrong sequence 0x73, repeated sequence re-acked 3 times then 0x71, ISO-TP FF > 0x402 -> FC overflow
`32`, functional `3E 80` silent, S3 = 5 s (4.8 s OK, 5.3 s expired -> app; with Writ -> boot default session),
`10 02` from the boot default session -> `50 02`, `11 01` with Writ -> boot, 37 CRC from flash readback, the
driver counts as a segment, FF01 spanning two entries accepted.

Divergences (what must change):

| # | real KJ01 boot | boot_model.py | change |
|---|---|---|---|
| D1 | **any NRC to `36`/`37` ends the transfer**: then `36` -> 0x24, `37` -> 0x24, **`34` -> 0x22 until `10 02`** (which also wipes the driver) | transfer survives; retry possible | model (patched). Flasher: aborting on any 36/37 NRC is right; resume (10 02 + driver) is the only way on |
| D2 | `FF00` programs "Writ" **before** its range check: an out-of-table FF00 (0x31) or a driver refusal (0x72) leaves Writ set | range checked first, no Writ | model (patched). Flasher sends only validated FF00s; after a refused FF00 the unit stays in boot until a good 0304 |
| D3 | 9th download in a session: `7F 34 31` | 0x70 | model (patched) |
| D4 | `37` with no data / early: 0x24 or 0x22, then transfer gone | 0x22, transfer kept | model (covered by D1) |
| D5 | short `36` (0x80 bytes) accepted, next page-aligned `36` -> 0x72 | accepted | model (not patched; flasher never sends short chunks) |
| D6 | app `10 02`: `7F 10 78` after ~40 ms, `50 02` from the boot after 167 ms (ext WDT 50 ms) | no 78, 16 ms | none (flasher handles 78) |
| D7 | `7F 31 78` also for 0301 and 0304; `7F 37 78` also for the driver's 37 | none | none |
| D8 | FF01 / 37: 0.86 s per 64 KB, 0.10 s per 8 KB | 0.07 s | model timing (patched) |
| D9 | first FF00 7 ms + driver erase; later FF00 +72 ms (flag-block erase); real driver 64 KB erase 0.41 s typ / 1.13 s max | 0.63 s | none |
| D10 | 0304 erases the whole flag block 0x6000-0x67FF: 72 ms | 20 ms | model timing (patched) |
| D11 | seeds random | LCG | none |

FLASH_EMU.md's 8 answers vs the model: 1 (FF00/Writ) model is safe-equivalent; 2 (driver counts) same; 3 (9th
download) D3; 4 (37 readback, FF01 needs driver) same; 5 (STmin 0) model accepts too; 6 (10 02 timing) D6; 7
(erased reads FFFF) same; 8 (only block 0x6000-0x67FF) model has no data flash.

Flasher fragility found on the real boot, fixed in `container/eps_uds_flash.py` [tested]:

- F1 A lost CAN frame (CF of a `36`) or a lost `76` response made the flasher abort with "Writ" set (resume
  needed). The real boot re-acks a repeated sequence number without writing, and an unreceived request is
  simply dropped, so the patch resends the same `36` after a timeout (2 retries, 0.3 s pause), and `FF01` once.
- F2 A lost `77` response: resending `37` gets `7F 37 24` (transfer already closed). The patch then checks the
  block with `FF01` against the VBF CRC; a lost `37` request is simply resent.
- F3 P2* was 6 s but the boot's S3 is 5 s: after a `7F xx 78` whose final response is lost, the session expired
  before the flasher reacted. P2* is now 3 s (longest boot operation measured 1.20 s at max timing; the driver's
  own erase timeout answers after 2.51 s).
- Container tests on the patched copy: `pytest test_flash.py test_retry.py -k "not panda"` = **38 passed**
  (34 original minus panda + 4 new; `test_seg_limit` expects 0x31, `test_outside_table_nrc` expects Writ set).
  The unmodified container: 34 passed.
- Emulator with the patched flasher (real driver): lost CF, lost 76, lost 77 -> first run reaches the target
  without abort; original flasher: abort + resume needed (campaign rows below).

## Step 3: gain test on the FLASHED image [tested]

Image `work/step3/flashed_patched_real.bin` (code-flash dump of the real-driver flash, sha 2838bc3c...),
`./step3_replays.sh IMG work/step3 flashed`, `python3 step3_compare.py patched work/step3 flashed`:

```
stock29  TX frames  45449  vs r_auth3: 0 differ, end RAM identical True  vs r_stock: 0 differ  fault words zero True
stock2a  TX frames  30200  vs r_auth3: 0 differ, end RAM identical True  vs r_stock: 0 differ  fault words zero True
op279    TX frames  15199  vs r_auth3: 0 differ, end RAM identical True  vs r_stock: 0 differ  fault words zero True
auth29b  TX frames  31449  vs r_auth3: 0 differ, end RAM identical True  vs r_stock: 13525 differ  fault words zero True  eff -1116..1116  holds {'1650': 1116.0, '-1650': -1116.0, '1980': 1116.0}
uds279   TX frames   6203  vs r_auth3: 0 differ, end RAM identical True  vs r_stock: 1 differ  fault words zero True  F188 contains KSD5-3210X-Z-00: True
STEP PASS
```

r_auth3 are replays of the target image as built, r_stock of the source image. Replays used the original data-flash
dump, as the reference runs did.

## Step 4: restore patched -> stock [tested]

`step1_flash.py --dir restore --driver real --lock-bits unlocked --src-img work/patch_real_typ/code_flash.bin
--src-df work/patch_real_typ/data_flash.bin`: success, sha a7cb3861..., Writ cleared, app reports -C-00 (stub driver
too). Replays of the restored dump vs `r_stock_*`: all five drives 0 TX frames differ, end RAM identical, fault words
zero, auth29b holds +-620, uds279 F188 -C-00. STEP PASS (`work/step4/compare.txt`).

## Step 5: interruption campaign, real driver [tested]

`python3 campaign.py --driver real --jobs 5` (`work/campaign_real_orig_full_main.json`). Every cut that aimed at an
erase or a page program landed inside it (harness events show `ABORT ... during erase 0x50000` /
`during program 0x18200` / `during program 0x5ff00`); indeterminate cells resolved as erased / kept / zero.
Blocks = 0x10000/0x30000/0x50000: S source, T target, E erased, M mixed. "re-flash" = EpsFlasher from scratch with
allow_resume; True = code flash == patched, Writ cleared, app reports -Z-00.

| cut / fault | flasher run 1 ended with | blocks | Writ | 0x5FFFE | runs at next power-on | critical | re-flash reaches target |
|---|---|---|---|---|---|---|---|
| FF00#1 Writ program (data flash) | df-cmd (what-if) | None |  | None | None  |  | None |
| during app 10 02 hand-off | none | TTT | 0 | b7c8 | app KSD5-3210X-Z-00 |  | True |
| driver download | Timeout: no response to 36 01 01 00 | SSS | 0 | b7c8 | app KSD5-3210X-C-00 |  | True |
| FF00#1 after Writ, before code erase | Timeout: no response to 31 01 FF 00 | SSS | 1 | b7c8 | boot KJ01-3210X-A-00 |  | True |
| before first erase (FF00#1 sent) | Timeout: no response to 31 01 FF 01 | SSS | 0 | b7c8 | app KSD5-3210X-C-00 |  | True |
| pre-flight FF01 | Timeout: no response to 31 01 FF 01 | SSS | 0 | b7c8 | app KSD5-3210X-C-00 |  | True |
| between erases (FF00#2 sent, before flag erase) | df-cmd (what-if) | None |  | None | None  |  | None |
| FF00#2 flag-block erase (data flash) | df-cmd (what-if) | None |  | None | None  |  | None |
| during erase 0x50000 (guard) [erased] | Timeout: no response to 31 01 FF 00 | SSE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| during erase 0x50000 (guard) [keep] | Timeout: no response to 31 01 FF 00 | SSS | 1 | b7c8 | boot KJ01-3210X-A-00 |  | True |
| during erase 0x50000 (guard) [zero] | Timeout: no response to 31 01 FF 00 | SSM | 1 | 0000 | boot KJ01-3210X-A-00 |  | True |
| FF00#2 Writ-less window (flag erased, Writ not yet programmed) | Timeout: no response to 31 01 FF 00 | SSE | 0 | ffff | boot KJ01-3210X-A-00 |  | True |
| during erase 0x10000 [erased] | Timeout: no response to 31 01 FF 00 | ESE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| during erase 0x10000 [keep] | Timeout: no response to 31 01 FF 00 | SSE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| during erase 0x10000 [zero] | Timeout: no response to 31 01 FF 00 | MSE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| FF00#3 Writ-less window | Timeout: no response to 31 01 FF 00 | ESE | 0 | ffff | boot KJ01-3210X-A-00 |  | True |
| during erase 0x30000 [keep] | Timeout: no response to 31 01 FF 00 | ESE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| during erase 0x30000 [erased] | Timeout: no response to 31 01 FF 00 | EEE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| during erase 0x30000 [zero] | Timeout: no response to 31 01 FF 00 | EME | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x10000, 36 reception | Timeout: no response to 36 21 75 07 | MEE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x10000, page program [erased] | Timeout: no response to 36 21 75 07 | MEE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x10000, page program [zero] | Timeout: no response to 36 21 75 07 | MEE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x10000, page program [keep] | Timeout: no response to 36 21 75 07 | MEE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x30000, 36 reception | Timeout: no response to 36 21 E9 78 | TME | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x30000, page program [erased] | Timeout: no response to 36 21 E9 78 | TME | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x30000, page program [keep] | Timeout: no response to 36 21 E9 78 | TME | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x30000, page program [zero] | Timeout: no response to 36 21 E9 78 | TME | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x50000, 36 reception | Timeout: no response to 36 21 58 75 | TTM | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x50000, page program [erased] | Timeout: no response to 36 21 58 75 | TTM | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x50000, page program [keep] | Timeout: no response to 36 21 58 75 | TTM | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| mid-download 0x50000, page program [zero] | Timeout: no response to 36 21 58 75 | TTM | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| last 36 of 0x50000, last pages programming [erased] | Timeout: no response to 36 40 FF 55 | TTM | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| last 36 of 0x50000, last pages programming [keep] | Timeout: no response to 36 40 FF 55 | TTM | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| last 36 of 0x50000, last pages programming [zero] | Timeout: no response to 36 40 FF 55 | TTM | 1 | 0000 | boot KJ01-3210X-A-00 |  | True |
| after last 36 response, 37 on the bus | Timeout: no response to 37 | TTT | 1 | b7c8 | boot KJ01-3210X-A-00 |  | True |
| 0304 flag-block erase (data flash) | df-cmd (what-if) | None |  | None | None  |  | None |
| post-verify FF01 | Timeout: no response to 31 01 FF 01 | TTT | 1 | b7c8 | boot KJ01-3210X-A-00 |  | True |
| before 0304 (all verified) | Timeout: no response to 31 01 FF 01 | TTT | 1 | b7c8 | boot KJ01-3210X-A-00 |  | True |
| before 11 01 | df-cmd (what-if) | None |  | None | None  |  | None |
| 0304 after flag erase, before response | Timeout: no response to 11 01 | TTT | 0 | b7c8 | app KSD5-3210X-Z-00 |  | True |
| just after 51 01 | none | TTT | 0 | b7c8 | app KSD5-3210X-Z-00 |  | True |
| CAN frame lost (CF of a 36, block 0x30000) | Timeout: no response to 36 0D FF 55 | TME | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| wrong key | NegativeResponse: NRC 0x35 to SID 0x27  | SSS | 0 | b7c8 | boot KJ01-3210X-A-00 |  | True |
| CAN frame corrupted (data byte of a 36 CF, block 0x10000) | FlashError: block 0x10000: transfer CRC misma | MEE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| tester stall 6 s mid-download (S3 expiry) | Timeout: no response to 36 07 E0 A3 | MEE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| tester crash mid-download, restart after 1 s | TesterCrash: tester crashed at frame 10664 | TME | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| double fault: guard erase cut [keep] then resume cut in resume FF00#1 Writ-less window | Timeout: no response to 31 01 FF 00 | SSS | 1 | b7c8 | boot KJ01-3210X-A-00 |  | True |
| tester crash mid-download, restart after 8 s (S3 expired) | TesterCrash: tester crashed at frame 10664 | TME | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| CAN frame lost (CF of a 36, block 0x30000) (patched flasher) | none, flash completed | TTT | 0 | b7c8 | app KSD5-3210X-Z-00 |  | True |
| CAN frame corrupted (data byte of a 36 CF, block 0x10000) (patched flasher) | FlashError: block 0x10000: transfer CRC misma | MEE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| lost 76 response (block 0x10000, 20th 36) (patched flasher) | none, flash completed | TTT | 0 | b7c8 | app KSD5-3210X-Z-00 |  | True |
| lost 77 response (block 0x30000) (patched flasher) | none, flash completed | TTT | 0 | b7c8 | app KSD5-3210X-Z-00 |  | True |
| lost 76 response (block 0x10000, 20th 36) (original flasher) | Timeout: no response to 36 14 B7 63 | MEE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| lost 77 response (block 0x30000) (original flasher) | Timeout: no response to 37 | TTE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| tester stall 6 s mid-download (S3 expiry) (patched flasher) | NegativeResponse: NRC 0x7F to SID 0x36  | MEE | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| tester crash mid-download, restart after 1 s (patched flasher) | TesterCrash: tester crashed at frame 10664 | TME | 1 | ffff | boot KJ01-3210X-A-00 |  | True |
| tester crash mid-download, restart after 8 s (S3 expired) (patched flasher) | TesterCrash: tester crashed at frame 10664 | TME | 1 | ffff | boot KJ01-3210X-A-00 |  | True |

`df-cmd (what-if)` = the cut fell inside a data-flash command; see whatif_df below. **No scenario booted an
application with mixed content; every one reached the target on re-flash.** The 'during app 10 02 hand-off' cut
landed after the app had written its request word: the boot came up in the programming session and the first run
completed.

Power cuts inside a data-flash command stop the emulator (not modelled). `whatif_df.py` builds each such state
with the flag block erased / kept / random / half-programmed "Writ" (20 states): **0 bad**; the code-flash state at
those instants (SSS, SSE, ESE, TTT) already decides safely: SSS/TTT run a complete image or stay in boot, SSE/ESE
have 0x5FFFE = FFFF.

### Double fault (`double_fault.py`, `constructed.py`)

Cut 1 at 6.9244 s, inside the guard erase of 0x50000; the resume then gets cut 2 at dt after its first FF00 is
sent. (The first run of this matched FF01 instead of FF00 and is kept in `work/df_old/` for reference only.)

| policy for cut 1 | dt after FF00#1 | after cut 1 | after cut 2 | runs | re-flash |
|---|---|---|---|---|---|
| keep | 73.8 ms | SSS Writ=1 | SSS **Writ=0** 5FFFE=B7C8 | stock app -C-00 (source intact) | target |
| keep | 74.8 ms | SSS Writ=1 | SSS **Writ=0** 5FFFE=B7C8 | stock app -C-00 | target |
| keep | 75.8 ms | SSS Writ=1 | cut inside a data-flash command (not modelled) | - | - |
| erased | (campaign row) | SSE 5FFFE=FFFF | - | boot | target |

The keep and erased cases are safe: either the source is still whole or 0x5FFFE is FFFF. The one case that is not
safe is a guard erase that stops partway, so 0x50000.. reads erased while 0x5FFFE still reads B7C8, followed by a
cut in the Writ-less window. The emulator can't produce that state (an erase cut is all-keep or all-erased), so
`constructed.py` builds it: stock with 0x50000-0x57FFF FF, 0x5FFFE B7C8, flag block erased (no Writ).
**The real boot starts that application** (it checks only the marker words). The app resets on the external
watchdog every 72.3 ms ("PA5 not toggled for 50 ms"), sends no CAN at all, and `22 F188` gets no answer.
Recovery [tested] (`work/constructed2.txt`): `recover()` gets `06 50 02` after 3 frames. The full re-flash with the
real driver then completes: the resume reports "0x50000-0x5FFFF holds unknown content, will be rewritten", the sha
equals patched, and Writ is cleared.

Driver checks (DESIGN.md section 10) are in their own section below.

## flashdrv.bin, DESIGN.md section 10 [tested unless marked]

Driver: `flash/driver/flashdrv.bin` (0x7D4 bytes), downloaded with `34`/`36`/`37` and `31 01 0301` exactly as the
flasher does. Not modified. Output: `work/driver_checks_123.txt`, `work/driver_checks_46.txt`, `work/inv6.py`.

| # | item | result |
|---|---|---|
| 1 | 0301 positive; init FCU traffic; registers after | `71 01 03 01 10`, param err 0. Driver command writes during init: only `E9`, `03`, `0F0F` x3 (word), `D0` at 0x80810000; events enter_pe, notify_done PBAN=10, exit_pe. After: FENTRYR 0, FSTATR0 0x80, FASTAT 0, FPROTCN 0, notified (10, 10 MHz). **PASS** |
| 2 | erase 0x10000 len 0x10000 and 0xC000 len 0x2000 | one `20`/`D0` each at 0x80810000 / 0x8080C000 (after a fresh E9 notification); 0.413 s / 0.128 s (typ); no watchdog reset during the erase (PA5 and WDT kept alive through the callback); `7F 31 78` once (ops < 2.5 s, so no repeat 78 is due); blocks read FF. **PASS** |
| 3 | program a full 64 KB block from `36` | 0x50000: 187 program commands = exactly the 187 non-FF pages (all-FF pages issue no command); read back == source; 37 CRC 3C4A. **PASS** |
| 4 | refusals, zero FCU writes | FF00 0x0, 0x6000, 0x7F00+0x200, 0x60000 -> boot NRC 0x31 (range check, driver not called); 0x8000, 0xA000 -> **0x72, param err 0x2002**; 0x10000+0x8000 and 0x18000+0x8000 (partial) -> **0x72, 0x2003**; 36 into a non-erased page -> **`7F 36 72`, param err 0x4001**. Every case: 0 driver FCU writes, 0 rom events, code unchanged. 0x2001 (outside 0x8000-0x5FFFF) is unreachable through the boot: the boot's table check answers 0x31 first. **PASS** |
| 5 | Writ / 0304 / 11 01 after each case | after each refusal (Writ is set by every FF00 that passes the session checks, see D2) a good FF00 + download + 0304 gives `10 02`, Writ cleared, 11 01 -> app (0x241 cyclic). After the 36 refusal the boot's transfer is dead (`34` -> 0x22, D1): 0304 then reports `01` (block erased, not written) and the unit stays in boot; needs `10 02` + driver again. **PASS** (boot behaviour, not a driver defect) |
| 6a | FRDY never set, erase | `7F 31 78`, then `7F 31 72` after 2.507 s, param err **0x3004**; events: erase_start, ABORT (FRESET during erase 0x50000: target left indeterminate), freset held 200.8 us, enter_pe, notify PBAN=10, exit_pe; FCU left FENTRYR 0, FSTATR0 0x80, FASTAT 0. Next session cycle works. **PASS** |
| 6b | FRDY never set, program | `7F 36 72` after 0.069 s, param err 0x3004, one FRESET (200.8 us), same clean exit. **PASS** |
| 6c | lock bit set (0x50000 protected, FCU non-strict) | erase -> `7F 31 72`, param err **0x91A0**, FCU error recorded "erase of lock-bit protected block 0x50000 (pc=0xfff80164)", status cleared (FSTATR0 0x80, FASTAT 0, P/E exited without the model's "leaving with error bits latched" stop), block intact; next erase of an unlocked block in the same session OK. **PASS** |
| 7 | no ROM access while FENTRYR != 0 | every run used the strict model (ROM fetch/read in P/E stops the core); full flashes stock->patched->stock at typ and max, 47 campaign runs, 9 refusal cases and 3 fault cases ran without a stop. **PASS for every path exercised** (the whitelist in selfcheck.py was not re-derived here) |
| 8 | timing vs Table 30.25 max | full flash at `timing=max` succeeds (FF00 1.13 s / 1.20 s, 36 of 4 pages ~48 ms programming); erase timeout 2.507 s = 2.2x tE64K max 1.12 s; program timeout fired at <= 69 ms vs tP256 max 12 ms. CMT1 counts were not read out separately. **PASS** |

FPROTR: the driver never writes FPROTR (FPROTCN stays 0 in every state dump above), so lock bits stay in force. The
model refuses to guess the unit's lock bits and stops at the first erase (verbatim in step 1). With lock bits =
unprotected everything passes; with the target block protected the driver fails cleanly with 0x91A0 (6c). On
hardware that case leaves Writ set and the source intact. Escape tested (`work/inv6.py`): driver, `34` to any
entry (segment count 2), `37` (0x22, ignored), `0304` -> `10 02`, Writ cleared, `11 01` -> stock app -C-00, code
unchanged. Verify with FF01 that nothing was erased before using it.

No driver defect was found. No strict stop other than the lock-bit one above occurred with the real driver.

## Step 6: recovery drill

[tested] `step6_recovery.py` (`work/step6_quick.txt`) plus `work/step6_rest.py` (`work/step6_rest.txt`). The crash
image is stock with `bra .` at the application entry 0x5D0F8.

- The crashing app gets 26 resets in 2 s. Each is the external watchdog (PA5 not toggled for 50 ms), period
  72.3 ms, and the app sends no CAN.
- Start-up window after power-on (one `02 10 02` at each offset, 0.5 ms steps): answered from **1.0 to 21.5 ms**.
  The healthy stock image gives an identical map (the window belongs to the boot). boot_model says [4, 25] ms (D-list).
- Hit rate vs period: 4 random phases per period. The answer time is when `50 02` was received.

| period | from power-on | into the watchdog reset loop |
|---|---|---|
| 2 ms (recover() default) | 4/4, answer 2-3 ms after reset | 4/4, 12-14 ms |
| 10 ms | 4/4, 5-8 ms | 4/4, 13-22 ms |
| 20 ms | 4/4, 2-21 ms | 4/4, 13-21 ms |
| 30 ms | 4/4, 11-22 ms (up to 4 frames) | 4/4, 13-19 ms (up to 3 frames) |

  Every watchdog reset reopens the window, so a looping app is entered without a power cycle. Any period
  <= 20 ms lands in the first window; 30 ms can miss a window and needs a later cycle. Use the 2 ms default.
- `recover()` then a full re-flash to patched: stub driver OK and real driver OK (13 frames, sha == patched, Writ
  cleared). **STEP PASS.**
- Emulator artefact: the first boot on the UART dump's data flash erases the flag block 0x6000-0x67FF (its dumped
  content is the undefined read of erased cells), so on that first power-on nothing answers until ~74 ms. A blank
  flag block on the real unit should not do this [inferred]. The spam_hit runs from power-on let that first boot
  settle first.

Emulator bug found here (blocked step 6; now fixed in `sh2a_emu/mazda_flash_harness.py`): `Transport.recv`/`recv_t`
compared `now() >= deadline`,
but `advance_to` stops at `t_target - 1e-12`. When `deadline - now()` falls in (0, 1e-12], `recv` loops forever
with emulated time frozen. Every `02 10 02` spam at 1-5 ms reproduced it, as did `recover()` (the cause of the
earlier step 6 / constructed hangs). Fix: `if self.h.now() >= deadline - 1e-12: return None` in both.

## Step 7

`run_all.sh` (steps 1, 3, 4 and an 8-scenario interruption subset; `FAST=1` for two replays per image,
`DRIVER=stub` for the stub). [tested] `FAST=1 ./run_all.sh` with the real driver: **ALL PASS, exit 0**
(`work/run_all_fast.log`). Step 1 sha 2838bc3c…, step 3 STEP PASS, step 4 sha a7cb3861… STEP PASS, and in step 5
all 8 scenarios reached the target, 0 not OK. It runs under `set -euo pipefail`, and each step script exits 1 on a
failed check, so any failure makes it exit nonzero. Rerun after the recv fix (`work/run_all_fast2.log`):
ALL PASS again, exit 0.

## Step 8: driver v1.2 and the review fixes

[tested] Real KJ01 boot, strict FCU model, `--lock-bits unlocked`, driver v1.2 (`flashdrv.bin` sha cabd6ea9...,
guard variant acab5e39...), the flasher with the review fixes (`../../container/README.md`, "Review fixes").

- Step 1 again, stock -> target (2838bc3c...) -> stock (a7cb3861...): both PASS, boot block untouched, Writ cleared.
  Fresh flash log: pre-flight `M1: ... (valid), content SSS coherent`, guard FF00 first, then `M2: neighbour ...
  unchanged` after every FF00, 0x5FFFE read as FFFF before every later FF00, P/E cycle count per block.
- `review_checks.py diag`: `diagnose_init` ladder 8/8 ok (s1..s7 and the production init); a raw FF00 with diag s7
  gets `7F 31 72` with Writ set and nothing erased; after a power cycle `release_writ_unchanged` clears Writ and the
  unchanged stock application runs.
- `review_checks.py guard`: first fault constructed (0x50000-0x57FFF erased, 0x5FFFE still B7C8, Writ set). The
  resume classifies SSU, takes the guard path, ends at the target with Writ cleared.
- `review_checks.py guardcut 0.2`: power cut 200 ms into the guard driver's init erase. The unit stays in the boot;
  a further resume reaches the target.
- `review_checks.py ffcut 0.0745`: power cut 74.5 ms after the first FF00 of the resume, inside the Writ-less window
  (Writ = 0 afterwards). 0x5FFFE reads FFFF, so the unit stays in the boot; a further resume reaches the target. With
  the v1.0 flasher the same cut ran the damaged application (critical finding 1).
- `review_m4.py`: valid-word crash-looping app, 27 watchdog resets in 2 s (72.3 ms); `02 10 02` spam into the reset
  loop enters 10/10 at 2 ms and 10/10 at 20 ms; `recover()` then a full flash through the guard path to the target,
  Writ cleared.
- `step6_recovery.py --driver real --quick`: window 1.0-21.5 ms (identical to the healthy image), 3/3 entries at
  2/10/20 ms from power-on and in the reset loop, `recover()` + reflash to the target. STEP PASS. The reflash needs
  `recovered=True`: since L1 the flasher resumes only after a reset or right after `recover()`.
- Not shown by the emulator: NMI during P/E and FSTATR1 error bits (its FCU keeps FSTATR1 at 0); the product
  information MAT (`pim` stops at the read). Those rest on `../../driver/sim_driver.py`.
