# CX-5 EPS update container + UDS flasher

Builds VBF-style containers that take a CX-5 EPS (boot KJ01-3210X-A-00, app KSD5-3210X-C-00) from one image to
another, and a UDS flasher library that drives the KJ01 boot. Both images are yours: the current one (a full read of
the unit) and the one you want on it. Nothing here has been sent to an ECU, panda or bus. Tags: [read] from the boot
code, [tested] ran here or on the real boot code in the emulator, [inferred].

| file | what |
|---|---|
| `eps_vbf.py` | container builder/parser: `app`, `driver`, `rewrite`, `show`; `DRIVER_ALLOW` |
| `eps_uds_flash.py` | `Transport` interface, ISO-TP, UDS, `EpsFlasher`, `recover()`, `--dry-run` |
| `boot_model.py` | pure-Python model of the boot's download behaviour, implements `Transport` |
| `transport_panda.py` | panda transport; raises unless `EPS_FLASH_I_HAVE_A_BENCH_UNIT=1`; never run |
| `bench.py` | one command per step of `../FIRST_CONTACT.md` (`--model IMAGE` rehearsal or `--panda --bus N`) |
| `test_flash.py`, `test_retry.py`, `test_review_fixes.py` | pytest (stand-in images without inputs, your image with `SH2A_IMAGE`) |

The security-access key and the download byte cipher are not in this repository. `eps_vbf.use_image()` reads them
from the source image's boot block with `../image_secrets.py` whenever a container is built or a flash is planned.

## Review fixes

An independent review of the flasher and driver (nothing critical or high) and a second review against the hardware
manual led to the fixes below; this section is current where older text in this file disagrees. Drivers
come from `../driver/` (v1.2, `../driver/DESIGN.md` section 12). Tests: `test_review_fixes.py` (the two sweep tests
take most of the time).

### M1: never open the Writ-less window over a startable damaged image

Boot facts [read in the boot code, tested on the real boot in the emulator]:
- 0x2102 (app valid): invalid iff data flash 0x6008 reads exactly "Writ" (or an FCU error); then
  `*(u16)0xC000 == 0x4837` and `*(u16)0x5FFFE` in {B7C8, 4837}. No CRC.
- 0x21F8 (FF00 "Writ" step, before the range check and before the driver runs): 0x17AC on 0x6008 blank-checks 8 bytes; blank -> program "Writ" directly (no window); not blank -> erase the whole flag block
  0x6000-0x67FF (Writ gone, ~72 ms) then program "Writ" (0x18F4, 10 retries).
- 0x2014 (start-up): a non-blank 0x6000 erases the flag block at every reset. After the application's
  handover (0xAA551002 at 0x6000) 0x6008 is therefore blank: **the first FF00 of a fresh flash has no window**. A
  window exists at the first FF00 only if 0x6008 holds something else (a cut Writ program, junk); then the content
  is still the complete source image (pre-flight checks it), so the boot would start the unchanged application.
- Every later FF00 of a session (Writ set) opens the window.

Invariant enforced by `EpsFlasher.flash()`: **no FF00 is sent unless the validity words read invalid, or every
written table entry holds one complete image (all source or all target)**. How:
1. Pre-flight FF01 over all nine entries, classified S(ource)/T(arget)/E(rased)/U(nknown), and FF01 over (0xC000, 2)
   and (0x5FFFE, 2). CRC-16 over 2 bytes is a bijection, so a 65536-entry table over `to_file_form` gives the word
   back (`read_word`) [tested on the real boot: 4837 / B7C8].
2. Words valid and content not coherent (only possible after an earlier interrupted run) -> before any FF00:
   `10 02`, guard driver, whose `31 01 03 01` erases 0x50000 without any data-flash access, so "Writ" is not touched
   whatever happens; then 0x5FFFE must read FFFF and block 0x50000 blank, M2 check of 0x40000, then `10 02` and the
   production driver (the guard variant has no write). Without `guard_driver_vbf` the flasher refuses.
3. Before every FF00 after the first (or after the guard path), 0x5FFFE must read FFFF.
Why the guard erase is always safe: if it is cut, Writ is unchanged; a set Writ keeps the boot in boot; with Writ
absent (crash-looping app case, M4) the state is no worse than before, and a partly erased marker only makes it
invalid. The resume decision needs no knowledge of Writ.

Tests [tested, model]: `test_m1_hazard_exists_in_the_model` (old order: valid words + damaged content + cut in
the window -> damaged app starts, for four partial-erase patterns incl. "only the marker word kept"),
`test_m1_resume_refuses_without_guard_and_succeeds_with_it`, `test_m1_double_fault_sweep` (second cut at every
sampled step of the resume, incl. the guard erase cut with the same partial pattern and the window of each FF00;
never valid-and-incoherent; a third run always reaches the target), `test_m1_fresh_flash_with_nonblank_6008`.
Emulator, real boot [tested, `../integration/uds/review_checks.py`]: half-erased guard + Writ -> guard resume to target;
cut 200 ms into the guard erase -> boot stays, resume to target; cut 74.5 ms after the first FF00 (inside the
Writ-less window: Writ=0 afterwards) -> 0x5FFFE = FFFF, boot stays, resume to target. With v1.0 the same window
cut ran the damaged application (`../integration/uds/RESULTS.md`, constructed double fault).

Residual exposure (what this does not cover):
- Cells that read correctly after an interrupted erase but are marginal (retention). FF01 reads them once; a
  marker word that reads valid but later flips, or a block whose CRC matches but decays, is outside any check here.
  The manual (p.981) says a cut erase leaves the block undefined: treat any such block as needing a full re-erase,
  which the flasher does (G6).
- CRC-16 collision: a damaged entry whose CRC equals the source or target CRC (about 1 in 65536 per entry) counts as
  coherent.
- A cut inside a data-flash command is not modelled by the emulator; by the boot code, a cut Writ program leaves a
  word that is neither blank nor "Writ", which 0x2102 treats as no Writ: covered by the invariant.
- Hardware facts not checkable offline: erased code flash reads FFFF at 0x5FFFE [inferred]; erase block = table
  entry (M2 and FIRST_CONTACT steps check it on the unit).

### M2: neighbour check after every FF00

After each FF00 (and after the guard erase) FF01 of the adjacent table entries must equal their pre-flight CRC (or
the erased CRC if this run erased them), before any download; otherwise abort with Writ set [tested:
`test_m2_neighbour_changed_aborts_before_download`; real boot: logged "M2: neighbour ... unchanged" lines].

### M3: driver error code

There is no RAM read in the boot (services 10, 11, 22 fixed DIDs, 3E, 27, 31, 34, 35 table-range upload, 36, 37) and
the error word is cleared by the boot's deinit, so `EpsFlasher.diagnose_init()` downloads the seven init-only
variants in turn (`10 02` between them) and reports the first that fails, then the production init as stage 8.
`ff00()` refuses unless the session's driver is the production driver; `Plan` refuses non-production drivers
[tested: model ladder for failures at stages 1/4/7/8 and none; real boot: all eight stages pass, a raw FF00 with
diag s7 -> `7F 31 72`, Writ set, nothing erased].

### M5: P2* and S3

`p2star_s` = 4.0 s per pending window (overall cap 180 s per request unchanged). The boot repeats `7F xx 78` every
2.5 s (tick_service 0x4A88: counter 0xFFF80DEC reloaded to 5000 after each 78, next one below 0x9C4) and S3 (5000
ticks, 0xFFF80C8E) is reloaded only by a final response (0x234E) or the 10 02 window and counts only in the main loop
(0x3A8A), not while the driver runs. 4 s > 2.5 s x 1.5 and < 5 s: a lost final response is noticed at least 1 s
before S3 would expire. `confirm(plan)` runs in a worker thread on hardware transports while the main thread sends
`3E 00` every 1.5 s [tested: `test_m5_confirm_keeps_s3_alive`].

### L1: resume needs a reset

The driver re-notifies after every FRESET (DESIGN 12.1). The flasher additionally resumes a unit found in the boot
only if `22 D100` = 01 (default session, i.e. a reset since the last programming session) or right after
`recover()`; otherwise it asks for a power cycle (or > 5 s silence: S3 expiry resets the MCU, `uds_task` 0x3A8A).
The same rule covers 0x3009 (FCU firmware error, G4) and 0x3005-0x3008: the boot's reset re-runs `fcu_init`
(firmware copy + notification) [tested: `test_l1_resume_needs_a_reset`].

### L4: driver allow-list

`eps_vbf.DRIVER_ALLOW` holds the sha256 of every built variant with its role. `build_driver_vbf`, `Plan` and
`diagnose_init` refuse anything else. The emulator stub and the header-only dummy go only through `test_only=True` /
`EpsFlasher(allow_test_driver=True)`, which raises on a transport whose `hardware` attribute is true (the default;
`transport_panda.PandaTransport.hardware = True`; only `BootModel` and the emulator transport set False).

### L5: lock-bit escape

`release_writ_unchanged(driver_vbf, source)` (CLI `--dry-run-release-writ`, `bench.py release-writ`): only on a unit in
the boot after a reset; production driver; FF01 of all nine entries must equal the source and the words must be
valid, else it refuses and changes nothing; then `34` to 0x50000 (segment count 2, no `36`), `37` (NRC ignored),
`0304` must return 02, `11 01` [tested: model and real boot: FF00 refused by diag s7 -> Writ set -> power cycle ->
release -> stock application runs, Writ clear, flash unchanged].

### L2 / G6: never program a page twice

The driver accepts any blank page in the window (L2). The manual forbids a second program without erase (p.981), and
a page whose program was cut can read all FF. Flasher rule: a `34` to a code block is refused unless that block was
FF00'd in the same boot session (`erased_session`, reset with every driver download). A resumed flash re-erases every
block it writes, including blocks whose CRC already reads target. The model records any `36` to a block not erased
in the session (`program_without_erase`), and the interruption sweep and the double-fault sweep assert it stays
empty [tested: `test_g6_*`].

### G5: erase-cycle manifest

`EpsFlasher(manifest_path=...)` keeps a per-unit JSON (`bench.py` default `unit_cycles.json`) with the erase count of
every block, written before each FF00 / guard erase is sent, and refuses an erase that would pass `max_cycles` (90;
the manual guarantees 100, p.1109) [tested: `test_g5_cycle_manifest`].

### Device identification

`identify_device(pim07_vbf, pim08_vbf)` -> 'R5F72A07' / 'R5F72A08' / 'other' from the PIM variants' init result
[tested: model, three device names].

### Same-content rehearsal VBF

`eps_vbf.py rewrite IMAGE OUT.vbf --blocks 0x30000` builds a VBF that rewrites the given entries (plus the guard
block 0x50000) with identical content, for the first destructive steps of `../FIRST_CONTACT.md`
[tested: `test_same_content_rehearsal_30000`].

## Usage

```bash
python3 -m pytest -q mazda/flash/container              # 74 passed, about 10 min (mostly the two sweeps) [tested]

python3 eps_vbf.py app CURRENT.bin TARGET.bin update.vbf            # minimal: only the 64 KB blocks that differ
python3 eps_vbf.py app TARGET.bin CURRENT.bin restore.vbf           # the way back
python3 eps_vbf.py app CURRENT.bin TARGET.bin full.vbf --mode full  # all of 0xC000-0x5FFFF
python3 eps_vbf.py driver ../driver/flashdrv.bin driver.vbf         # the RAM flash driver (allow-listed sha256 only)
python3 eps_vbf.py driver ../driver/flashdrv_guard.bin guard.vbf    # guard variant, for resumes (M1 below)
python3 eps_vbf.py rewrite CURRENT.bin same30.vbf --blocks 0x30000  # same-content rehearsal (FIRST_CONTACT step 7)
python3 eps_vbf.py show update.vbf

# frame-level plan, simulated against boot_model primed with the unit's dump:
python3 eps_uds_flash.py --dry-run --vbf update.vbf --source CURRENT.bin --target-dump UNIT_DUMP.bin --driver-vbf driver.vbf \
    --guard-driver-vbf guard.vbf
python3 bench.py --model CURRENT.bin diag                           # rehearse a FIRST_CONTACT step against the model
SH2A_IMAGE=CURRENT.bin python3 eps_uds_flash.py --dry-run-recover
```

`../fix_checksums.py` verifies and reseals the CRC-32s, the sum and the validity words of a modified image; the
builder only verifies them and refuses an image that does not verify.

The real run is Python only, written out in the `transport_panda.py` docstring: `EpsFlasher(tr).flash(vbf,
driver_vbf, source_img, target_dump, confirm=...)`. `confirm(plan)` runs after every pre-flight check and before the
first erase. To restore: the same call with `restore.vbf`, `source_img` = the target image and `target_dump` = the
target image (or a fresh dump).

## The unit's dump is required

Minimal mode rewrites whole 64 KB blocks from the target image, so whatever else the unit holds in those blocks would
be replaced. So:

- `EpsFlasher.flash()` takes `target_dump` (a full 384 KB read of this unit, e.g. with `../tools/ccp_eps_backup.py`)
  with no default. Before any frame is sent it refuses unless the dump has 0x60000 bytes, its own CRC-32s / sum /
  validity words verify, and **every block that will be erased is byte-identical between the dump and the
  container's source image** [tested: `test_refuses_dump_differing_in_erased_block`, `test_refuses_missing_or_bad_dump`].
- On the bus it checks again: `FF01` CRC-16 over all 9 table entries before any erase. Blocks the container does not
  write must equal the source; blocks it writes must equal the source (or anything, with `allow_resume`). This
  catches a stale or wrong dump [tested: `test_online_preflight_refuses_unit_differing_outside_vbf`].
- Build the containers from the unit's own dump, not from somebody else's image [tested:
  `test_unit_dump_with_own_content` flashes a unit with different content to its own target and back, byte for byte,
  and checks that a container built from another image refuses that unit].

## Container format [tested]

- VBF 2.4 style text header, CRLF lines, `file_checksum` = zlib CRC-32 of everything after the closing `}`, then
  blocks of `addr (u32) len (u32) data crc16 (u16)`.
- Fields: `description` (mode, `from <pn> sha256 ...`, `to <pn> sha256 ...`), `sw_part_number` from the target image,
  `sw_part_type = EXE`, `data_format_identifier = 0x00`, `network = CAN_HS`, `ecu_address = 0x730`, `frame_format =
  CAN_STANDARD`, `erase` (in erase order). The flasher uses the shas to check the source image it was given and the
  target it rebuilds.
- Block data is in file form: the boot's flash->file byte routine for 0xC000..0x5FFFF, plain below. Per-block
  CRC-16/CCITT-FALSE over the file form equals `fix_checksums.transfer_crc` for the same range.
- Driver container: one plain block at 0xFFF80000, 0x14..0x800 bytes, header `01 xx 50 22`, the four entry pointers
  inside the blob, `sw_part_type = SBL`, `call = 0xFFF80000`.
- Builder refuses [tested]: identical images; any difference in 0x0-0x7FFF; blocks in 0x8000-0xBFFF without
  `--allow-ccp-block`; non-table blocks; bad CRC-32 A/B or sum (verify only, never fixes); 0xC000 != 4837 or
  0x5FFFE not B7C8/4837; more than 7 data downloads (the 8th 34 of the session is the driver's).

## Block order and why

Minimal mode always includes the guard block 0x50000-0x5FFFF, which holds the validity word 0x5FFFE (and the
0x5FF80 sum, so any app change touches it anyway).

- **Erase order: 0x50000 first, then the others in ascending order. All erases come before any download.**
- **Download order: the others ascending, 0x50000 last.** 0x5FFFE is in the last page of the last block, so it is the
  last word programmed.

Why: the boot starts the application iff "Writ" is absent **and** 0xC000 = 4837 **and** 0x5FFFE = B7C8/4837 [read].
There is no CRC check. "Writ" is the main guard, but the boot *erases* the flag block before programming "Writ" again
[read, 0x21F8], on every FF00 [tested in the emulator]. Every FF00 after the first therefore has a window with no
"Writ". With the guard block erased first, 0x5FFFE reads FFFF during each of those windows and for the rest of the
flash, so the app is invalid by its words too. The flasher refuses a container that does not erase the guard first
and write it last.

Before the review fixes one case needed two faults: a guard erase that stops partway with 0x5FFFE still B7C8, then
a second cut inside a later Writ-less window, after which the real boot started a broken application. The resume now
takes the guard path first (M1 below), so that sequence no longer exists; what remains is listed under M1. A
broken application that does start still resets on the external watchdog about every 72 ms, and `recover()` gets back
in through the boot's start-up window after each reset [tested on a constructed state; `../integration/uds/RESULTS.md`,
critical finding 1, and `review_m4.py`].

## Interruption states [tested against the model; rows marked E also on the real boot in the emulator]

`test_interruption_sweep` cuts power at about 150 points of a flash: every request except TransferData, plus the
first, middle and last 36 of each block, each before / mid / after it is processed, and mid-"Writ" for FF00. After
power-up it asserts that a valid app is byte-identical to the source or the target, that anything else stays in
boot, and that a resumed flash then reaches the target. `../integration/uds/campaign.py` repeats the cuts on the real
boot code with the real driver (`../integration/uds/RESULTS.md`, step 5).

| interrupted at | Writ | 0x5FFFE | after power-up | how to recover |
|---|---|---|---|---|
| before first FF00 (identification, 10 02, 27, driver, 0301, pre-flight FF01) (E) | absent | B7C8 | source app runs | nothing changed; start again |
| first FF00, Writ set, guard erase partial or done (E) | set | erased/partial | boot, default session | `allow_resume=True` |
| later FF00, between flag erase and Writ program (E) | **absent** | **FFFF (guard erased)** | boot (words invalid) | `allow_resume=True` |
| later FF00 / 34 / 36 / 37 of the other blocks (E) | set | FFFF | boot | `allow_resume=True` |
| 36 / 37 of 0x50000 before its last page (E) | set | FFFF | boot | `allow_resume=True` |
| post-verify FF01 | set | B7C8 | boot (content = target) | `allow_resume=True` (rewrites everything) |
| 0304 done, before or during `11 01` | absent | B7C8 | **target app runs** | done |
| transfer CRC mismatch at 37 (flasher aborts) | set | FFFF / partial | boot | find the cause; `allow_resume=True` |
| app valid but crashing (any cause) | absent | valid | app, watchdog resets | `recover()`: spam `02 10 02`, then `allow_resume=True` |

A power cut inside a data-flash command (the "Writ" program or the flag-block erase) is not modelled by the emulator;
`../integration/uds/whatif_df.py` covers it by construction.

## Flasher behaviour [tested against the model and the real boot in the emulator]

- ISO-TP: tx 0x730, rx 0x738, functional 0x7DF, every frame DLC 8 padded with 00 [read]. The FC we send is
  `30 00 00`. CFs go out at least 1 ms apart (`cf_gap_s`) even though the boot's FC says STmin 0. 36 payloads are
  0x400 bytes: `74 20 04 02` gives 0x402 [read], rounded down to a page multiple.
- `7F xx 78` extends the wait to P2* (4 s, below the boot's 5 s S3; M5 below), repeatedly, up to 180 s per request. Other NRCs
  abort.
- A `36` whose frame or response is lost is resent (2 retries; the boot re-acks a repeated sequence number without
  writing). A lost `77` is resolved with `FF01` against the block CRC [tested: `test_retry.py`, and on the real boot].
- S3: if more than 2 s passed since the last response, `3E 00` goes out before the next request. `Uds.idle(s)` keeps
  the session up during a pause.
- Pre-flight, before any erase: app F188 = source part number + 9 nulls, app F111 = `KSD5-3210X-A-` + 11 nulls; after
  `10 02`: boot F188 = `KJ01-3210X-A-00` + 9 nulls, F170 = `05 03 00`, D100 = 02; the dump check; `FF01` over all 9
  entries.
- Every `37` CRC is compared with the container's block CRC. On a mismatch the flasher stops and sends nothing more,
  so the unit stays in boot with Writ set [tested: `test_corrupted_block_aborts_and_resume`].
- After the downloads, `FF01` over all 9 entries must equal the target. `0304` must return `10 02` before `11 01`
  goes out; a `01` stops without a reset [tested].
- `recover()` sends `02 10 02 00 00 00 00 00` on 0x730 every 2 ms and stops at `50 02` [tested: model with a crashed
  app; real boot: its start-up window answers from 1.0 to 21.5 ms after power-on and reopens after every watchdog
  reset].

## Still open

1. Nothing has run on hardware. `transport_panda.py` is unrun: panda API variants and the bus the EPS sits on are
   unchecked.
2. Real erase/program times, the lock bits of a real unit and the external watchdog's timeout are unknown
   (`../README.md`, status).
3. `boot_model.py` was aligned to the real boot where they disagreed (`../integration/uds/RESULTS.md`, step 2: an NRC
   to 36/37 ends the transfer, FF00 programs "Writ" before its range check, the 9th download gets NRC 0x31). The
   remaining differences are listed there.
