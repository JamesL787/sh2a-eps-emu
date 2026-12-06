# CX-5 EPS update container + UDS flasher

Builds VBF-style containers that take a CX-5 EPS (boot KJ01-3210X-A-00, app KSD5-3210X-C-00) from one image to
another, and a UDS flasher library that drives the KJ01 boot. Both images are yours: the current one (a full read of
the unit) and the one you want on it. Nothing here has been sent to an ECU, panda or bus. Tags: [read] from the boot
code, [tested] ran here or on the real boot code in the emulator, [inferred].

| file | what |
|---|---|
| `eps_vbf.py` | container builder/parser: `app`, `driver`, `show` |
| `eps_uds_flash.py` | `Transport` interface, ISO-TP, UDS, `EpsFlasher`, `recover()`, `--dry-run` |
| `boot_model.py` | pure-Python model of the boot's download behaviour, implements `Transport` |
| `transport_panda.py` | panda transport; raises unless `EPS_FLASH_I_HAVE_A_BENCH_UNIT=1`; never run |
| `test_flash.py`, `test_retry.py` | 38 pytest tests (stand-in images without inputs, your image with `SH2A_IMAGE`) |

The security-access key and the download byte cipher are not in this repository. `eps_vbf.use_image()` reads them
from the source image's boot block with `../image_secrets.py` whenever a container is built or a flash is planned.

## Usage

```bash
python3 -m pytest -q mazda/flash/container              # 38 passed, about 1 min [tested]

python3 eps_vbf.py app CURRENT.bin TARGET.bin update.vbf            # minimal: only the 64 KB blocks that differ
python3 eps_vbf.py app TARGET.bin CURRENT.bin restore.vbf           # the way back
python3 eps_vbf.py app CURRENT.bin TARGET.bin full.vbf --mode full  # all of 0xC000-0x5FFFF
python3 eps_vbf.py driver ../driver/flashdrv.bin driver.vbf         # the RAM flash driver
python3 eps_vbf.py show update.vbf

# frame-level plan, simulated against boot_model primed with the unit's dump:
python3 eps_uds_flash.py --dry-run --vbf update.vbf --source CURRENT.bin --target-dump UNIT_DUMP.bin --driver-vbf driver.vbf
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

The one case this does not cover needs two faults: a guard erase that stops partway with 0x5FFFE still B7C8, then a
second cut inside a later Writ-less window. The real boot then starts a broken application, which resets on the
external watchdog about every 72 ms; `recover()` gets back in through the boot's start-up window after each reset
and the full re-flash completes [tested on a constructed state; `../integration/uds/RESULTS.md`, critical finding 1].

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
- `7F xx 78` extends the wait to P2* (3 s, below the boot's 5 s S3), repeatedly, up to 180 s per request. Other NRCs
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
