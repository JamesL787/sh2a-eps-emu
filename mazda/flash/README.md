# Mazda CX-5 EPS flash tooling

Tools to read and rewrite the code flash of a 2022 Mazda CX-5 EPS (R5F72A07, 384 KiB code flash, boot
KJ01-3210X-A-00, app KSD5-3210X-C-00), and the emulator runs that check them against the unit's own boot, app and
CCP kernel code. **Nothing here has been run on a car or a bench unit.** Everything below marked proven is proven in
the emulator only.

The repository ships no firmware, dumps, keys or cipher tables. You bring your own image of the unit:

- the level 01 security-access secret is read from the image's boot block (the key routine stores it as five
  immediates); the generic 24-bit LFSR key algorithm is code (`image_secrets.lfsr_key`);
- the two 256-entry download byte tables are made by running the boot's own byte routines (0xA00 file->flash and
  0xA34 flash->file in KJ01) on the emulator core for every byte, and are accepted only if they are bijections and
  each other's inverse;
- the CCP UNLOCK constant of the application is solved from the output of its key routine (0x377EA) on the core.

`image_secrets.py` does all three, in memory only. `synth.py` builds a stand-in image with made-up values for the
tests, so every test without inputs runs on that. Inputs are listed in `inputs.py`.

| path | what |
|---|---|
| `image_secrets.py`, `synth.py`, `inputs.py` | key and cipher from your image; stand-in images; input variables |
| `fix_checksums.py` | verify / reseal the image's CRC-32s, word sum and validity words; transfer CRC-16 |
| `driver/` | RAM flash driver for the KJ01 boot (`flashdrv.s`, all variants built byte for byte by `build.py`), design notes |
| `container/` | update containers between two of your images, UDS flasher, boot model (`container/README.md`) |
| `ccp/` | CCP client for Mazda's flash kernel, kernel model, route analysis (`ccp/CCP_ROUTE.md`) |
| `tools/ccp_eps_backup.py` | keyless read-only CCP backup of code and data flash |
| `integration/uds/`, `integration/ccp/` | the same tools against the real code in the emulator, with `RESULTS.md` |
| `FIRST_CONTACT.md` | the bench procedure for a first session on a real unit, step by step with stop conditions |

Emulator side: `sh2a_emu/flash_model.py` (code flash program/erase), `sh2a_emu/mazda_flash_harness.py` (boot-mode
harness with the external watchdog on PA5), `FLASH_EMU.md`.

## Which route writes

**UDS through the KJ01 boot writes; CCP reads and verifies.** Mazda's own reflash of this ECU is the UDS sequence
(`10 02`, `27`, driver download, `31 01 0301`, `FF00`, downloads, `0304`). We do not use the CCP kernel to write
because:

1. The kernel has no "Writ" marker. It is reachable only through a running application that passes its word sum,
   so a power loss inside a block leaves a unit that only the boot's start-up window answers. The UDS route
   recovers from that itself; the CCP route needs the UDS route to recover anyway.
2. The kernel's first command is the CLEAR_MEMORY that the app hands over, so first contact with the kernel on a car
   already erases a block (unless the hand-over race is won).
3. Its normal session end, PROGRAM size 0, erases the whole 2 KB data-flash block 0x80107000 with the external
   watchdog unfed for about 70 ms. The client no longer sends it.
4. The interruption campaign on the real kernel code (step 6 of `integration/ccp/RESULTS.md`) did not complete;
   the CCP interruption table is model-only.

CCP stays useful for the backup before any write (`tools/ccp_eps_backup.py`) and for an independent read-back
after one.

## Status

| item | state |
|---|---|
| key and cipher derived from the image | proven on our CX-5 image: key equal to the boot's own routine for 2000 random seeds, tables bijective and inverse; same routines found in a 2018 Mazda3 boot |
| code flash program/erase model | Table 30.25 timing, block map of the R5F72A07, lock bits, strict on anything unmodelled; `flash_selftest.py` PASS |
| RAM flash driver (`driver/flashdrv.bin`) | v1.2, 0x800 bytes (the boot's limit, no room left); it and its guard, diagnostic and device-name variants rebuild byte for byte to `SHA256SUMS`; 109/109 instruction-level checks; full flash on the real boot code in the emulator |
| driver and flasher reviews | done, fixes in (`driver/DESIGN.md` 12, `container/README.md` "Review fixes"): RAM vector table during P/E, FCU firmware error latched (0x3009), re-notification after every FRESET, bounded waits, guard-first resume, neighbour check after every erase, no program without an erase in the same session, P2* 4 s with keepalive, driver allow-list, per-unit erase-cycle count |
| hardware manual, open points | the part is an R5F72A07, which R01UH0164EJ0100 does not list (only the 256 KB and 512 KB parts), so the erase-block map and P/E timings are assumed from the 512 KB part; tRESW2 (FRESET hold) is unspecified, the driver holds 200 us; 100 program/erase cycles per block are guaranteed, the flasher refuses past 90 |
| residual double-fault exposure | marginal cells that read correctly after a cut erase and decay later; a CRC-16 collision (about 1 in 65536 per entry) on a damaged entry; a cut inside a data-flash command (covered by construction, not emulated); erased code flash reading FFFF and erase block = table entry are assumed until `FIRST_CONTACT.md` steps 7-8 check them |
| UDS flash, real boot + real driver | proven in the emulator with v1.2 and the guard-first sequence: stock to target and back, sha equal both ways, boot block untouched, Writ cleared |
| interruption campaign (UDS) | 57 cuts and faults on the real boot (v1.0): 52 re-flash to the target, 5 fall inside data-flash commands and are covered by 20 constructed states (0 bad). The one double fault that booted a broken app is closed by the guard-first resume (v1.2: cuts in the guard erase and in the first Writ-less window resume to target) |
| start-up window (`recover()`) | real boot answers `02 10 02` from 1.0 to 21.5 ms after power-on and after every watchdog reset |
| CCP backup and kernel flash | proven in the emulator end to end (sum-neutral and plain targets); interruption table model-only |
| on a real unit | **nothing**: lock bits, real erase/program times, the external watchdog's timeout, the companion IC while in boot or kernel, panda transport |

## Reproduce

```bash
python3 tests/test_smoke.py                                   # emulator, no inputs
python3 -m pytest -q mazda/flash                              # all flash tests; image tests skip without inputs

export SH2A_IMAGE=/path/to/your_cx5_code_flash.bin            # 0x60000 bytes
export SH2A_SRAM_DUMP=/path/to/your_cx5_sram.bin
export SH2A_EEPROM=/path/to/your_cx5_dataflash.bin
python3 -m pytest -q mazda/flash                              # same tests on your image
python3 sh2a_emu/flash_selftest.py                            # driver-level flash model checks
cd mazda/flash/integration/uds
python3 step1_flash.py --dir patch --driver real --lock-bits unlocked --out /tmp/p
python3 step1_flash.py --dir restore --driver real --lock-bits unlocked \
    --src-img /tmp/p/code_flash.bin --src-df /tmp/p/data_flash.bin --out /tmp/r
python3 review_checks.py diag; python3 review_checks.py guard  # review fixes on the real boot (also guardcut, ffcut DT)
python3 review_m4.py                                          # crash-looping app: recover() and a full flash
python3 ../../driver/sim_driver.py                            # driver v1.2 instruction-level scenarios
```

Without `MAZDA_TARGET_IMAGE` the target is `synth.make_target()` of your image: the F188 revision letter set to Z
and a spare word changed, checksums resealed.

## Safety

- Do not point any of this at a car. `container/transport_panda.py` refuses to open a panda unless
  `EPS_FLASH_I_HAVE_A_BENCH_UNIT=1`; it has never been run. Use a bench unit with a bench supply.
- Take two CCP backups of code and data flash first, and keep them. The data flash holds the unit's vehicle
  configuration; the boot never touches it, but nothing else restores it.
- Build containers from that unit's own backup. The flasher refuses a unit whose dump differs in any block it would
  erase, and checks again on the bus before the first erase.
- Lock bits of a real unit are unknown and the driver does not write FPROTR. A protected block makes the erase fail
  cleanly (tested by forcing it), but that is the emulator's reading of the manual.
- An image that passes its checksums is not a safe image: the boot starts any app whose validity words are right.
