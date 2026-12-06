# CX-5 EPS (KSD5): first contact checklist (bench unit)

Operator checklist for the first session of the UDS flasher and RAM driver (`container/`, `driver/`) on a real unit. Nothing in
this directory has been run on hardware. Every step names the command, what a pass looks like, when to stop, and
what state the unit is in if you stop there. Do the steps in order, one session per day at most for the
destructive ones, and do not skip ahead on a pass that "looks fine".

All commands run from `mazda/flash/container/`. Model rehearsal: replace `--panda --bus N` with `--model IMAGE` (and
`--yes` for the flash prompts) to run the whole list against `boot_model.py` first. The real run needs
`EPS_FLASH_I_HAVE_A_BENCH_UNIT=1`, openpilot stopped, and the panda in a safety mode that allows TX on 0x730.

## 0. Rules for the whole session

- **Bench supply only** (current-limited, about 13 V), never ignition-switched car power. A brown-out during P/E is
  the one failure the software cannot handle (manual p.981).
- **100 program/erase cycles per block are guaranteed** (manual p.1109, NPEC). The flasher counts every erase per
  block in `unit_cycles.json` (one file per physical unit; copy it with the unit's dumps) and refuses past 90. Keep
  rehearsals small: this checklist uses 0x50000 four times and 0x30000 and the patch blocks twice each.
- **Any abort after an erase: power-cycle before anything else.** The flasher resumes only from a unit that has
  been reset (`22 D100` = 01) or right after `recover()`. Never retry a failed request in place. This covers the
  FCU firmware error 0x3009 (FCUERR / FRDTCT / FRCRCT), 0x3004 (timeout) and 0x3005-0x3008: the boot copies the FCU
  firmware and notifies the clock again at reset.
- The FRESET hold time tRESW2 is **not specified** in the hardware manual. The driver holds 200 us (Mazda's own
  kernel about 20 us). Open question; nothing here can check it.
- Erased code flash is assumed to read FFFF [inferred]. Step 7 checks it on one block before anything depends on it.
- Stop conditions below mean: stop the session, keep the unit powered or not as stated, copy the log, and analyse
  offline before touching the unit again.

## 1. Passive read (no programming session)

| | |
|---|---|
| command | `python3 ../tools/ccp_eps_backup.py --dump code_1.bin` and again `--dump code_2.bin`; `--dflash dflash_1.bin` and `dflash_2.bin` (10 s after power-on); then `python3 bench.py --panda --bus N read` |
| expect | both code dumps identical, sha256 equal to the known KSD5 image or a known per-unit variant; data-flash passes agree (`--compare`); `read` prints F188 `KSD5-3210X-C-00` and F111 |
| stop if | dumps differ from each other; F188 is not KSD5-3210X-C; no answer on 0x730 |
| state if stopped | unchanged, application running |

Keep `code_1.bin` as this unit's restore image. Build the target from it (`../fix_checksums.py` reseals a modified
copy), then the containers from the pair: `eps_vbf.py app code_1.bin target.bin out/patch.vbf` and
`eps_vbf.py app target.bin code_1.bin out/restore.vbf`.

## 2. Boot window, no download

| | |
|---|---|
| command | `python3 bench.py --panda --bus N window --n 3` and switch the bench supply off and on when prompted |
| expect | each attempt: `recover(): in the boot programming session`, boot ids (KJ01-3210X-A), `D100 02`, `11 01` positive, then the application answers F188 again |
| stop if | the window is not caught within 60 s; the boot ids are not KJ01; the application does not come back after `11 01` (power-cycle once; if it still does not, stop) |
| state if stopped | boot session without any download: a power cycle returns to the application (no "Writ" was ever written) |

## 3. Driver download only (no driver call)

| | |
|---|---|
| command | `python3 bench.py --panda --bus N driver-only` |
| expect | `10 02`, `27` unlock, `34`/`36`/`37` of the production driver to 0xFFF80000 with the `37` CRC matching, `10 02` positive |
| stop if | unlock refused (NRC 35/36: wrong key; do not repeat more than once, the boot locks out); CRC mismatch; any NRC |
| state if stopped | boot session, driver in RAM not called, FCU untouched; power cycle -> application |

## 4. Device name (product-information MAT)

| | |
|---|---|
| command | `python3 bench.py --panda --bus N device` |
| expect | `device: R5F72A07` (the PIM07 variant's `31 01 03 01` positive, the PIM08 one not run) |
| stop if | `R5F72A08` or `other`: the block map and timing assumptions (manual Fig. 24.2 / Table 30.25) are then unproven for this part, stop and re-plan. NRC 22 on both can also mean EEPRE gates the MAT read; record it, it is not a pass |
| state if stopped | boot session, FCU in read mode (variant enters no P/E), nothing written; power cycle -> application |

## 5. Init diagnostic ladder

| | |
|---|---|
| command | `python3 bench.py --panda --bus N diag` |
| expect | `first failing init stage: None`, eight results all `71 01 03 01 10` (stages 1-7 diagnostic variants, 8 = production driver incl. the PBAN 10 MHz notification) |
| stop if | any stage fails: it names the check (1 self checksum, 2 callback pointer, 3 FCU idle, 4 RAM copy, 5 clock PBAD, 6 CMT1, 7 ROM P/E entry/exit, 8 notification). Do not continue to any erase |
| state if stopped | boot session, no erase issued, "Writ" not set; power cycle -> application |

## 6. Verify (read-only CRC of every table entry)

| | |
|---|---|
| command | `python3 bench.py --panda --bus N verify code_1.bin` |
| expect | nine lines `CRC xxxx ok` (0x8000, 0xA000, 0xC000, 0xE000, 0x10000 .. 0x50000) and `words 0xC000=4837 0x5FFFE=B7C8 valid=True`; the unit returns to the application |
| stop if | any entry DIFFERS (dump and unit disagree, or the boot's CRC differs from ours) |
| state if stopped | unchanged |

## 7. First erase: guard block 0x50000 plus a same-content 0x30000 rewrite

The erase-block map of the R5F72A07 is not in the manual (Fig. 24.2 is the 512 KB part). This step uses 64 KB
blocks away from the 8 KB region and away from 0x10000 (the 8 KB/64 KB boundary), with identical content.

| | |
|---|---|
| command | `python3 eps_vbf.py rewrite code_1.bin same30.vbf --blocks 0x30000`, then `python3 bench.py --panda --bus N flash same30.vbf code_1.bin code_1.bin` and type YES at the prompt |
| expect | pre-flight all nine entries S; `FF00 0x50000` then `M1: 0x5FFFE reads FFFF` and `M2: neighbour 0x40000 unchanged`; `FF00 0x30000`, `M2: 0x20000 / 0x40000 unchanged`; downloads 0x30000 then 0x50000, each `37` CRC equal; `0304` returns 02; `11 01`; application answers F188 unchanged; `unit_cycles.json` shows 0x30000: 1, 0x50000: 1 |
| stop if | any NRC or abort; 0x5FFFE does not read FFFF after its erase; any M2 neighbour change (block map differs from the table: a physical block is bigger than the entry) |
| state if stopped | after an FF00: "Writ" is set, the unit stays in the boot at every reset, the application cannot start. Power cycle, then `flash same30.vbf code_1.bin code_1.bin --resume` (re-erases every block it writes; takes the guard path if the markers are valid over damaged content). Before an FF00: as step 6 |

Then, before anything else:
1. `python3 bench.py --panda --bus N verify code_1.bin`: all nine entries ok (FF01 cannot see outside the table).
2. Power cycle, application running, `python3 ../tools/ccp_eps_backup.py --dump code_3.bin`: `code_3.bin` must
   equal `code_1.bin` **including 0x0-0x7FFF (the boot block) and 0x8000-0xFFFF**. This is the only check of the
   boot block: it is not a table entry, so neither FF01 nor `35` can read it from the boot session.
3. Stop condition: any byte difference. State: depends on where; a difference in 0x0-0x7FFF means the boot block was
   touched and only SCI boot mode can recover the unit if it is ever lost. Do not continue.

What the boot session cannot check: the boot block 0x0-0x7FFF; data flash (only the boot's own "Writ" step uses
it); the erase-block size itself (only indirectly, through unchanged neighbours); the device's actual block map
below 0x10000; tRESW2; marginal cells after an interrupted erase (they can read correctly once).

## 8. Same-content rewrite next to 0x10000 (only after step 7 passed in full)

| | |
|---|---|
| command | `python3 eps_vbf.py rewrite code_1.bin same10.vbf --blocks 0x10000`, then `flash same10.vbf code_1.bin code_1.bin` |
| expect | as step 7, with `M2: neighbours 0xE000 / 0x20000 unchanged`; then verify and a CCP dump equal to `code_1.bin` |
| stop if | as step 7; especially any change at 0xE000 or below |
| state if stopped | as step 7 |

The 8 KB entries (0xC000, 0xE000) and the CCP kernel area (0x8000-0xBFFF, refused by the driver's default policy)
are never rewritten in this checklist. A target that changes only 64 KB blocks does not need them.

## 9. Target flash

| | |
|---|---|
| command | `python3 bench.py --panda --bus N flash out/patch.vbf code_1.bin code_1.bin` (VBFs from step 1) |
| expect | pre-flight all S; guard erase first, written last; M1 / M2 lines; every `37` CRC equal; `0304` 02; application answers F188 of the target image; `verify target.bin` all ok; CCP dump equals `target.bin` |
| stop if | any abort or mismatch |
| state if stopped | as step 7 (Writ set after the first FF00): power cycle, `flash out/patch.vbf code_1.bin code_1.bin --resume`, or restore with step 10 |

## 10. Restore

| | |
|---|---|
| command | `python3 bench.py --panda --bus N flash out/restore.vbf target.bin target.bin` |
| expect | ends with F188 of `code_1.bin`; `verify code_1.bin` all ok; CCP dump equals `code_1.bin` |
| stop if | as step 9 |
| state if stopped | as step 7; resume with `--resume` |

## 11. Power cuts (last, and only on a spare unit)

Each cut costs erase cycles on 0x50000 and the patch blocks; at most three cuts per session.

| | |
|---|---|
| command | step 9's command; cut the bench supply (a) during the first FF00 (0x50000), (b) during the download of the second block, (c) right after the `37` of the last block. After each: power on, `window` step to reach the boot, then `flash out/patch.vbf code_1.bin code_1.bin --recovered` (or `--resume` after a plain reset) |
| expect | after every cut the unit stays in the boot (application does not start); the resume ends at the target image; `unit_cycles.json` grows by one per written block per run |
| stop if | the application starts with mixed content (`verify` shows entries from both images), or the window cannot be caught |
| state if stopped | in the boot with "Writ" set, or an application that starts and crash-loops (review M4: the boot window is still reachable through the external-watchdog reset loop with `window`, 10/10 in the emulator) |

If the window step cannot reach the boot at all and the application does not run: stop, power off, do not
retry in a loop. The unit then needs the SCI boot-mode route, which is not built.

## Open questions this checklist cannot answer

- R5F72A07 erase-block map (step 7 and 8 test only that the table entries behave as blocks).
- tRESW2, and the external watchdog's RESET# pulse during a hung P/E (manual p.981).
- Whether NMI is wired on the PCB (the driver's RAM VBR covers it either way).
- Erased code flash reading FFFF on this part (step 7 reads 0x5FFFE once).
- Whether EEPRE gates the product-MAT read (step 4).
