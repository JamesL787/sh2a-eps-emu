# Code-flash reprogramming in the emulator (Mazda CX-5 2022 EPS, KJ01 boot / KSD5 app)

Emulator-only. Nothing here talks to a real ECU, panda or bus. Tags: **[manual]** Renesas R01UH0164EJ0100
(SH72A2/SH72A0 hardware manual, Rev.1.00) with section/page, **[read]** read in the image or listing,
**[tested]** observed by running the real image in this emulator, **[inferred]** assumption.

Files:

| File | What |
|---|---|
| `sh2a_emu/flash_model.py` | `RomFlash`: the code-flash array, erase-block map, per-page state, lock bits, Table 30.25 timing, boot-block flag |
| `sh2a_emu/periph.py` (class `FCU`) | FCU registers and the ROM P/E command state machine (active only when a `RomFlash` is attached) |
| `sh2a_emu/sh2a_core.c`, `sh2a.py` | `cpu.set_block(lo, hi, why)`: any CPU access (fetch, read, write) to a range stops the core (`blocked`) |
| `sh2a_emu/periph_core.c` | counts FCU-firmware DMA bytes (`pm_stat(13)`) so "firmware loaded" can be checked |
| `sh2a_emu/boot.py` | SLEEP while FENTRY0=1 is a strict stop (§24.9.2 (7)) |
| `sh2a_emu/mazda_flash_harness.py` | `FlashHarness`, `Transport`, `IsoTp`, smoke client |
| `sh2a_emu/stub_driver.py`, `sh2a_emu/stub_driver.bin` | EMU stub HIS driver (trap-based, no flash code, marker `EMU-STUB-NOT-FOR-HARDWARE`) |
| `sh2a_emu/stub_demo.py` | hand-driven UDS session with the stub; answers the boot-behaviour questions below |
| `sh2a_emu/flash_selftest.py` | runs Mazda's own CCP-kernel flash routines against the FCU model, plus misuse cases |
| `mazda/flash/image_secrets.py` | security-access key and download cipher, read from your image at run time |

The flash tools themselves (container builder, UDS flasher, RAM flash driver, CCP client) are in `mazda/flash/`; see
its README.

Normal replays are unchanged: without `fcu.attach_rom(...)` FENTRY0=1 is still a strict stop and the data-flash
path is the same. Checked: `replay.py stock29.pkl --dur 30` before and after all changes gives identical TX
frames (7699), identical RAM and identical result keys [tested].

## How to run

All inputs are yours; nothing is written back to them:

```bash
export SH2A_IMAGE=/path/to/eps_code_flash.bin      # 0x60000 bytes, boot KJ01-3210X-A-00 / app KSD5-3210X-C-00
export SH2A_SRAM_DUMP=/path/to/eps_sram_64k.bin    # RAM snapshot H'FFF80000-H'FFF8FFFF
export SH2A_EEPROM=/path/to/eps_dataflash_32k.bin  # data flash H'80100000-H'80107FFF
python3 sh2a_emu/stub_driver.py                       # rebuild + disassemble-check sh2a_emu/stub_driver.bin
python3 sh2a_emu/mazda_flash_harness.py smoke         # 10 02 via app and via start-up window, 27 01/02, 3E, 11 01  (~6 s)
python3 sh2a_emu/mazda_flash_harness.py stub-demo --out DIR   # full session with the stub driver (~6 s)
python3 sh2a_emu/flash_selftest.py                    # FCU model vs Mazda's CCP kernel + misuse cases (PASS)
```

The smoke client and the stub demo compute the `27 02` key with `mazda/flash/image_secrets.py` from the image being
run; the repository holds no key.

```python
import sys; sys.path.insert(0, "sh2a-eps-emu/sh2a_emu")
from mazda_flash_harness import FlashHarness, Transport, IsoTp, FlashEmuError, BootBlockTouched
h = FlashHarness()                    # SH2A_IMAGE etc.; power-on at t = 0; app starts after the boot's ~21 ms window
tp = h.transport()                    # Transport: send(arb_id, data) / recv(timeout_s) -> (id, data)|None / now() / sleep(s)
tp.send(0x730, bytes.fromhex("0210020000000000"))   # the boot needs DLC 8; the Transport sends what it is given
h.schedule_power_cycle(t)             # or h.power_cycle(), h.reset() (RAM kept), h.schedule_reset(t)
h.dump_code_flash("cf.bin"); h.dump_data_flash("df.bin"); h.save_image("img.bin")   # img.bin works with replay.py --img
```

- Time is emulated seconds since the first power-on; `recv` and `sleep` advance it. Frames go on bus 0;
  each sent frame completes one frame time (47 + 8*dlc bits at 500 kbit/s, no stuff bits) after the bus is free.
- `recv` returns EPS transmissions with id in `rx_ids` (default `{0x738}`; `rx_ids=None` = everything).
- `FlashHarness(..., stub_driver=True)` intercepts the stub's entry points. With `stub_driver=False` the
  downloaded driver runs as real SH-2A code against the FCU model (the intended use for a real driver).
- Options: `timing='typ'|'max'|'fast'` (Table 30.25 typ / max; fast = typ/100, test only), `strict=True`,
  `indeterminate='strict'|'erased'|'keep'|'zero'`, `allow_boot_block=False`, `lock_bits=None`,
  `ext_wdt_timeout=50e-3`, `eeprom_erased_read=0xFF` (None = stop on reading erased data flash).
- Errors: `FlashEmuError` (FCU misuse or something not modelled), `BootBlockTouched` (subclass; erase/program
  of 0x0-0x7FFF; `h.rom.boot_block_touched` is the flag either way), `HarnessStop` (any other emulator stop).
- After `11 01` (or any reset) the harness re-instantiates the MCU from the current code/data flash, so the
  application runs from the modified image. The application's companion-IC answers are learned per image
  hash (one scratch boot of ~1 s emulated time).
- Resets: power cycle = RAM re-seeded from the SRAM snapshot; reset = RAM kept (watchdog / pin reset).
  The internal WDT underflow (StrictStop "WDT underflow") is turned into a reset.

### External watchdog (PA5) [read + tested + inferred]

Both the boot (`wdt_kick` 0x22EE, every 1 ms tick) and the application (0x30C36, every 4 ms pass) toggle
FF464000 bit 5 next to the internal WDT refresh [read, tested]. The application resets itself by keeping the
internal WDT fed and **stopping PA5** (`shutdown_latch`, status byte 3 bit 3) [read]. Without an
external-watchdog model the application never resets after `10 02` or `11 01` [tested]. The harness samples
PA5 every 0.3 ms and resets the MCU after `ext_wdt_timeout` (default 50 ms) without a level change, armed after
two changes [inferred: the watchdog IC and its timeout are not documented]. The boot's `reset_by_hang`
(after `11 01`, `10 01`, S3 expiry) stops both, so its reset comes after min(ext timeout, internal WDT 131 ms).

## What is modelled, and from where

### Array and block map

- Erase blocks (Figure 24.2, p. 912) [manual]: EB00-EB07 8 KB at 0x00000-0x0FFFF, then 64 KB blocks from
  0x10000. The part is the 384 KB R5F72A07 (package marking), so the user MAT is 0x00000-0x5FFFF = EB00-EB12, the
  whole image. There is no array at 0x60000 and up; any P/E access there is a strict stop.
- Model block list: 0x0000, 0x2000, 0x4000, 0x6000, 0x8000, 0xA000, 0xC000, 0xE000 (8 KB),
  0x10000, 0x20000, 0x30000, 0x40000, 0x50000 (64 KB). The boot's memory table (0x5AA0) uses the same
  boundaries from 0x8000 up [read].
- P/E address = read address + H'8080 0000 (Figure 24.1) [manual].
- Per-page state: E erased this session, P programmed, U initial content (may have been programmed),
  X indeterminate. Erase sets the block to H'FF [inferred: the manual does not state the read value of erased
  ROM; it does say erased **EEPROM** reads undefined, §25.6.2 (3) p. 1015].
- **Over-programming is refused** (strict): programming a page that is not in state E raises, citing §24.9.2 (6)
  ("cannot be programmed twice without erase", result undefined). This includes all initial (U) pages: a page
  must be erased in this session before it is programmed. With `strict=False` the model stores the AND of old
  and new data and logs `OVERPROGRAM` (optimistic; hardware is undefined).
- Interrupted erase/program (FRESET, reset, power loss, WDT): target becomes X. At the next power-on
  `indeterminate='strict'` raises; the other policies pick an outcome (erased / keep / zero) to explore.
- NPEC = 100 erase cycles (Table 30.25): exceeding it in one session is logged as a warning.
- Lock bits (§24.6.3 (12)/(13)): unknown for this unit. Program/erase with FPROTR.FPROTCN=0 raises (outcome
  unpredictable). FPROTR = H'5501 (as Mazda's kernel does at 0x991E) bypasses them. Lock-bit program (77),
  lock-bit read 1/2 (71), P/E suspend (B0) and resume (D0 as first cycle) raise "not modelled".
- Boot block 0x0000-0x7FFF can be erased/programmed by the FCU model (the hardware allows it in user mode
  [manual: only the user boot MAT is boot-mode-only]); every such operation sets `boot_block_touched`, and the
  harness raises `BootBlockTouched` unless `allow_boot_block=True`.

### FCU registers and commands (§24.3, §24.6, Tables 24.13-24.16)

- FENTRYR (A902): word write with key H'AA; H'AA01 enters ROM P/E mode only when FRDY=1 and FENTRYR=0
  [manual]. Byte write or wrong key initialises it to 0 in hardware; the model raises instead (an accidental
  exit is never intended). H'0081 = FENTRYR setting error (ILGLERR). A nonzero value while nonzero raises.
  Entering also requires the FCU firmware in FCU RAM (§24.6.3 (1)). Leaving with error bits latched raises
  (Figure 24.16 needs a status clear first).
- FPROTR (A904): key H'55, set only while FENTRYR != 0, cleared on exit and by FRESET.
- FRESETR (A906): H'CC01 aborts P/E and resets FSTATR0/1, FENTRYR, FPROTR, FCMDR, FPESTAT, PBAN (the *1
  registers of Table 24.3); arrays and FCU RAM are kept. ROM and EEPROM are blocked while FRESET=1. Hold time
  is recorded (Mazda's kernel holds ~20 us) but not judged (tRESW2 is not given in the manual).
  FRESET (or a power loss) during a **data-flash** command raises: data-flash indeterminate state is not modelled.
- FCURAME (A854): key H'C4. FCU firmware area H'0040 2000-3FFF reads deterministic placeholder bytes (the real
  firmware is in no dump); a CPU copy into FCU RAM H'80FF 8000 needs FCRME=1 and FENTRYR=0 and is checked byte
  by byte; the boot's DMA copy is counted in C. Either counts as "firmware loaded".
- PBAN (A938) and the peripheral clock notification (E9, 03, 0F0F x3 word, D0): accepted only if
  **PBAN == f(PBA) in MHz from the emulated CPG (PBCDR) at that moment** and 8 <= PBAN <= 40, else a loud stop
  (§24.3.15: a wrong value may corrupt ROM data). Program/erase additionally require a notification since the
  last FCU/MCU reset whose value still equals the current f(PBA). Duration tPCAN = 3000 us / f(PBA)[MHz]
  (60 us @ 50 MHz, 120 us @ 25 MHz, Figure 24.18 note) [manual for the two points, inferred in between].
- Program (E8, 80, 128 words, D0) [manual]: first data word address 256-aligned; words must go to WA+2k
  (Mazda's kernel pattern; other patterns raise as not modelled); wrong second cycle / final cycle = ILGLERR.
  Duration tP256 typ 2 ms / max 12 ms.
- Block erase (20, D0 at an address in the block): tE8K typ 50 / max 150 ms, tE64K typ 400 / max 1120 ms.
- Status read (70), normal mode (FF), status clear (50; ILGLERR survives while FASTAT error bits are set,
  §24.6.3 (10)). Undefined command codes = ILGLERR. Any command while FRDY=0 = ILGLERR (strict: raise).
  First cycle written as a word raises (not modelled).
- ROM P/E mode reads: CPU access to 0x0-0x7FFFF (fetch or data) stops the core (`blocked`; hardware: ROM
  access error, ILGLERR + command lock, Table 24.16). P/E-area reads return FSTATR0 in status-read mode, an access
  error in normal mode. EEPROM reads in ROM P/E mode raise (§25.6.2 (1)). SLEEP in ROM P/E raises (§24.9.2 (7)).
- Strict mode raises on every error condition; with `strict=False` the error bits ILGLERR/PRGERR/ERSERR, FASTAT
  and FPESTAT (01/02/11/12) are latched like hardware and recorded in `h.rom.errors`.
- FRDY timing: commands complete after their duration in emulated time; FRDY=0 meanwhile.

### Clocks (asked: PCKAR/PBAN in boot vs app) [tested + read]

| Context | PBCDR | f(PBA) | PBAN notified |
|---|---|---|---|
| boot (`clock_init` 0x4C6C, `fcu_init` 0x4EC8) | 0x33130000 (/8) | 10 MHz | 10 (0x0A) |
| application, t = 1 s | 0x11130000 (/2) | 40 MHz | 40 (0x28) |
| CCP kernel (own sys_init 0xA852/0xA860) | 0x11110000 (/2) [read] | 40 MHz | 0x28 (0x9922, 0xAA08) |

Emulator values [tested]: boot `pba_div` 8, PBAN 10, notification accepted; app `pba_div` 2, PBAN 40,
accepted. f(SYS) = 8 x f(XIN) = 80 MHz (XIN 10 MHz [inferred], consistent with 500 kbit/s CAN from the boot's
bit timing at 10 MHz). So there is no conflict: each context notifies its own clock. The boot and the kernel clock
setups are not the same (boot CCDR 0x22 / PBCDR 0x33130000, kernel CCDR 0x00 / PBCDR 0x11110000), and neither the
kernel nor the app writes PBAN 0x0A. **A driver running under
the KJ01 boot must notify PBAN = 10**; copying the kernel's 0x28 into a boot-hosted driver is refused by the
model (`flash_selftest.py` case 5) [tested].

### Validation against Mazda's own code [tested]

`flash_selftest.py` copies the CCP kernel (image 0x9000-0x9BFB) to RAM 0xFFF86000 in a running EPS and calls
`flash_init` (FRESET, CPU copy of the FCU firmware), `flash_erase_block(0xA000)` (FRESET, AA01, FPROTR 5501,
PBAN 0x28, E9 notification, 20/D0, FRDY poll with delay(1000)), 256 x `flash_put_byte`, `flash_flush`
(E8/80/128 words/D0). Under the app's clocks the model accepts all of it without complaint: erase 50.0 ms,
program 2.0 ms (typ), page equals the original, rest of the block H'FF. Misuse refused: program without erase,
program twice, ROM fetch in P/E, erase in the boot block, the kernel under the boot's clocks.

## EMU stub driver

`stub_driver.bin` (96 bytes, load address 0xFFF80000):

```
+00  01 00 50 22                    header checked by the boot (0x3BF0): [0]=01 [2]=50 [3]=22
+04  FFF80040 init  +08 FFF80048 deinit  +0C FFF80050 erase  +10 FFF80058 write
+14  "EMU-STUB-NOT-FOR-HARDWARE"
+40  c320 trapa #0x20 / 000b rts / e000 mov #0,r0 / 0009 nop      init
+48  c321 ...  deinit,  +50 c322 ... erase,  +58 c323 ... write
```

Hand-assembled in `stub_driver.py`, checked by its own decoder (SH-2A encodings TRAPA 1100 0011 iiii iiii,
RTS 0x000B, MOV #imm,Rn 1110 nnnn iiii iiii, NOP 0x0009) and by running it in the core [tested]. The harness
stops at each `trapa` (it is never executed), does the operation on `RomFlash` directly, writes 0 to the
parameter block error code (0xFFF80D98), sets r0 = 0 and resumes at the `rts`. Erase must cover whole erase
blocks (else refused); write must be exactly one 256-byte page into an erased page. Stub operations take no
emulated time and bypass the FCU registers, so they cannot be interrupted and do not test FCU usage; for that
run a real driver with `stub_driver=False`. On hardware the trapa would vector to the boot's `bra .` (0x93E) and
the watchdog would reset the ECU; it must still never be sent to one.

## Boot behaviour measured with the harness (answers for the flasher) [tested unless marked]

Measured with `stub_demo.py` and small scripts on the real KJ01 boot code; timing `typ`, ext watchdog 50 ms.

1. **FF00 and the "Writ" flag.** Every `31 01 FF00` first blank-checks data flash 0x6008 (8 bytes). If blank
   it programs "Writ\0\0\0\0" directly; if not blank (second and later FF00 in a session, or Writ left from an
   earlier session) it **erases the whole 2 KB data-flash block 0x6000-0x67FF and then reprograms Writ**. The
   driver's erase is called only after Writ is programmed. Window with no Writ on a repeated FF00: from the
   data-flash erase command to the end of the Writ program, **72.2 ms + 0.4 ms** (EEPROM erase 70 ms typ in the
   model). If power is lost in that window after an earlier FF00 already erased code flash, Writ is gone while
   the code is damaged: the boot then decides by the 0xC000 / 0x5FFFE words only (no CRC), so a damaged
   image with intact marker words would be started; recovery is then only through the start-up window.
   Responses: first FF00 7.0 ms, repeated FF00 77.3 ms (stub erase is instant; add the real erase time).
2. **Does the driver count toward 0304's ">= 2 segments"? Yes.** The segment counter 0xFFF80CAC is 1 after the
   driver download. Driver only, then FF00, then `31 01 03 04` -> `71 01 03 04 10 01` and Writ stays set.
   Driver + one data segment (counter 2) -> `71 01 03 04 10 02` and Writ is removed (by erasing block
   0x6000-0x67FF, then a blank check).
3. **9th download in one session: NRC 0x31** (`7F 34 31`). The counter includes the driver: driver + 7 data
   segments are accepted, the 8th data segment is refused. `10 02` resets the counter to 0 but also wipes the
   driver (re-download and `31 01 0301` needed).
4. **CRC returned by 37 is computed from flash read-back.** With a test stub that stores byte 0 of each page
   inverted, `37` returned 0x8141 = CRC of the stored bytes, not 0x41E8 = CRC of the sent bytes; FF01 over the
   same range returned the same 0x8141. (For 0xC000 and up the CRC is over the re-obfuscated file form [read].) **FF01 needs an initialised driver:** right after `10 02` (driver wiped) `31 01 FF01` ->
   `7F 31 22`.
5. **Back-to-back consecutive frames at STmin 0 are taken.** 0x2000 bytes as 0x402-byte `36` requests with
   frames 222 us apart (500 kbit/s, no gaps): no lost frames (`rx_lost` empty), all `76` positive. During
   reception the boot polls the CAN mailbox every 9 us median, p99 25 us; no tester frame fell into any poll gap
   longer than 200 us. Margin about 9x per frame [tested in the emulator; the emulator's instruction timing is
   approximate, so real-hardware margin is inferred]. The boot's FC is `30 00 00`. Do not send the next request
   before the response: while the driver works the boot only runs tick_service and does not poll CAN.
6. **10 02 to the running application until the boot's 50 02: 116.5 ms + external-watchdog timeout**
   (136.5 / 166.5 / 316.5 ms with 20 / 50 / 200 ms). The application first answers `7F 10 78` (~40 ms),
   writes 0xAA551002 to data flash 0x6000, stops PA5, the external watchdog resets the MCU, and the boot sends
   `50 02 00 19 01 F4` unsolicited. The external watchdog's timeout is unknown [inferred], so a flasher should
   wait at least ~0.5 s for the `50 02` (P2* from the app is 5 s). **Boot tick = 1 ms**: CMT0 CMCOR0 = 1250,
   CMCSR0 = 0x40 (Pphi/8), f(PBA) 10 MHz -> 1 kHz; PA5 toggles every 1.0 ms [tested].
   Start-up window: the boot answered `02 10 02` on 0x730 2.25 ms after power-on in the emulator (sent every 1 ms).
7. **Erased code flash at 0x5FFFE reads 0xFFFF in the model** [inferred]. The manual gives no read value for
   erased ROM (it says erased EEPROM reads undefined, §25.6.2 (3)); unprogrammed areas of the shipped image are
   all H'FF. Either way 0xFFFF is neither 0xB7C8 nor 0x4837, so the application counts as invalid until the
   last 64 KB block is programmed.
8. **FF00 and 0304 erase only data-flash block 0x6000-0x67FF** (the 2 KB block holding 0x6000 and 0x6008),
   never 0x6800 [tested]. That block also holds the 0xAA551002 request word at 0x6000. Data-flash erase blocks are
   2 KB (§25 and the EEPROM characteristics table, tE2K_E 70 ms typ) [manual].

Other observations:

- The boot never reads erased data-flash cells: it blank-checks 0x6000 and 0x6008 first. A run with
  `eeprom_erased_read=None` (strict) after FF00 passes power-on and a new session [tested]. The application
  does read erased cells (e.g. 0x6806, 0x480D..); the harness returns H'FF there by default, hardware returns
  undefined values [manual §25.6.2 (3)].
- `10 02` inside the boot answers `50 02` without a reset; `11 01` -> `51 01`, then `reset_by_hang`.
- Full stub session (`stub-demo`): driver, 0301, FF00 0x8000, download of the original bytes, 0304 ->
  valid, 11 01 -> application runs (0x086/0x240/0x241 cyclic), final code flash sha256 equal to the original,
  `boot_block_touched` False.

## Not modelled (each raises unless noted)

- 512 KB parts (EB13/EB14); lock-bit values (bypass with FPROTCN=1); lock-bit program/read; P/E
  suspend/resume; user boot MAT and boot mode (SCI); ROMMAT switching beyond the existing register; the real
  FCU firmware bytes (placeholder pattern); FCU RAM ECC errors (FSTATR1 always 0); FAEINT / FIFERR interrupts;
  data-flash indeterminate state after an interrupted data-flash command; the EEPROM P/E sequence beyond what
  the boot/app use (unchanged from before).
- ROM cache (RCCR 0xFFFC1400, 16-byte lines): reprogrammed ROM is visible to the CPU at once in the model.
  On hardware stale lines may survive; a driver should flush the ROM cache (RCF) after P/E. Not checked.
- Data-dependent P/E times (Table 30.25 note 1): typ or max only.
- Stub driver operations are instant and bypass the FCU.
- Data flash bytes programmed as H'FF read back as erased after a harness reset (the written mask is rebuilt
  from the bytes).

## Rules a real driver must follow (from the manual, Mazda's kernel and this model)

1. Run entirely from RAM with interrupts masked; touch no ROM (code, literal pools, ROM tables, the boot's ROM
   `tick_service`) between FENTRYR=AA01 and FENTRYR=AA00. The boot calls ROM `tick_service` (0x4A58) between
   pages, so **leave ROM P/E mode before returning** from every erase/write call; use the watchdog callback at
   param+0x14 (RAM 0xFFF80DF0) while waiting.
2. Keep both watchdogs fed while waiting: internal WDT (FF468003 = 00 then FF) within ~131 ms and PA5 toggles
   (the RAM `tick_service` does both). A 64 KB erase is 400 ms typ / 1120 ms max.
3. Firmware must be in FCU RAM (the boot loaded it by DMA at start-up; reload after FCUERR).
4. Notify the real f(PBA): **PBAN = 10 under the KJ01 boot**, then E9/03/0F0F x3/D0 and wait FRDY. Not 0x28.
5. FPROTR = H'5501 after AA01 (lock bits of this unit are unknown).
6. Program in 256-byte pages at 256-byte aligned addresses: E8, 80, 128 words at WA+2k, D0; only into erased
   pages; never program a page twice without erasing its block.
7. Erase whole blocks (8 KB below 0x10000, 64 KB above); the boot hands the driver arbitrary addr/len within a
   table entry.
8. Poll FRDY; on ILGLERR/ERSERR/PRGERR clear FASTAT, issue 50, then report the error (non-zero param+4).
   Never leave P/E mode with an error latched.
9. No SLEEP; no FRESET or reset while FRDY=0 unless intended (the area becomes undefined).
10. Never touch 0x0-0x7FFF (boot block); there is nothing at 0x60000 and up.
11. Return error code 0 in param+4 (u16) only on success; the boot checks it per page.
12. Flush the ROM cache after programming if the boot or app will execute the new code without a reset.
