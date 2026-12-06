# KSD5 EPS RAM flash driver (KJ01 boot), design and evidence

Target: Renesas SH72A0 (SH-2A), boot KJ01-3210X-A-00, app KSD5-3210X-C-00. The driver is downloaded by
`34`/`36`/`37` to 0xFFF80000 and called by the boot's HIS flash interface. Nothing here has run on hardware. It has
run in this repository's emulator against the real KJ01 boot (`../integration/uds/RESULTS.md`); sections 1-9 were
written before that run and section 10 lists what it checked. Tags: **[read]** seen in the stock image (sha256
a7cb3861...) or the Renesas manual R01UH0164EJ0100, **[tested]** checked by a script, **[inferred]** reasoning.
An independent review of the driver source found nothing critical or high; it and a review against the hardware
manual led to v1.2, described in section 12, which is current where sections 1-11 (written for v1.0) disagree.

## 1. Result

| item | value |
|---|---|
| design | B: new driver linked for 0xFFF80000 (fixed address), assembled here (`flashdrv.s` -> `sh2asm.py`) |
| `flashdrv.bin` | v1.2: 0x800 bytes (the limit, no margin left), sha256 `cabd6ea9...`, v1.0 was 0x7D4; header `01 00 50 22`, entries init 0xFFF80024, deinit 0xFFF8002A, erase 0xFFF80030, write 0xFFF80036, checksum long +0x20 (sum of all longs = 0) [tested] |
| hard range | refuses anything not fully inside 0x8000..0x5FFFF, error 0x2001, no FCU access [tested in sim] |
| default policy | refuses anything not fully inside 0xC000..0x5FFFF, error 0x2002 (CCP kernel block 0x8000-0xBFFF kept) [tested in sim] |
| PBAN | 10 (0x0A), gated by a PBCDR check at init [read + tested in sim] |
| time base | CMT1 counter (f(PBA)/8 = 1.25 MHz), every wait also has an iteration cap |

Checks run: `python3 build.py`, `python3 test_sh2asm.py` (assembler matches 9830 image instructions, 0 mismatches;
disassembler round trip 10684), `python3 selfcheck.py` (static checks on the bytes, PASS; mutation-tested: header,
range constants, callback literal, RA literal and random corruption all caught), `python3 sim_driver.py`
(43/43 scenarios against our own manual-derived FCU model; see section 9 for what that does and does not prove).

## 2. Peripheral clock: boot and app clock setups differ (settled)

**The boot and the app/kernel run different clocks. The driver runs under the boot's: f(PBA) = 10 MHz, PBAN = 10.**

| context | CCDR (0xFF46E804) | PBCDR (0xFF46E808) | f(CPU) | f(PBA) | PBAN written | evidence |
|---|---|---|---|---|---|---|
| boot `clock_init` | 0x22 @0x4C5E | 0x33130000 @0x4C6C (PBAD=3, /8) | 20 MHz | 10 MHz | 0x0A @0x4EC8 | [read] |
| app | 0x00 @0x2F418 | 0x11130000 @0x2F426 (PBAD=1, /2) | 80 MHz | 40 MHz | 0x28 @0x2F8DC | [read] |
| CCP kernel `sys_init` | 0x00 @0xA852 | 0x11110000 @0xA860 (PBAD=1, /2) | 80 MHz | 40 MHz | 0x28 @0xAA08 and @0x9922 (`fcu_enter_pe`) | [read] |

- Manual p. 82-84 [read]: CCDR CPUD/BUSD b1-0/b5-4 = /1,/2,/4,/8; PBCDR PBAD b25-24: 1 = /2, 2 = /4, 3 = /8;
  f(SYS) = f(PLL); SH72A0 f(PLL) = 8 x f(XIN), f(XIN) 8 or 10 MHz (p. 69, 5.3.3).
- f(XIN) = 10 MHz, so f(PLL) = 80 MHz [inferred, two independent ways]: (1) each context's own PBAN equals its
  f(PBA) only with 80 MHz (80/8 = 10 in boot, 80/2 = 40 in app and kernel); (2) the boot CAN timing (prescaler 1,
  20 tq) gives 500 kbit/s from 10 MHz and the app's (BRP 4, 20 tq) from 40 MHz. App CAN at 500 kbit/s works on the
  car, which supports (2) for the app side.
- Boot also notifies the FCU itself with 10 MHz: E9 03 0F0F x3 D0 at 0x80100000 (data-flash P/E) at 0x1574-0x1590 [read].
- An earlier note of ours was wrong on two points: the kernel ROM init 0xAA08 and the app 0x2F8DC write 0x28, not
  0x0A; and boot and kernel `clock_init` differ (CCDR 0x22 vs 0x00, PBCDR 0x33130000 vs 0x11110000) [read]. Each context is
  self-consistent; there is no conflict inside Mazda's code. The kernel's 0x28 is right for the kernel (it sets 40 MHz
  first) and wrong in boot context.
- How the driver handles it: PBAN_MHZ = 10, and `chk_clock` (0xFFF803E4) refuses init with
  0x1005 unless PBCDR.PBAD == 3. All timeouts use CMT1 counts at f(PBA)/8 = 0.8 us, not loop counts, so the 20 MHz
  boot CPU clock (CCDR 0x22: CPU /4) does not change them. Iteration caps are backstops only (section 5).

## 3. Design choice

**A. Call the CCP kernel routines (0x9000-0x9BFB) in place: rejected.**
1. Clock: `fcu_enter_pe` writes PBAN 0x28 at 0x9922 and notifies 40 MHz; in boot f(PBA) is 10 MHz. Manual p. 928:
   a wrong value can corrupt ROM/EEPROM [read].
2. Its delay() and flash_init take over CMT0 (the boot's tick) and write CMSTR = 1, which stops CMT1 [read, earlier
   pass over 0x98xx-0x9Bxx]; delays sized for 80 MHz CPU.
3. Its watchdog service bypasses the boot callback at param+0x14.
4. It writes FPROTR = 0x5501 (lock bits off) and has no address filter: it erases the boot block if asked
   [read]. Also it lives in ROM, which cannot be read while ROM is in P/E mode, so it would
   have to be copied to RAM anyway [read, manual ROMAE].
**B. Fresh driver for 0xFFF80000: chosen.** Every instruction reviewable in `flashdrv.lst`, values taken from the
manual and checked against the CCP kernel (section 7), guards in code.
**C. Hybrid (copy kernel bytes to RAM and patch PBAN/delays):** no better than B, carries 1-4 above except the
patched constants, and the result would still need a full review; not pursued.

## 4. Boot call contract [read]

| step | boot code | what the driver sees |
|---|---|---|
| `31 01 03 01` | `flashdrv_init` 0x3BF0: header [0]==01, [2]==50, [3]==22 (0x3BF4-0x3C0A); fills param 0xFFF80D94 +0..+3 version 0x00050100, +0x14 = 0xFFF80DF0; calls *(0xFFF80004)(r4=param) at 0x3C24; returns u16 at 0xFFF80D98 | init must write param+4 itself (boot does not zero it). Nonzero -> NRC 0x22, ready bit 0xFFF80C8C.0 stays clear |
| `31 01 FF 00` | writes "Writ" at data flash 0x6008 first (0x21F8), then `flash_erase_range` 0x28B6 walks the memory table 0x5AA0 (9 entries: 0x8000, 0xA000, 0xC000, 0xE000 8 KB; 0x10000..0x50000 64 KB) and calls `flashdrv_erase` 0x3CE4 with r5 = address, r4 = length (+8, +0xC) per entry | one call per table entry. First call starts at the request address, last call has the remaining length (0x2938-0x2988): a request that is not whole blocks gives a partial call, which the driver refuses (0x2003 -> NRC 0x72) |
| `36` | `flash_write_data` 0x2684 -> `flashdrv_write` 0x3C7A: zeroes +4, rejects address/length not multiple of 0x100 (99/100), then once per page +8 addr, +0xC = 0x100, +0x10 data pointer (UDS buffer 0xFFF8087C..), ROM `tick_service` 0x4A58 between pages, loop while +4 == 0 | one 256-byte page per call |
| `10 02` | `flashdrv_deinit` 0x3C36: only if ready bit set; then zeroes 0xFFF80000-0x7FF | deinit leaves P/E mode if still set |
| `31 01 03 04` | clears "Writ" only if more than one segment was downloaded | not driver business |

Driver conventions: r4 = param on entry; r0 and param+4 (u16) = result, 0 = ok; r8-r14, PR, SR preserved [tested in
sim]; interrupt mask raised to 15 for the call (boot already runs with SR = 0xF0 and all IPRs 0 from `intc_init`).
The only RAM it writes is param+4 and its own stack frame (below the boot SP 0xFFF8C000) [tested in sim: any other
RAM write is a failure].

## 5. Proof obligations

| # | obligation | how | evidence |
|---|---|---|---|
| 1 | refuse range not inside 0x8000..0x5FFFF, nonzero, no FCU command | `chk_range` (0xFFF80300) runs first in erase/write: length 0 or addr+len wraps -> 0x2001; addr < 0x8000 or addr+len > 0x60000 -> 0x2001; then policy 0xC000/0x60000 -> 0x2002. Constants are separate literals cr_HARD_LO/HI, cr_POLICY_LO/HI (0xFFF80334-0xFFF80344) | [tested] sim: 14 erase + 7 write refusal cases, zero FCU accesses, flash unchanged; selfcheck: constants loaded by code, no P/E alias literal below 0xC000 |
| 2 | default refuses outside 0xC000..0x5FFFF | as above, 0x2002 | [tested] sim cases 0x8000, 0xA000 |
| 3 | read back + compare after each page program, after leaving P/E | `op_write`: program, `pe_leave`, `rom_cache_flush`, `verify_eq` through the read address (0x0..) | [tested] sim: a corrupted programmed word gives 0x4002; any ROM read while FENTRYR != 0 fails the sim |
| 4 | 0xFF check after erase | `verify_ff` over the whole block after leaving P/E and flushing the cache | [tested] sim: a stuck cell gives 0x4003 |
| 5 | watchdog through the boot callback during waits | `cb_kick` (0xFFF8073C) = `jsr` to literal 0xFFF80DF0, called every poll in `wait_frdy`/`wait_cmt` and every 256 bytes in verify loops; init checks param+0x14 == 0xFFF80DF0, *(0xFFF80FF8) == 0xFFF80F74 and that the RAM copies equal ROM 0x4A58..0x4BDB / 0x22EE..0x2359 | [read] callback touches only RAM/I/O, clobbers r0-r7, keeps r8-r14; [tested] selfcheck: the only jsr is to that literal; sim: 7276 callbacks during one 64 KB erase |
| 6 | every wait bounded | `wait_frdy` (0xFFF806B0): CMT1 elapsed counts AND iteration cap; erase 3,125,000 counts (2.5 s; tE128K max 2240 ms, tE64K 1120 ms x1.1), program 37,500 (30 ms; tP256 12 ms x1.1), notify 12,500 (10 ms), reset hold 250 (200 us; tRESW 100 us). Caps 12.5M/150k/50k/20k iterations | [read] Table 30.25 p. 1109; [tested] sim hang scenarios end in 0x3004 |
| 7 | always leave P/E and restore read mode | every op path ends in `pe_leave` (0xFFF80670): FRDY=1 -> `pe_exit` (clear status: FASTAT 0x10 + `50`, then AA00, dummy read, 5 nop, check FENTRYR == 0 and FASTAT == 0); FRDY=0 -> `fcu_recover` (FRESET CC01/hold/CC00, which clears FENTRYR, then re-enter, re-notify 10, exit) | [tested] sim: after every scenario FENTRYR = 0, FSTATR0 = 0x80, FASTAT = 0, PBAN notified 10 |
| 8 | never break the boot's data-flash writes ("Writ", 0304) | driver uses only FENTRY0 (ROM P/E, AA01), never AA80; never writes A850/A852 (data-flash enables), FPROTR, FCURAME or FCU RAM; leaves FCU idle in read mode, notified at the boot's own 10 MHz; refuses to start if FENTRYR != 0 or FSTATR not idle (0x3001) | [read] boot data-flash routines 0x1540-0x15B0 set A850/A852 and E9 themselves; [tested] sim |
| 9 | erase geometry stated | 8 KB blocks EB00-EB07 at 0x0-0xFFFF, 64 KB EB08+ from 0x10000 (manual Fig. 24.2 p. 912; the R5F72A07 has 384 KB, so the user MAT ends at 0x5FFFF like the boot's memory table). Driver: addr < 0x10000 -> size 0x2000 else 0x10000; length must equal size and addr be size-aligned (0x2003). Matches boot table 0x5AA0 entry by entry | [read] |
| 10 | no FCU command before checks | erase/write order: cb_ptr, range, size/align, data pointer, fcu_idle, (write: page blank, source all-FF skip), then P/E entry | [tested] sim refusal cases record zero FCU accesses |

Extra protections: blob self checksum (0x1001), RAM-copy compare (0x1004), CMT1 running check (0x1006), init probe
that enters ROM P/E on the block alias 0x80810000, notifies, and exits without any erase/program (proves the FCU
path before any destructive call), not-blank refusal before programming (manual 24.9.2: no double programming), ROM
cache flush (RCCR 0xFFFC1400 |= RCF, b3) after each operation so verify reads flash, not stale cache lines.
Lock bits are left enabled (FPROTR not written), so a locked block fails safe with 0x8000|0x11<<8|FSTATR0.

## 6. RAM map in programming mode [read]

| range | use |
|---|---|
| 0xFFF80000-0xFFF807D3 | this driver (0x800 reserved; boot zeroes it after deinit) |
| 0xFFF80800-0xFFF80877 | CAN driver state, RX/TX frames, security state |
| 0xFFF80878 / 0xFFF8087C-0xFFF80C7D | UDS buffer pointer / buffer (write data pointer points here) |
| 0xFFF80C84-0xFFF80D06 | NRC, flags, ready bit 0xC8C, segment table 0xCB0, transfer state |
| 0xFFF80D8C / 0xD90 | erase address / length |
| 0xFFF80D94-0xFFF80DAB | HIS param block (+4 error, +8 addr, +0xC len, +0x10 data, +0x14 callback) |
| 0xFFF80DBC-0xFFF80DEC | boot state, ISO-TP, pending timer |
| 0xFFF80DF0-0xFFF80F73 / 0xFFF80F74-0xFFF80FDF | RAM tick_service / RAM wdt_kick |
| 0xFFF80FF4 / 0xFFF80FF8 | watchdog divider / kick pointer |
| 0xFFF81000-0xFFF81027 | seed/key work, crit state, init word |
| ..0xFFF8C000 | stack (SP top); driver frame is about 0x40 bytes |
| 0xFFF8B000 | boot version for the app |

Driver data pointer accepted range: 0xFFF80800 <= p <= 0xFFF8BF00 (0x2004 otherwise).

## 7. Comparison with the CCP kernel's flash routines

Reference: the CCP kernel at 0x9000-0x9BFB of the same image (same part, app clock context) [read].

| aspect | CCP kernel | this driver | reason |
|---|---|---|---|
| HIS contract | n/a | r4 = param; error at +4; reads +8/+0xC/+0x10/+0x14 only; writes +4 only | KJ01's block is 0x18 bytes; writing past it would hit boot variables |
| FCU firmware | `fcu_load_firmware` 0x9984 | not loaded; init probe proves it is present | KJ01 `fcu_init` 0x4E38 already loaded it; reloading would disturb the boot's FCU state |
| FENTRYR | AA01 | AA01, read back == 1, 5 nops | SH72A0 ROM is one band (<1 MB) |
| FPROTR | 0x5501 | not written | keep lock bits as a backstop; a locked block fails safe and reports FPESTAT |
| A850/A852 | not in code-flash path | not written | data-flash enables belong to the boot's data-flash routines |
| clock notify | PBAN 0x28 + E9 at 0x80802000 | PBAN 10 + E9 at the target block alias, each operation | boot clock is 10 MHz (section 2); notifying per op also restores PBAN after any FRESET |
| erase | 20 D0, FRDY <= 3125 x delay(1000) | 20 D0 at addr+0x80800000 after range/align checks; then 0xFF verify | |
| program | E8 80 128 words D0, no verify | same cycle shape (D0 at the page base); refuse non-blank page; skip all-FF page; verify after exit | |
| FRDY timeout | flash_init, return 0 | FRESET (200 us hold), re-enter, re-notify, exit, error 0x3004 | FRESET clears PBAN and FENTRYR (manual 24.3.10) |
| error status | ILGLERR/PRGERR check | 0x8000 \| FPESTAT<<8 \| FSTATR0; clear on exit (FASTAT 0x10 + `50`), then FENTRYR/FASTAT verified | |
| wait | poll count x delay() | CMT1 time + iteration cap | bounded in real time independent of CPU clock |
| watchdog | own WDT routine | boot callback 0xFFF80DF0 | |

## 8. Error codes and failure analysis

All refusals (0x1xxx, 0x2xxx, 0x3001, 0x4001) happen before any FCU write: flash and FCU unchanged. Boot reaction:
init error -> NRC 0x22, driver not ready; erase error -> NRC 0x72 (after "Writ" was set, so the unit stays in boot);
write error -> NRC 0x72 via 0x3C7A.

| code | meaning | flash state | FCU after |
|---|---|---|---|
| 0x1001-0x1006 | self checksum / callback / wdt pointer / RAM copy / clock / CMT1 | unchanged | untouched |
| 0x2001 / 0x2002 / 0x2003 / 0x2004 | hard range / policy / block or page shape / data pointer | unchanged | untouched |
| 0x3001 | FCU not idle in read mode at entry | unchanged | untouched |
| 0x3002 | FENTRYR did not take AA01 | unchanged | exit attempted |
| 0x3003, 0x31xx | notify timeout / rejected (xx = FSTATR0) | unchanged | exit or reset |
| 0x3004 | erase/program FRDY timeout | block partly erased / page partly programmed | reset, re-notified, read mode |
| 0x3005-0x3008 | could not leave P/E cleanly | as before the exit | reported; see risk 3 |
| 0x4001 | write target not blank | unchanged | untouched |
| 0x4002 / 0x4003 | program / erase verify mismatch | wrong | read mode |
| 0x8xxx | FCU reported ERSERR/PRGERR/ILGLERR; 0x91A0-style = locked block (FPESTAT 0x11) | locked: unchanged | status cleared, read mode |

Power loss at any point: boot block 0x0-0x7FFF is never addressed, "Writ" is set before the first erase, so the
unit restarts in boot [read].

## 9. Open risks, ranked

1. **No hardware run.** `sim_driver.py` is our own SH-2 subset interpreter plus an FCU model written from our reading
   of the manual: it proves the code does what we intended, not that our reading of the FCU is right. The emulator
   run on the real boot (section 10, `../integration/uds/RESULTS.md`) is the stronger check, but its FCU model is
   also written from the manual. Real erase/program times and the lock bits are unknown.
2. **Lock bits.** Not cleared on purpose. If the supplier set lock bits on app blocks, every erase returns
   0x8000|0x1100|.. and nothing changes; a v2 with FPROTR 0x5501 (as the CCP kernel does) would be needed. Safe
   failure. The emulator does not know this unit's lock bits either: the end-to-end runs pass `lock_bits` = all
   blocks unprotected, and with the default (unknown) the emulator stops at the first erase.
3. **Double FRDY timeout / reset failure.** If recovery also times out, the FCU may be left un-notified or in
   P/E mode (0x3005/0x3007). The unit stays in boot; the boot's data-flash path re-issues its own E9 at 0x1574
   [read], but whether it then recovers FENTRYR is not proven. A power cycle restores read mode (reset).
4. **CMT1 rate.** Timeouts assume CMT1 CKS 0 = f(PBA)/8 = 1.25 MHz (init checks CKS and that it counts, not the
   rate). If it ran faster, erase could time out early (then reset + 0x3004, block partly erased, unit in boot).
   The boot's 1 ms CMT0 tick (CMCOR0 1250, /8) relies on the same clock [read].
5. **f(XIN) = 10 MHz is inferred** (section 2). With 8 MHz, PBAN 10 would be 25 % high in the boot's own data-flash
   path too, which works on every start-up; risk low.
6. **FSTATR idle mask 0xFB83 == 0x8000** encodes our reading of FSTATR0/1 bits (FRDY set; FCUERR, FRDTCT, FRCRCT,
   errors clear). A wrong bit makes init refuse (0x3001), not damage.
7. **Size margin:** 0x7D4 of 0x800 (44 bytes). Additions need trimming elsewhere.
8. Tester side: erase requests must be whole table blocks starting on a block boundary, or the last call is refused.

## 10. What the emulator run must demonstrate

Run with the real KJ01 boot image, driver downloaded over UDS exactly as the tool will do it:
1. `31 01 03 01` returns positive; init issued only `E9 03 0F0F 0F0F 0F0F D0` at 0x80810000 with PBAN 10, and
   left FENTRYR 0, FSTATR0 0x80, FASTAT 0.
2. Erase 0x10000 len 0x10000 and 0xC000 len 0x2000: one `20 D0` each at the right alias, callback called
   throughout (watchdog strobe 0xFF464000 b5 toggles, `7F 31 78` every 2.5 s), block reads 0xFF after.
3. Program a full 64 KB block page by page from the `36` path; read back equals source; all-FF pages issue no command.
4. Refusals with zero FCU writes: FF00 at 0x0, 0x6000, 0x7F00 (straddle), 0x8000, 0xA000, 0x60000, partial block;
   `36` to a non-blank page. Boot answers NRC 0x72 (0x31 for out-of-table).
5. After every case, the boot still writes and clears "Writ" (0x6008) correctly and `31 01 03 04` / `11 01` work.
6. Fault injection in the emulator's FCU: FRDY never set (erase and program) -> 0x3004, one FRESET, read mode;
   PRGERR/ERSERR -> 0x8xxx, status cleared; lock bit -> 0x91A0-style, block intact.
7. No ROM fetch or read while FENTRYR != 0 (ROMAE never raised), no access outside the whitelist in `selfcheck.py`.
8. Timing: CMT1 counts per erase match the emulator's tE model; no timeout below the manual's max.

## 11. Files

| file | what |
|---|---|
| `flashdrv.s` | driver source |
| `sh2asm.py` | two-pass assembler + disassembler for the plain SH-2 subset; enforces nop delay slots and literal widths |
| `test_sh2asm.py` | assembler/disassembler self-test (policy checks need no input; image and listing checks need SH2A_IMAGE / MAZDA_LISTING) |
| `test_build.py` | every variant rebuilds to its `SHA256SUMS` entry; committed `.bin`/`.lst` equal a fresh build; `selfcheck.py` passes for every variant (no input) |
| `build.py` | builds every variant (`<name>.bin`, `<name>.lst`: address, bytes, disassembly of the final bytes, source line, symbols) and `SHA256SUMS` |
| `flashdrv.bin`, `flashdrv_guard.bin`, `.lst` | committed output; the diagnostic and product-MAT variants are built on demand (`python3 build.py`) |
| `SHA256SUMS` | sha256 of all eleven variants; the same values are `eps_vbf.DRIVER_ALLOW` |
| `selfcheck.py` | static checks on the bytes (header, entries, size, checksum, reachability, branch/literal targets, whitelist, callback-only jsr, range constants, every word accounted for) |
| `sim_driver.py` | pre-emulator bench: SH-2 subset interpreter + strict FCU/CMT/RCCR model + boot wrappers, 109 scenarios (needs SH2A_IMAGE; 108 without `FLASHDRV_V10`, a v1.0 build for the G2 hazard case) |

## 12. Review fixes: v1.1 (code review) and v1.2 (hardware manual review)

Sections 1-11 describe v1.0; where they disagree with this section, this section is current. All variants come from
`flashdrv.s` through build-time defines (`build.py`, `.if/.elif/.else/.endif`; switched-off lines become blank so the
listing line numbers match the source). Marker long at +0x14 names the variant; version long +0x18 = 0x00010200.

| file | size | sha256 | role |
|---|---|---|---|
| `flashdrv.bin` | 0x800 | `cabd6ea99e61190171e4c219c5f1c35d241284c700788b57010a71730ab6073f` | production ('ZPFD') |
| `flashdrv_guard.bin` | 0x704 | `acab5e39b6da69602c3a2c3cad75818350d3bfebb41282b05c4bb4978fa0fcd1` | guard ('ZPFG'): init also erases 0x50000; **no write** |
| `flashdrv_diag_s1..s7.bin` | 0x420-0x560 | `SHA256SUMS` | init-only stage K ('ZPD1'..'ZPD7'); no erase/write code |
| `flashdrv_diag_pim07.bin` / `pim08` | 0x4C0 | `SHA256SUMS` | init passes only if the device name is R5F72A07 / R5F72A08 ('ZPP7', 'ZPP8') |

The same sha256 values are the flasher's allow-list (`../container/eps_vbf.py` `DRIVER_ALLOW`, L4);
`test_build.py` and `../container/test_review_fixes.py` fail if a rebuild changes a byte.

### 12.1 v1.1 (code review)

- **L1** [tested in sim]: every FRESET goes through `fcu_reset` = `fcu_freset`, re-enter, re-notify PBAN 10, AA00.
  If the re-notification fails, a second plain FRESET leaves FENTRYR 0 (un-notified) and the error is returned; the
  flasher then demands a reset before resuming (`22 D100` = 01, see `../container/README.md`). `fcu_recover` is gone.
- **L3** [tested in sim]: `chk_cmt1` polls at most `CMT_SPIN` = 4000 times (<= 6 ms at 20 MHz), far below any watchdog.
- **M1** guard variant [tested in sim, model and emulator]: after a clean init probe, init erases and blank-checks
  0x50000 through the normal erase checks. No data-flash access, so "Writ" is untouched however it ends. Used only
  when a resume finds valid marker words over damaged content (container README, M1).
- **M3** diagnostic ladder [tested in sim, model and emulator]: `flashdrv_diag_sK` returns 0 right after init stage K
  (1 selfsum, 2 callback pointer, 3 FCU idle, 4 RAM copy, 5 clock, 6 CMT1, 7 ROM P/E entry + exit without
  notification); the production driver is stage 8 (adds the notification). There is no way to read the driver error
  word back over UDS (the boot has no RAM read; `35` uploads only table ranges of code flash), so the first variant
  whose `31 01 03 01` gets NRC 0x22 names the failing stage.
- **L2** (not fixed in the driver): `op_write` programs any blank page in the window. A `34`/`36` without an FF00 in
  the same session never sets "Writ". The flasher covers it (12.2, G6): it never sends a `34` to a block it has not
  FF00'd in the same boot session. No space is left in the driver for an erased-block table.
- **L6 / tRESW2** (open): the FRESET hold is 200 us (`RESET_HOLD` 250 CMT1 counts). The manual gives no value for
  tRESW2 (only tRESW = 100 us for RESET#, p.1095); the stock CCP kernel holds about 20 us (0x98E2-0x98EE). Kept at
  200 us; listed as an open question in `../FIRST_CONTACT.md` (cannot be checked offline or in the emulator).

### 12.2 v1.2 (hardware manual review)

- **G2, NMI / CPU exception during P/E** [read + tested in sim]. The boot never loads VBR (no `ldc ..,vbr` below
  0x8000), so VBR = 0 and every vector is fetched from ROM, which reads as ROMAE while FENTRYR != 0 (manual p.917,
  979). SR.I = 15 does not mask NMI or CPU exceptions. v1.2: the prologue saves VBR and loads VBR = `vec_tab` - 16
  (RAM, inside the blob); `c_done` restores the caller's VBR on every return path (the only return path). Vectors
  4, 6, 9-16 (illegal / slot illegal instruction, CPU / DMAC address error, NMI, UBC, FPU, H-UDI, register bank
  over/underflow) all point at `exc_entry`. Slots 5, 7, 8 are reserved vectors and hold the FSTATR1 latch and two
  literals. Vectors 17/18 (DIVS/DIVU) are not covered: there is no divide in the driver or in the boot callback
  code (0x4A58-0x4BDB, 0x22EE-0x2359) [read]; the table ends at the blob end, so a divide exception would fetch a
  word from RAM past the driver. `exc_entry` never returns: it waits for FRDY with the watchdog callback (erase
  timeout), FRESETs on timeout, writes AA00, then spins in `bra .` without kicking, so the watchdog resets the MCU
  with the FCU in read mode and no command running. The unit is then as after a power loss at that point ("Writ" is
  set by the boot before any erase). The stock CCP kernel sets VBR = 0x8000, its own ROM table (0x8804-0x880A,
  0x88B4-0x88BA), i.e. it relies on masking and on NMI being unused [read].
  Sim: v1.0 with an NMI injected during an erase fails with a ROM vector read in P/E mode (the hazard); v1.2 with
  each of the ten vectors during erase, program and a hung erase: RAM vector, command finished (or FRESET for the
  hung one), FENTRYR 0, spin (30/30). `Machine.call` checks VBR is the caller's after every call of every scenario.
  NMI pin wiring on the PCB remains unknown. The emulator cannot inject an NMI; it ran v1.2's `stc/ldc vbr` in every
  flash.
- **G4 / G7, FSTATR1 FCUERR / FRDTCT / FRCRCT** [tested in sim]. Manual p.922/956: on any of these the FCU firmware
  must be copied again; FRESET clears FSTATR1. The driver cannot re-copy (the boot's `fcu_init` 0x4E38 does it at
  reset). v1.2: `fw_note` reads FSTATR1 & 0x83 and latches any bit in `fw_sticky` (vector-5 slot, 0 as built, so the
  self checksum still holds at the one init per download). It runs at entry and exit of every call, after every
  notification (G7: before any erase/program command) and inside `fcu_freset` before CC01, so an FRESET never hides
  the evidence. Any latched bit: the call returns **0x3009** (`E_FCU_FW`), every later call of this driver session
  returns 0x3009 at entry without touching the FCU, and any later notification is treated as failed (so a reset path
  ends with FENTRYR 0 and no further command). The boot turns 0x3009 into NRC 0x22 (init) or 0x72 (erase/write),
  like any other error; the flasher stops on it and resumes only after a reset (`22 D100` = 01), which re-runs
  `fcu_init` and copies the firmware again. Sim: FCUERR after erase, FCUERR with a hung erase (latched before the
  FRESET), FRDTCT after program, FCUERR after the notification (no erase command issued), FSTATR1 set at entry.
  The emulator's FCU model keeps FSTATR1 at 0, so it cannot show this.
- **Device name** [tested in sim; emulator stops on the read]: `flashdrv_diag_pim07` / `pim08` run stages 1-3
  (FENTRYR == 0 proven), then EEPMAT (0xFFFFAB00) = B301, read the 8-byte device name at 0x80100000, EEPMAT = B300
  before anything else, and return 0 only if the name is "R5F72A07" / "R5F72A08" (else 0x1007). No erase/write
  code. NRC 0x22 on both = some other name, or EEPRE gating the read. The emulator does not model the product MAT and
  stops on the read; the variant reaches it in read mode with nothing else touched.
- **Size**: v1.2 adds about 200 bytes. Recovered by sharing one erase/program tail (`pe_finish`/`pe_fail`), shared
  literal pools, a register-relative `chk_cmt1`, one compare loop in `chk_ramcopy`, immediates for 0x100 / 54 / 194 /
  AA01, `ent_write` falling into `common`, and by leaving the write path out of the guard variant and erase/write out
  of the diagnostic variants. Production is exactly 0x800. Any further addition needs a trade.

Open points from the manual review that nothing here can settle:
- The part is an R5F72A07. R01UH0164EJ0100 lists only the 256 KB and 512 KB parts, so the erase-block map and the
  P/E timings used here are assumed from the 512 KB part (Fig. 24.2, Table 30.25). The PIM variants read the device
  name, and `../FIRST_CONTACT.md` steps 7-8 check neighbours after each erase.
- tRESW2 (FRESET hold) is unspecified; 200 us is a choice.
- 100 program/erase cycles per block are guaranteed (p.1109). The flasher counts them per unit and refuses past 90.

### 12.3 Selfcheck additions

Rule 9 (variants): production must contain the erase (`mov #32,r0`) and program (`mov #-24,r0`) command bytes and
the range constants; guard has no program command; diagnostic and PIM variants have neither and no 0xC000; the
product-MAT constants appear only in PIM variants. Rule 10 (VBR): exactly two `ldc ..,vbr` and one `stc vbr`; the
prologue's VBR table lies in the blob; vectors 4, 6, 9-16 point at one handler; the handler path has no rts/rte and
ends in `bra .`. All eleven binaries PASS.

### 12.4 Re-validation

- `build.py`, `test_sh2asm.py`, `selfcheck.py` x 11 PASS, `sim_driver.py` 109/109 [tested].
- Emulator, real KJ01 boot, strict FCU model, v1.2 driver and the fixed flasher [tested;
  `../integration/uds/RESULTS.md` step 8]: stock -> target sha 2838bc3c and target -> stock sha a7cb3861
  (`--lock-bits unlocked`); `driver_checks.py` D1-D6 as for v1.0 (D4 refusals 7F 31 31 / 72 with zero driver FCU
  writes; D6 FRDY timeout on erase and program -> 0x3004 with FRESET, re-enter, PBAN 10 re-notified; lock bit ->
  0x91A0, next block erases); diagnostic ladder 8/8, diag s7 FF00 -> 7F 31 72 with Writ set, L5 release ->
  application; guard resume, guard-erase cut at 200 ms and first-FF00 cut at 74.5 ms (Writ-less window) all stay in
  the boot and resume to target; M4 crash loop 10/10 + 10/10 entries and a full recovery flash. The emulator cannot
  inject NMI, keeps FSTATR1 at 0 and does not model the product MAT, so G2, G4 and the device-name check rest on the
  sim alone.
