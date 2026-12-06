# Flashing the KSD5 EPS through the CCP kernel (0x8000): evaluation and procedure

2026-12-05. Static analysis plus a Python model, then runs of the real code in the emulator
(`../integration/ccp/RESULTS.md`). Nothing here has been sent to an ECU.
Tags: **[read]** seen in code or bytes (address given), **[tested]** run here against the model or the image,
**[inferred]** reasoned, not seen. Addresses are flash/RAM addresses of the CX-5 2022 image we worked from
(sha256 `a7cb3861...`, not in this repository), app KSD5-3210X-C, boot KJ01-3210X-A, kernel id "G0H7W21A" /
"SH72A0_CCP".

**Status since this was written.** The RAM flash driver for the UDS route now exists (`../driver/`) and a full UDS
flash and restore pass on the real boot code in the emulator (`../integration/uds/RESULTS.md`); neither has run on
silicon. The emulator runs of the real kernel corrected three points below: the app's EXCHANGE_ID length is 8,
PROGRAM size 0 is not sent any more (it erases the whole 2 KB data-flash block 0x80107000 with the external
watchdog unfed for ~70 ms), and the part is the 384 KB R5F72A07 (no 0x60000-0x7FFFF). `../README.md` has the
current recommendation.

Files in this folder:

| file | what |
|---|---|
| `CCP_ROUTE.md` | this document |
| `eps_ccp_flash.py` | client library + CLI on an abstract `Transport`; no CAN backend; dry run by default |
| `kernel_model.py` | model of the app's CCP, the kernel's CCP, the boot decision and app start-up, with fault injection |
| `tests/test_ccp_flash.py` | 52 pytest cases, client against the model (`python3 -m pytest -q mazda/flash/ccp/tests`, ~35 s; stand-in images without inputs) |

## 0. Answer

**CCP alone is not a complete route.** The kernel has no equivalent of the boot's "Writ" marker and is only
reachable through a running, checksum-valid application. A power loss (or a reset by the external watchdog or
the companion IC) between erasing a block and finishing it leaves an ECU that only the UDS bootloader answers,
and the bootloader cannot program without the flash driver we do not have. So the UDS driver is needed as the
recovery path whatever route is used for the flash.

**Recommendation: do the erase/program with Mazda's kernel over CCP, but only after the UDS recovery path is
built and its non-destructive parts are proven on the car, and flash a "sum-neutral" two-block image.**
The deciding facts:

1. The kernel's FCU code (0x98F6 enter P/E, 0x9A18 program, 0x9B40 erase) is Mazda's, runs at the clock its own
   init sets, and writes PBAN (0xFFFFA938; "PCKAR" elsewhere in this file) = 0x28 = 40 MHz, which matches that
   clock: the kernel sets PBCDR = 0x11110000, f(PBA) = f(SYS)/2, itself [read 0xA860]; the app sets PBCDR =
   0x11130000 (also /2) and PBAN 0x28 [read 0x2F426, 0x2F8DC]; the boot sets CCDR 0x22, PBCDR 0x33130000,
   f(PBA) = f(SYS)/8, and PBAN 0x0A [read 0x4C5E, 0x4C6C, 0x4EC8]. With f(SYS) = f(PLL) = 8 x f(XIN) = 80 MHz each
   context's PBAN equals its own f(PBA): 40 / 40 / 10 (section 10.2). A UDS driver relinked from the kernel
   routines runs under the boot's clock and must write 0x0A and scale every delay by 1/4; a wrong PBAN can corrupt
   flash (manual p. 928). First-time success is more likely with code that already matches its clock.
2. The app jumps to the kernel only through 0x25100 -> 0x3A38C -> `*(0x8800)` = 0x88B2 [read], after the
   boot has started it (validity words 0xC000/0x5FFFE [read 0x2102]) and the app has passed its 16-bit ROM sum
   (0x5CF50, endless loop on mismatch [read]). Inside a block's erase/program window both fail, so the way back
   is the boot's `10 02` window (21 ticks after reset [read 0x3EFE]) plus our own driver. **Between** blocks the
   way back is CCP again, if the image is built so that every block keeps its stock word sum (section 4.3): then
   any mix of whole old and new blocks boots and answers CCP [tested].
3. The kernel's first command is the CLEAR_MEMORY that the app received: entry itself erases the block at MTA0
   [read 0x9894]. The one big hardware unknown (does the companion IC or the external watchdog reset the MCU while
   the kernel runs without the Q&A link?) is therefore first tested by an erase, unless the hand-over race of
   section 6 step 7 works. The UDS recovery path has to be ready before that first entry.

If the UDS driver cannot be built and partly proven first, do not flash at all: a CCP-only flash has a window of
roughly 15-30 s per block (section 4.4) in which an interruption needs a hardware programmer.

## 1. Entering and leaving the kernel

### 1.1 From the running app [read]

App CCP: CRO 0x6B0, DTO 0x6B1, station 0x1117 big-endian compare (send bytes `11 17`, i.e. 0x1711
little-endian as the known keyless dumpers do) or 0. One CRO per main-loop pass:
0x3A292 copies the received frame to RAM 0xFFF80000 and calls the dispatcher 0x39DFA.

| step | CRO | app code | notes |
|---|---|---|---|
| CONNECT | `01 ctr 11 17` | 0x39DFA | regenerates the seed (0x37792) |
| GET_SEED CAL | `12 ctr 01` | | seed = two free-running timers 0xFFFF8386/0xFFFF8306 |
| UNLOCK | `13 ctr k0..k3` | key 0x377EA | `t = ~S0 + ~S1 + S2 + S3 + C` (bytes), `n = ~t & 0xFFFF`, `K = n>>8, n&FF, (K0+K1)>>8, (K0+K1)&FF` [read 0x377EA-0x3785C]; C is a constant of the application, not stored here: `image_secrets.CcpKey` runs the routine on the image and solves for it; no attempt counter; 0x35 + new seed on failure |
| GET_SEED PGM / UNLOCK | `12 ctr 40`, `13 ...` | | same key; mask ORed into 0xFFF8029D |
| SET_MTA | `02 ctr 00 ext a3 a2 a1 a0` | translate 0x37758 | MTA number must be 0 (else 0x32); ext ignored |
| CLEAR_MEMORY | `10 ctr size4` | case 0x10 | needs PGM (0xFFF8029D bit6) and **0xFFF8A85D bit1 clear**, else 0x33. Size ignored. **No DTO from the app** |

On accept the app sets bit6 of `*0x34920()` = 0xFFF8A88E [read], which we read as the
"PWM pins off" inhibit [inferred], writes "FlashReq" to RAM 0xFFF87940 and queues NVM record
0x18 (0x24D7A; record at 0x3E888: RAM = mirror = 0xFFF87940, data flash 0x80107000, len 8, callback
0x25100 [read]). The NVM manager writes it on later passes; its write-complete callback 0x25100(2)` calls
0x3A38C: SR |= 0xF0 (all interrupts masked), SP = *(0x8004) = 0xFFF88000, VBR = 0x8000, `jmp *(0x8800)` = 0x88B2
with r4 = 0xFFF80008 (CCP state, shared), r5 = 0xFFF80000 (the CRO buffer) [read 0x3A38C]. At start-up the
callback gets 0/1 (read good/failed) and does nothing, so a leftover "FlashReq" never re-enters the kernel
[read: 0x25100 acts only on 2].

0xFFF8A85D bit1 is word0 0x0002 of the power-status struct 0xFFF8A85C, "relay on confirmed"
[name inferred]. The UDS programming-session entry has the same gate plus 10.0-16.0 V and a
temperature window; the CCP path has only this gate: **no speed, voltage or ignition check**
[read 0x39DFA case 0x10]. Parked, engine off, battery on a charger is an operator rule, not an ECU check. The
client reads 0xFFF8A85D by SHORT_UP before trying and refuses if bit1 is set.

**Address alias trap** [read 0x37758]: in the app, SET_MTA / SHORT_UP / WRITE_DAQ translate
`0x10000 <= a < 0x40000` to `0x50000 | (a & 0xFFFF)` while CAL is locked, and `0x5FC00 <= a < 0x5FDF0` to the RAM
address stored there. MTA0 is what the kernel erases first, so `SET_MTA 0x10000; CLEAR_MEMORY` without a CAL unlock
erases **0x50000** (calibration and the 0x5FFFE validity word). A SET_MTA into 0x5FC00-0x5FDEF hands the kernel a
RAM address (0xFFF84C48...), which it would turn into an FCU command at 0x8078xxxx (undefined). The client unlocks
CAL, never sets MTA into the table range in the app, and reads MTA0 back (SHORT_UP 0xFFF80014) before any
CLEAR_MEMORY; the frame firewall refuses CLEAR_MEMORY without that read-back [tested].

### 1.2 Kernel start [read]

0x88B2: VBR, SR = 0xF0, `sys_init` 0xA7B2 (clock: E804 = 0, E808 = 0x11110000; boot uses 0x22/0x33130000),
`periph_init` 0xA79C (DMAC/INTC 0xA930, `fcu_init_rom` 0xA97E with PCKAR 0x28, `port_init` 0xAA3E rewrites every
port register), section copy 0xADB4 (0x9000-0x9BFB -> RAM 0xFFF86000-0xFFF86BFB; position-dependent), timer
0xA8C8, CAN init 0xA014 (0x6B0/0x6B1, mailboxes cleared), RAM `wdt_timer_init` 0xFFF86BB4, then RAM
`rk_entry` 0xFFF86000 -> `rk_main` 0xFFF86880: `flash_init` (FCU firmware 0x402000 -> 0x80FF8000, page buffer
reset), `wdt_service`, **dispatch the pending CRO at 0xFFF80000**, then loop forever: `wdt_service`, poll
mailbox 0, dispatch. The connected flag (state +8 bit5) carries over from the app.

What happens to the motor: interrupts are masked, the app's PWM/current loop and the companion-IC serial link
(DMA, vector 106) stop, port_init rewrites the pin functions, and the app had already set the PWM-off inhibit
[inferred from the above]. Whether the companion IC then resets the MCU or only cuts the motor relay is
**[open]**: it is not in the image. The kernel strobes the external watchdog pin 0xFF464000 bit5 every 1250
counts of 0xFFFF8386 (`wdt_service` 0xFFF86BC6) [read], the same pin the boot strobes.

### 1.3 Leaving [read]

There is no exit command, no timeout and no reset write: `rk_reset_hang` 0x9028 has no callers. The kernel stays
in its loop until power is removed or the watchdog fires. Normal end: a power cycle (PROGRAM size 0 would erase
"FlashReq", but the emulator shows it erases the whole 2 KB block 0x80107000 with PA5 silent for ~70 ms, so the client
does not send it unless `Options(end_session=True)`); the boot then decides from 0xC000/0x5FFFE and the app checks its sum. The "FlashReq" marker is not
read by anything reachable at boot [read: only the dead cold entry 0x8804 calls `dfl_check_flashreq` 0xABBC].

## 2. Kernel command set (RAM dispatcher 0xFFF8666C = ROM 0x966C) [read]

Not connected: everything except CONNECT/TEST is ignored silently. Reply = DTO `FF err ctr ...` with bytes 3-7
left over from the previous reply unless the command fills them. Errors used: 0x30 unknown, 0x33 failed.
CAN is polled; nothing is answered while an erase or program runs, so the DTO comes after the work. Mailbox 0
holds one frame: a second CRO sent before the first is read overwrites it [inferred from RCAN, 0x9204].

| cmd | frame | behaviour | timing / watchdog | quirks the client must respect |
|---|---|---|---|---|
| 01 CONNECT / 05 TEST | `01 ctr 11 17` | station 0x1117 or 0; reply `FE 11 17 00 00` | | wrong station while connected = temporary disconnect, no reply |
| 07 DISCONNECT | `07 ctr x` | clears connected | | never sent |
| 17 EXCHANGE_ID | | len 10, avail 0x41, prot 0; MTA0 = 0xAE1C "SH72A0_CCP" | | tells kernel (len 10) from app (len 8 "MC_J53  ", avail 0x43) |
| 12 GET_SEED | | status 0, seed 0: nothing locked | | |
| 02 SET_MTA | `02 ctr n e a3..a0` | MTA0 = BE u32 bytes 4-7, **no translation, no range check** | | |
| 03 DNLOAD / 23 DNLOAD_6 | | raw write at MTA0 | | size byte > 5 copies past the 8-byte CRO; never sent |
| 04 UPLOAD | `04 ctr n` | read n at MTA0, post-increment | | n > 5 overruns the DTO buffer into the state flags (0xFFF80010); not idempotent |
| 0F SHORT_UP | `0F ctr n e a3..a0` | MTA1 = addr, read n | | leaves MTA0 alone: used to read MTA0 itself (0xFFF80014), page count 0xFFF87100, page 0xFFF87104 |
| 0E BUILD_CHKSUM | `0E ctr s3 s2 s1 s0` | 16-bit **byte** sum from MTA0; MTA0 not moved; reply `02 sH sL` | wdt + 1 ms delay each 64 KB boundary | sums in **128-byte strides** (unrolled 128x, counted) so sizes round up to 128; stops when the address passes **0x5FFEF** (no RAM sums) |
| 10 CLEAR_MEMORY | `10 ctr size4` | `flash_erase_block(MTA0)` 0x9B40; **size ignored**; 0x33 on failure | FRDY poll up to 3125 x (wdt + delay(1000)) ~3.1 s [count read, ms inferred] | flushes any pending page first (result ignored); MTA0 not moved |
| 18 PROGRAM | `18 ctr n d0..d4` | n bytes into the page buffer via `flash_put_byte` 0x9ADE; MTA0 += n **even on failure** | the byte that completes 256 programs the page: up to 18 x (wdt + 1 ms) | not idempotent |
| 22 PROGRAM_6 | `22 ctr d0..d5` | same, 6 bytes | | |
| 18 PROGRAM size 0 | `18 ctr 00` | flush (**result ignored**), DTO, wait TX, erase "FlashReq" (0xACF0: data flash P/E 0xAA80, 20 D0 at 0x80107000, **no timeout, no wdt, P/E mode left on**), then the dispatcher sends **a second DTO** | | last command of a session, after verification |
| 1B GET_CCP_VERSION | | 2.1 | | |
| 14 GET_DAQ_SIZE | | 0, 0 | | |
| 1F | | acknowledged, no action | | |

Page buffer (RAM 0xFFF87000, count 0xFFF87100, page 0xFFF87104) [read 0x9ADE, 0x9A18]: a byte whose page
(addr & ~0xFF) differs from the stored page flushes the buffer first; the count is per byte written, and the
256th byte flushes. After a flush the stored page becomes the P/E alias (page + 0x80800000). A partially filled
page is padded with 0xFF when flushed. So each page has to be sent as exactly 256 bytes, in order, once: a resent
byte increments the count, flushes early and the rest of the page then programs the same page twice. Flush =
`fcu_check_recover`, `fcu_enter_pe` (FRESETR pulse, FENTRYR 0xAA01, FPROTR 0x5501 = lock bits ignored, PCKAR 0x28,
clock-notify command at 0x80802000), `E8 80` + 128 words + `D0` at page + 0x80800000, FRDY wait, ILGLERR/PRGERR
check, `fcu_exit_pe`. On failure `flash_init` reloads the FCU firmware and empties the buffer.

Watchdog is served only in the main loop, the erase/program waits and the checksum loop. The kernel never
verifies, never computes a CRC and never resets.

## 3. Erase granularity and the boot block

- CLEAR_MEMORY erases "the FCU block that contains MTA0" with the 20/D0 command [read 0x9B62]; the kernel knows
  no block sizes, does no alignment and ignores the size field. So it cannot erase two blocks at once, and size
  overflow or rounding cannot reach another block.
- Block map: **user MAT = eight 8 KB blocks EB00-EB07 (0x0-0xFFFF), then five 64 KB blocks EB08-EB12
  (0x10000-0x5FFFF)** [read: manual R01UH0164EJ0100 Fig. 24.2, p. 912], the same as the boot's memory table
  0x5AA0 [read]. One CLEAR_MEMORY at 0x10000 / 0x30000 / 0x50000 erases exactly that 64 KB block. The boot is
  EB00-EB03, the kernel EB04-EB05. The client still checks every region's sum after each erase and would rewrite
  an extra region that went blank (kept as a defence; [tested] with a 128 KB model, no longer an expected case).
- ROM is 384 KB: the part is the R5F72A07 [read: manual Table 1.6]. There is no 0x60000-0x7FFFF; reads there are
  not flash.
- The only ways to hit 0x0-0x7FFF: MTA0 below 0x8000 when CLEAR_MEMORY (or a page flush) runs. Sources: a wrong
  SET_MTA, MTA0 left over from the app (the hand-over erases whatever MTA0 holds), a stale page buffer flushed by
  the next erase, or the app's 0x5FC00 RAM indirection. 0x8000-0xBFFF (the kernel itself) is reached the same way.
  With the 8 KB low blocks the boot table implies, an erase at 0xC000 or above cannot touch either [inferred].
  FPROTR is written 0x5501, so FCU lock bits would not stop it [read 0x991E].
- Client defences [tested]: no region below 0xC000 can enter the plan; `GuardedTransport` refuses CLEAR_MEMORY
  and PROGRAM unless MTA0 is in 0xC000-0x5FFFF, refuses CLEAR_MEMORY unless MTA0 was read back by SHORT_UP since the
  last SET_MTA, refuses DNLOAD/DNLOAD_6/any command outside a fixed list and sizes above 5; before each erase the
  client reads the page-buffer count and refuses if a pending page lies outside the block.

## 4. Interruption and recovery

### 4.1 What survives a reset [read]

- Boot (0x2102): data flash 0x6008 must not be "Writ"; word 0xC000 = 0x4837; word 0x5FFFE = 0xB7C8 or 0x4837.
  Valid: 21-tick window for `02 10 02` on 0x730, then `jmp *(0x20000)` = 0x5D0F8. Invalid: stays in boot in the
  default session for ever.
- App start 0x5D0F8 (code in block 0x50000): CPU self-test, `rom_sum_check` 0x5CF50 = word sum 0xC000-0x5FF7F
  against 0x5FF80, endless loop on mismatch (no CAN). CRC-32s 0x1FFE0/0x1FFE4 are only background checks (DTC 0xA2).
- The app's CCP handler is in block 0x30000 (0x37758, 0x37792, 0x377EA, 0x39DFA, 0x3A38C).
- The kernel writes nothing equivalent to "Writ" and has no routine that could (its program path only targets
  the code-flash P/E alias) [read]. It would not help anyway: "Writ" keeps the boot in control, and the boot needs
  the driver.

### 4.2 State table

Sum-neutral image, blocks 0x10000 then 0x50000, validity page 0x5FF00 last. "Test" column = the case in
`test_power_loss_state_table` with the page counts of the target we used (198 pages in 0x10000, 187 in 0x50000;
the test derives them from the images it runs on) [tested against the model; the model encodes the [read] rules
above].

| interruption point | ECU after reset | answers | way back | test |
|---|---|---|---|---|
| before CLEAR_MEMORY is accepted | stock app | CCP + UDS | nothing to do | |
| CLEAR_MEMORY accepted, before the erase starts | stock app ("FlashReq" may sit in data flash, ignored) | CCP | start again | (0, loss_before) |
| during erase of 0x10000, or any page of 0x10000 | boot starts app, sum loop | only boot window `10 02` | UDS + **our driver**, or hardware | (0/1/120/198, loss_mid) |
| 0x10000 complete and verified, 0x50000 not erased | app runs (patched 0x10000, stock 0x50000; monitor copy and main table differ: LKAS may fault, assist runs [inferred from emulator note]) | CCP + UDS | **run the client again**: it surveys, enters the kernel, finishes | (199, loss_before) |
| during erase of 0x50000 | 0x5FFFE erased or disturbed: boot stays, or sum loop | boot | UDS + driver | (199, loss_mid) |
| pages of 0x50000 before 0x5FF00 | 0x5FFFE = FFFF: boot stays | boot | UDS + driver | (200/300, loss_mid) |
| page 0x5FF00 (validity) in progress | boot stays (0x5FFFE in its second half) | boot | UDS + driver | (386) |
| all verified, before the power cycle | patched app | CCP + UDS | done | |
| CAN lost / host crash at any point, power kept | kernel still waiting, no timeout | kernel CCP | run the client again: it identifies the kernel by EXCHANGE_ID and surveys page by page | `test_resume_after_host_crash_in_kernel`, `test_lost_frames_both_ways` |
| page program error (0x33 or checksum) | kernel running | kernel CCP | client re-erases that block and redoes it (2 attempts), else stops with power on | `test_page_program_error_redoes_block` |
| watchdog / companion reset while in the kernel | same as power loss at that point | | | [open whether it happens] |

With a plain three-block target (new sum at 0x5FF80) an interruption **between**
blocks also ends in the sum loop [tested: `test_power_loss_between_blocks_plain_image_hangs`]. With
0x30000 in the plan, an interruption also removes the app's CCP handler.

### 4.3 Sum-neutral image [tested]

`eps_ccp_flash.py neutral BASE PATCHED OUT --skip-block 0x30000`: reverts block 0x30000 (only the F188 letter
0x37F17 differs there and that block has no spare word: its only 0xFF run is inside a table at 0x3F802), puts the
stock sum 0x594A back at 0x5FF80, and writes one compensation word per changed block so the block's word sum is
unchanged: 0x1FFE8 (outside CRC-B 0x10000-0x1FFDF, after CRC-B 0x1FFE4) and 0x5FF7E (last summed word). Both are
0xFFFF in the stock image and no code or data reference to 0x1FFE8-0x1FFFF or 0x5FDF0-0x5FF7F exists in
our disassembly (the boot table's end address 0x1FFFF is the only hit) [read]. Result for the target we used:
sha256 `03db51fa...`, 128 bytes differ from stock, CRC A/B, sum and validity words check, every mix of whole blocks
boots [tested]. Cost: the updated EPS reports the stock F188 (KSD5-3210X-C-00); tell it apart by reading a changed
page over CCP. The emulator ran this image end to end (`../integration/ccp/RESULTS.md`).

### 4.4 Exposure

Dry run of the sum-neutral plan: 21 223 CROs, two erases. Per block about 46 exchanges per non-blank page
(SET_MTA, 42 PROGRAM_6, 1 PROGRAM, SET_MTA + BUILD_CHKSUM verify): 198 pages in 0x10000, 187 in 0x50000.
At an assumed 1.5-3 ms per CRO/DTO exchange on a comma panda (the reference dumper uses a 50 ms timeout as the
upper bound) each block's window is roughly 14-27 s plus an erase of up to ~3 s. The UDS route streams ISO-TP
consecutive frames without per-frame replies and would take a few seconds per block.

## 5. Combining the routes

- **Boot "Writ" + kernel FCU code in one session: not possible.** The boot only calls a RAM driver at 0xFFF80000
  and never enters the kernel; the kernel is only entered from the app. The combination that exists is a UDS
  driver relinked from the kernel routines (0x98BC delay, 0x98DA, 0x98F6, 0x996C, 0x9984, 0x99B2, 0x99D2, 0x9A18,
  0x9B40 and the RAM `wdt_service`, about 0x300 bytes, fits the 0x800 limit). Required changes [read for the
  values, inferred for the consequences]: PCKAR 10 instead of 0x28 (boot clock), delay counts scaled to the boot's
  CMT rate, call the boot's watchdog callback (param +0x14 -> 0xFFF80DF0) instead of the kernel's `wdt_service`,
  refuse addresses below 0xC000, HIS header `01 xx 50 22`, error code in param +4.
- **CCP read-back after a UDS flash:** yes. The app's UPLOAD reads every flash byte keyless; with CAL unlocked
  SET_MTA can target any page. That checks a UDS flash through an independent path.
- **UDS upload after a CCP flash:** `35`/`36` needs an initialised driver but no erase (any blob with the right
  header and an init returning 0 passes). Also an independent check.
- **Testing a UDS driver on real silicon through the kernel:** the kernel has DNLOAD (raw RAM write) but no
  "call" command. A driver can be placed in free RAM and run only by patching the RAM dispatcher (e.g. the 0x1F
  no-op test at 0xFFF86810) to jump to it. That works only inside a kernel session (which normally starts with an
  erase), is self-modifying code, and the client firewall refuses DNLOAD. Possible as a deliberate experiment
  after the first successful CCP session, not part of the plan [inferred].
- **Testing the driver inside the boot without harm:** download + `31 01 03 01` (driver init: FCU firmware load)
  and `35/36` upload exercise the driver ABI with no erase [read: neither service erases]. Erase/program through
  the boot sets "Writ" first and clears it only after >= 2 segments and `31 01 03 04`, so a boot-side erase test is
  a real flash session.

## 6. Hardware qualification ladder

Each step erases nothing unless it says so. Stop at the first surprise. Car parked, engine off, battery on a
charger, openpilot stopped, panda in ALLOUTPUT (as the reference dumper).

| # | step | proves | failure looks like |
|---|---|---|---|
| 0 | **Full keyless CCP dump of this unit, code flash AND data flash, twice**: code 0x0-0x5FFFF (`../tools/ccp_eps_backup.py`) by one SET_MTA at 0 and sequential UPLOAD; data flash 0x80100000-0x80107FFF the same way (section 10.1); equal hashes (data flash: see 10.1 for erased blocks); CRC A/B, sum and key check on the dump; diff against the image the update was built from (another unit's image is not this car). The data-flash dump is the only backup of the unit's paired calibration and the boot flags: UART boot mode erases user MAT, user boot MAT and data flash on entry (manual 24.5), so it is a recovery only with both dumps in hand | the unit's real contents; whether the base image applies | hashes differ (re-dump); checks fail (aliased or shifted read, see below); diff in a block we rewrite: rebuild the patch on the unit's dump. The client refuses to run if `--unit-dump` differs from the base in any rewritten region [tested] |
| 1 | App CCP: CONNECT, GET_CCP_VERSION 2.1, EXCHANGE_ID len 8 / avail 0x43 / prot 0x41, UPLOAD of the "MC_J53" id | session basics | no CONNECT: openpilot/panda mode |
| 2 | GET_SEED 0x01 + UNLOCK, GET_SEED 0x40 + UNLOCK (formula with the image's constant) | key formula on silicon | 0x35. CAL unlock sets 0xFFF84C5A = 0x55AA, a calibration-session switch [read 0x27304, effect open]: parked only |
| 3 | SET_MTA 0x10000 then SHORT_UP 0xFFF80014: reads 0x00010000 (CAL unlocked) and 0x00050000 (before unlock) | the alias logic, and the MTA0 read-back the client relies on | other values: stop |
| 4 | SHORT_UP 0xFFF8A85D in the planned state (IG on, engine off); also 0xFFF8A85C..63 | CLEAR_MEMORY gate is open | bit1 set: find the state in which it clears (UDS `10 02` has the same gate) |
| 5 | UDS, boot side, no erase: power-up with `02 10 02` on 0x730 every 2 ms -> boot programming session (`22 F188` = KJ01-3210X-A-00, `22 D100` = 02); `27 01`/`27 02` with the level 01 LFSR key (secret read from the image); download the relinked driver, `37` CRC-16, `31 01 03 01` -> `71 01 03 01 10`; `35/36` upload of a few pages, compare with the dump; `11 01` -> app back | the recovery path up to (not including) erase/program: window timing, key, driver ABI and init on silicon | NRC 0x35 (key), 0x22 (driver header/init); no window hit (shorten the period) |
| 6 | Stay in the boot programming session 60 s with `3E 80` every 2 s; watch for resets | MCU survives without the Q&A link after a reset (weak evidence for the kernel) | reset: companion enforces Q&A; the kernel route is then doubtful |
| 7 | **Kernel entry by race** (client `race_entry=True, race_only=True`): MTA0 = 0x10000 (read back), CLEAR_MEMORY, TEST 6 ms later. Won = two TEST replies (app, then the kernel re-running 0xFFF80000), nothing erased. Then hold 60 s: TEST, EXCHANGE_ID (len 10 "SH72A0_CCP"), BUILD_CHKSUM per region against the dump, SHORT_UP of FCU status 0xFFFFA900. Power-cycle; app back | kernel entry, kernel survival time (companion/watchdog), kernel CAN timing, checksum command, FCU idle status | **Lost race = block 0x10000 is erased**: do this only with step 5 done and the full flash ready to continue in the same session. Winnable only if the NVM write takes >= 3 main-loop passes: measure it in the emulator first [open]. Kernel silent after entry: reset by companion/watchdog |
| 8 | Kernel session, first destructive step: erase 0x10000 and program it back to the **unit's own dump** (restore mode); verify; power-cycle; app back with stock behaviour | erase granularity (the client's region sums show whether 0x20000 or 0x00000 went too), erase/program times, the whole program path, with a known-good target | any FatalStop: keep power on, look before doing anything |
| 9 | Patch: sum-neutral image, blocks 0x10000 then 0x50000 | | |
| 10 | After power-cycle: app CCP read of the patched pages, UDS `22 F188`, DTCs, emulator-predicted behaviour on the road | | |

Spare all-0xFF pages (blank in both stock and patched images), usable for a no-op program test
(programming 0xFF changes no cell) inside a kernel session that will rewrite the block anyway:
0x10000 block: 0x1B000-0x1BFFF, 0x1CC00-0x1CFFF, 0x1D900-0x1FEFF (58 pages);
0x50000 block: 0x50100, 0x55000, 0x55300-0x554FF, 0x55600, 0x55800, 0x55C00, 0x55E00, 0x56000, 0x56C00,
0x57500-0x57BFF, 0x5B200-0x5BFFF, 0x5D700-0x5FBFF, 0x5FE00 (69 pages); 0x30000 block: none. Note 0x5DB40 inside
0x5D700-0x5FBFF is pointed to by calibration 0x56644 (read by 0x490E8) [read], so those bytes are data even though
blank; do not put anything there.

### Dump and the calibration alias (step 0)

The app's UPLOAD (0x39B18) reads through MTA0 and post-increments it with **no translation** [read]; only SET_MTA,
SHORT_UP and WRITE_DAQ translate. So the reference dumper's single SET_MTA at 0 followed by sequential UPLOADs
reads 0x10000-0x3FFFF truly, and its UPLOAD-is-never-retried rule keeps it from drifting. What breaks a dump:
any SET_MTA or SHORT_UP to an address in 0x10000-0x3FFFF while CAL is locked (resuming a dump in the middle,
re-reading one page, a per-chunk SET_MTA dumper): the bytes then come from 0x50000 | (addr & 0xFFFF) with no
error. A SET_MTA into 0x5FC00-0x5FDEF returns RAM. To read a single page in that range truly: GET_SEED 0x01 /
UNLOCK first, SET_MTA, then confirm with SHORT_UP 0xFFF80014 (the client does this for every app-side read).
Self-checks on any dump: CRC-B over 0x10000-0x1FFDF equals the word at 0x1FFE4, the word sum 0xC000-0x5FF7F equals
0x5FF80, and no 64 KB block of 0x10000-0x3FFFF equals 0x50000-0x5FFFF byte for byte.

## 7. Risk comparison

| | CCP kernel (Mazda code) | UDS boot + our driver |
|---|---|---|
| FCU erase/program code | Mazda's, matched to its own clock init [read] | ours, relinked; PCKAR and delays must change to the boot clock; never run on silicon before the first real erase |
| Entry | app only; gate 0xFFF8A85D bit1; first command already erases (unless race) | boot window or app `10 02`; level 01 LFSR key, secret read from the image (unconfirmed on an ECU, no lockout) |
| Address safety | none in the kernel; client + firewall only; app alias trap | boot table refuses < 0x8000 before calling the driver; driver can add its own check |
| Interruption inside a block | app hangs or boot stays: needs the UDS route | "Writ" keeps the boot; repeat the same route |
| Interruption between blocks | CCP again with the sum-neutral image | same route |
| Hardware unknown | companion/watchdog reset while the kernel runs [open] | none beyond the driver itself |
| Speed / exposure | ~15-30 s per block over CCP (assumed RTT) | a few s per block |
| Verify | BUILD_CHKSUM per page, UPLOAD read-back, all in-session | CRC-16 per segment (`37`, `31 01 FF 01`), upload |
| Silent-failure mode | none known beyond hardware resets | wrong P/E timing: verifies now, retention later |

Order of work: (a) relinked driver + emulator ROM P/E mode + full UDS download in the emulator (done:
`../driver/`, `../integration/uds/`); (b) run this client against the real kernel code in the emulator through the same `Transport`
(next phase); (c) ladder steps 0-6 on the car; (d) step 7 if the emulator shows the race is winnable; (e) steps
8-10.

## 8. The client and the model

`eps_ccp_flash.py`:

- `Transport` (send / recv / now / sleep), `GuardedTransport` (firewall above), `Ccp` (framing as the reference
  script: counter in byte 1, reply matched on `FF xx ctr`, drain before send, 50 ms x 6 retries for idempotent
  commands, 1 try for UPLOAD/PROGRAM).
- `Flasher(transport, src, dst, unit_dump, Options)`: refuses unless `dst` passes its own checks and `unit_dump`
  equals `src` on every region it will rewrite; plans by region (8 KB below 0x10000, 64 KB above, never below
  0xC000). State-based: identifies app or kernel by EXCHANGE_ID; in the app unlocks CAL+PGM, surveys the regions
  by UPLOAD (MTA0 read back each time), checks 0xFFF8A85D, enters the kernel at the first unfinished region; in
  the kernel surveys every page by BUILD_CHKSUM (UPLOAD when sums are ambiguous), erases only non-blank regions,
  checks all region sums after each erase (larger erase unit -> rewrite the extra region; any change below 0xC000
  -> FatalStop "keep power"), programs whole 256-byte pages (42 x PROGRAM_6 + PROGRAM 4) with the validity page
  last, recovers a lost reply by reading MTA0, verifies each page, reads back every changed page, verifies every
  region at the end; PROGRAM 0 only with `end_session=True` (tolerates the double DTO). Re-running it resumes from whatever state it
  finds.
- Restore = `restore --patched P --unit-dump D --current-dump NOW`: writes the unit's own dump back. NOW is a fresh
  dump of the unit as it is; the plan refuses unless it holds P on every region it will rewrite.
- `--dry-run` (default) prints the frame plan by running against `kernel_model.py`. `--execute --transport
  mod:factory` is for the emulator; there is no CAN backend in the file.

`kernel_model.py` models: app dispatcher with translation, key, gates, one CRO per 4 ms pass, NVM latency in
passes and the hand-over (CRO buffer re-dispatched, mailbox cleared); kernel dispatcher, page buffer, flush and
erase semantics (AND-programming, double-program detection), BUILD_CHKSUM strides, PROGRAM 0 double DTO,
mailbox overwrite; the real 64 KB erase map (and a 128 KB what-if); power loss before/mid erase or page, program/erase errors; frame
loss both ways; `boot_outcome()` from the boot and start-up rules.

Tests run (52 passed, on the stand-in images and on our image): image checks reproduce the stored CRCs and sum;
the target differs in three blocks; sum-neutral mixes all boot, plain mix hangs; firewall refusals (7 addresses, 7 commands,
oversize, missing read-back); planner refusals (change below 0xC000, unit-dump mismatch, target failing checks);
full patch (sum-neutral and plain), restore, no-op, 128 KB erase unit, frame loss both ways, program error with
block redo, alias trap without CAL unlock (refused before any erase), relay gate, resume after host crash, race
won / won-then-flash / lost, the eleven power-loss points of 4.2, and PROGRAM 0 only on request.

## 9. Not proven

- Everything on hardware: the kernel has never been entered on any car we know of; only app CCP reads are proven
  (reference dumper).
- Companion IC / external watchdog behaviour while the kernel runs.
- Data-flash reads over CCP on silicon (read enable is set by the app; done in the emulator).
- XIN = 10 MHz (from the boot's CAN timing and the PBAN values; not measured).
- Erase/program durations, delay() time base (1 us assumed from CMT0 = Pphi/8 at 40 MHz), CAN round-trip time.
- Meaning of 0xFFF8A85D bit1 and the vehicle state in which it is clear.
- NVM write latency in main-loop passes (decides whether the race entry of step 7 can work).
- That the compensation words are never read (no reference found; emulator run of the sum-neutral image pending).
- The model is written from our reading of the code; the emulator run of the real kernel through the same
  `Transport` is the check of the model itself.
- The UDS driver (`../driver/`) has run only in the emulator; the UDS key has not been accepted by an ECU.

## 10. Addendum (2026-12-05)

### 10.1 Reading the data flash over CCP

Yes, through the app, with no unlock [read for the register writes, inferred for the result]:
- The data flash (EEPROM, 32 KB, manual Table 1.6) is read by the CPU at 0x80100000-0x80107FFF when EEPRE0/EEPRE1
  (0xFFFFA840/0xFFFFA842) enable it. The app's FCU init writes EEPRE0 = 0x2DFF, EEPRE1 = 0xD2FF [read 0x2F89C,
  0x2F8A0] (the boot and kernel write the same, 0x4E88 / 0xA9C8), and the app's NVM manager reads its records
  from 0x80100000 + offset by CPU.
- App SET_MTA leaves 0x801xxxxx untranslated (0x37758 only remaps 0x10000-0x3FFFF and 0x5FC00-0x5FDEF), UPLOAD
  reads raw. So `SET_MTA 0x80100000` + 6554 UPLOADs of 5 bytes dump it, exactly like the reference dumper's SRAM
  mode (`do_dump(..., start=0x80100000, length=0x8000)` in spirit; it would need that range added).
- Caveat [read manual 25, p. ~990]: "If data is read from erased EEPROM by the CPU, undefined values are read."
  Erased 2 KB blocks may read differently on two passes. Compare the passes per 2 KB block; blocks that differ
  between passes are erased (the FCU blank check 0x71/0xD0 that tells for sure is not reachable over CCP). For a
  restore only the written blocks matter. `dataflash_full.bin` from the UART dump (another unit) is 32768 bytes.
- In the kernel the same read works (kernel `fcu_init_rom` writes EEPRE too); the kernel's PROGRAM size 0 leaves
  FENTRYR = 0xAA80 (data-flash P/E), so read data flash before that, not after.

### 10.2 Clock check

| context | CCDR (0xFF46E804) | PBCDR (0xFF46E808) | f(PBA) at f(SYS) = 80 MHz | PBAN written |
|---|---|---|---|---|
| boot `clock_init` | 0x22 [read 0x4C5E] | 0x33130000 (PBAD /8) [read 0x4C6C] | 10 MHz | 0x0A [read 0x4EB8/0x4EC8] |
| app 0x2F2EA | 0x00 [read 0x2F418] | 0x11130000 (PBAD /2) [read 0x2F426] | 40 MHz | 0x28 [read 0x2F8CC/0x2F8DC] |
| kernel `sys_init` 0xA7B2 | 0x00 [read 0xA852] | 0x11110000 (PBAD /2) [read 0xA860] | 40 MHz | 0x28 ROM init [read 0xA9F8/0xAA08] and `fcu_enter_pe` [read 0x990E/0x9922] |

f(SYS) = f(PLL) = 8 x f(XIN) on the SH72A0, XIN 8 or 10 MHz [read: manual 5.1, clock diagram]. The boot runs
f(PBA) = 10 MHz and writes PBAN 0x0A; the app and the kernel run 40 MHz and write 0x28 (0xAA08 and 0x2F8DC write
r7 = 0x28). Each context's PBAN matches its own divider. XIN = 10 MHz is [inferred] from the boot's CAN timing (500 kbit/s with
prescaler 1 and 20 tq needs f(PBA) = 10 MHz); with XIN = 8 MHz all three would be off by the same
factor 0.8, and the boot's 500 kbit/s would not work, so 10 MHz it is. The kernel does not depend on the app's
clock: it reprograms CCDR/PBCDR in `sys_init` before touching the FCU. For a UDS driver: PBAN 0x0A, and the CMT0
delay (Pphi/8) runs at 1.25 counts/us instead of 5.

### 10.3 Mazda's own reflash (dealer tool flash sequence for this ECU) [read]

Process "Flash": EnterProgramming (`10 02`) -> ProgrammingFlashSecurity (`27`) -> Method3Download of the SBL
(secondary boot loader = the RAM flash driver) -> ActivateSBL (`31 01 03 01`) -> resume-point bookkeeping ->
Erase (`31 01 FF 00`) -> Method3Download of the application -> PostFlash CheckValidApplication (`31 01 03 04`)
-> ExitProgramming / ResetModule; on a comms failure it resets the module, re-enters `10 02` and repeats from
the resume point. That is the UDS route, with the driver supplied in Mazda's package. The CCP
kernel is not used by IDS for this ECU. For the comparison in section 7 this means: the UDS route is the one
Mazda relies on in the field, its retry-after-reset design depends on "Writ", and the only piece we lack is
the SBL. If Mazda's EPS SBL can be obtained (VBF/ODX package), the UDS route with
Mazda's own SBL beats both options here and the recommendation changes to: UDS with Mazda's SBL, CCP only for
reading and independent verification.
