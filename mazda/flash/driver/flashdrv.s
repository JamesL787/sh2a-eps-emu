; RAM flash driver for the KJ01 bootloader of the Mazda KSD5 EPS (Renesas SH72A0, SH-2A core).
; Loads at 0xFFF80000, max 0x800 bytes. HIS header as checked by the boot at 0x3BF0.
; Assembled by sh2asm.py (plain SH-2 subset). Design and evidence: DESIGN.md.
;
; Conventions
;   * Every entry is called by the boot with r4 = parameter block (0xFFF80D94). The common prologue
;     saves r8-r14, PR and SR, raises the interrupt mask to 15, and keeps r4 in r14 for the whole call.
;   * Internal subroutines return a status in r0 (0 = ok) and may clobber r0-r7. Any of r8-r13 they use
;     is pushed/popped by the subroutine itself. r14 is never modified below the prologue.
;   * The boot's watchdog callback (RAM copy of tick_service, 0xFFF80DF0) clobbers r0-r7 and T.
;   * Every register/constant wider than 8 bits is a named .long literal placed after the routine using it.
;   * Every delayed branch has a nop in its delay slot (enforced by the assembler).
;   * No FCU command is issued before all argument checks pass. The only memory this code writes:
;     FCU registers, the ROM P/E alias of the validated target, RCCR, the param block error word,
;     and its own stack frame.

        .org    0xFFF80000

; ---------------------------------------------------------------------------------------------- header
hdr:    .byte   0x01, 0x00, 0x50, 0x22          ; boot checks [0]==01, [2]==50, [3]==22 (0x3BF4..0x3C0A)
        .long   ent_init                        ; +0x04 init(param)    called by 31 01 03 01 (0x3C24)
        .long   ent_deinit                      ; +0x08 deinit(param)  called by 10 02 when ready (0x3C4A)
        .long   ent_erase                       ; +0x0C erase(param)   called per block by 0x28B6 via 0x3CF2
        .long   ent_write                       ; +0x10 write(param)   called per 0x100 page by 0x3CC4
        .if GUARD
        .long   0x5A504647                      ; +0x14 'ZPFG' marker: guard variant (not used by the boot)
        .elif PIM
        .long   0x5A505030 + PIM               ; +0x14 'ZPP7' / 'ZPP8': product-MAT device-name variant
        .elif DIAG
        .long   0x5A504430 + DIAG               ; +0x14 'ZPD1'..'ZPD7': diagnostic init-only variant, stage DIAG
        .else
        .long   0x5A504644                      ; +0x14 'ZPFD' marker: production (not used by the boot)
        .endif
        .long   0x00010200                      ; +0x18 driver version 1.2 (review L1 L3 M1 M3; manual review G2 G4 G7)
blob_size_field:
        .long   blob_end - hdr                  ; +0x1C size in bytes
cksum_field:
        .long   0                               ; +0x20 patched by build.py: sum of all longs == 0 mod 2^32

; ---------------------------------------------------------------------------------------------- error codes
        .equ    E_SELFSUM,      0x1001          ; blob checksum mismatch
        .equ    E_CALLBACK,     0x1002          ; param+0x14 is not 0xFFF80DF0
        .equ    E_WDTPTR,       0x1003          ; *(0xFFF80FF8) is not 0xFFF80F74
        .equ    E_RAMCOPY,      0x1004          ; RAM tick_service / wdt_kick copy differs from boot ROM
        .equ    E_CLOCK,        0x1005          ; PBCDR.PBAD is not /8 (f(PBA) would not be 10 MHz)
        .equ    E_CMT,          0x1006          ; CMT1 not free-running at f(PBA)/8 over 0..0xFFFF
        .equ    E_PIM,          0x1007          ; PIM variants: product-MAT device name is not the one this variant tests
        .equ    E_RANGE_HARD,   0x2001          ; outside 0x8000..0x5FFFF (hard limit)
        .equ    E_RANGE_POLICY, 0x2002          ; outside POLICY_LO..0x5FFFF
        .equ    E_ALIGN,        0x2003          ; erase not exactly one block / write not one aligned page
        .equ    E_DATAPTR,      0x2004          ; write data pointer not inside boot RAM
        .equ    E_FCU_NOT_IDLE, 0x3001          ; FCU not idle in read mode before the operation
        .equ    E_FENTRY_SET,   0x3002          ; FENTRYR did not read back 0x0001 after AA01
        .equ    E_NOTIFY_TMO,   0x3003          ; peripheral clock notification did not finish
        .equ    E_NOTIFY_ERR,   0x3100          ; | FSTATR0: notification rejected
        .equ    E_CMD_TMO,      0x3004          ; erase/program FRDY timeout (FCU reset + re-notify done)
        .equ    E_EXIT_RESET,   0x3005          ; FRDY=0 at exit, FCU reset
        .equ    E_EXIT_LOCKED,  0x3006          ; error bits could not be cleared
        .equ    E_EXIT_FENTRY,  0x3007          ; FENTRYR not 0 after AA00
        .equ    E_EXIT_FASTAT,  0x3008          ; FASTAT not 0 after exit
        .equ    E_FCU_FW,       0x3009          ; FSTATR1 FCUERR/FRDTCT/FRCRCT seen in this driver session (now or before
                                                ;   an FRESET cleared it). Sticky: every later call returns it without
                                                ;   touching the FCU. The FCU firmware must be re-copied (manual p.922,
                                                ;   956); only the boot does that, at reset (0x4E38): power cycle
        .equ    E_NOT_BLANK,    0x4001          ; write target page not erased (no FCU command issued)
        .equ    E_VERIFY_PROG,  0x4002          ; page read-back differs from source
        .equ    E_VERIFY_ERASE, 0x4003          ; block read-back not all 0xFF
        .equ    E_CMD,          0x8000          ; | (FPESTAT & 0x3F) << 8 | FSTATR0: erase/program error

; ---------------------------------------------------------------------------------------------- policy
        .equ    HARD_LO,   0x00008000           ; never below: boot block 0x0-0x7FFF
        .equ    HARD_HI,   0x00060000           ; never at/above: end of the image / memory table
        .if DIAG
        .equ    POLICY_LO, 0x00060000           ; diagnostic variants: empty policy window, every erase/write is
                                                ;   refused with 0x2002 before any FCU access (init-only drivers)
        .else
        .equ    POLICY_LO, 0x0000C000           ; default build: 0x8000-0xBFFF (CCP kernel block) refused too
        .endif
        .equ    POLICY_HI, 0x00060000
        .equ    PE_OFFSET, 0x80800000           ; ROM P/E address = read address + 0x80800000 (manual Fig 24.1)
        .equ    PBAN_MHZ,  10                   ; f(PBA) in boot context = f(PLL) / 8 = 10 MHz:
                                                ;   boot clock_init 0x4C6C PBCDR = 0x33130000 (PBAD=3, /8),
                                                ;   boot fcu_init 0x4EC8 PBAN = 10. The app (0x2F426 PBCDR
                                                ;   0x11130000, PBAD=1, /2) and the CCP kernel (0xA860 PBCDR
                                                ;   0x11110000) run at 40 MHz and write PBAN 0x28 (0x2F8DC,
                                                ;   0xAA08, 0x9922): right there, wrong here. chk_clock gates it.

; timeouts in CMT1 counts (f(PBA)/8 = 1.25 MHz -> 0.8 us per count); caps are iteration backstops
        .equ    ERASE_TMO,  3125000             ; 2.5 s   (manual: tE128K max 2240 ms x 1.1 = 2464 ms)
        .equ    ERASE_CAP,  12500000
        .equ    PROG_TMO,   37500               ; 30 ms   (manual: tP256 max 12 ms x 1.1 = 13.2 ms)
        .equ    PROG_CAP,   150000
        .equ    NOTIFY_TMO, 12500               ; 10 ms   (manual: tPCAN 120 us at 25 MHz)
        .equ    NOTIFY_CAP, 50000
        .equ    RESET_HOLD, 250                 ; 200 us  (Mazda kernel holds ~20 us; tRESW = 100 us)
        .equ    RESET_CAP,  20000
        .equ    CMT_SPIN,   4000                ; chk_cmt1 polls (L3): CMT1 moves every 0.8 us = 16 CPU clocks at
                                                ;   20 MHz, so a running counter is seen within a few polls; 4000
                                                ;   polls of <= 1.5 us each end in <= 6 ms, far below any watchdog

; ---------------------------------------------------------------------------------------------- entries
ent_init:
        mov     #1, r1
        bra     common
        nop
ent_deinit:
        mov     #2, r1
        bra     common
        nop
ent_erase:
        mov     #3, r1
        bra     common
        nop
ent_write:
        mov     #4, r1                          ; falls through into common

common:
        mov.l   r8, @-r15
        mov.l   r9, @-r15
        mov.l   r10, @-r15
        mov.l   r11, @-r15
        mov.l   r12, @-r15
        mov.l   r13, @-r15
        mov.l   r14, @-r15
        sts.l   pr, @-r15
        stc     sr, r2
        mov.l   r2, @-r15                       ; caller's SR
        stc     vbr, r3
        mov.l   r3, @-r15                       ; caller's VBR (the boot never sets it: 0 = vectors in ROM)
        mov     r2, r0
        or      #0xF0, r0                       ; I3..I0 = 15 (boot already runs masked; defensive)
        ldc     r0, sr
        mov.l   cm_VBR, r3
        ldc     r3, vbr                         ; RAM vectors for the whole call (manual review G2, p.979)
        mov     r4, r14                         ; r14 = param block for the whole call
        mov     r1, r13                         ; r13 = entry number (fw_note clobbers r0/r1)
        bsr     fw_note                         ; FSTATR1 errors left by anything before this call
        nop
        tst     r0, r0
        bf      c_fw                            ; FCU firmware error seen in this session: refuse, touch nothing
        mov     r13, r0
        cmp/eq  #1, r0
        bt      c_init
        cmp/eq  #2, r0
        bt      c_deinit
        cmp/eq  #3, r0
        bt      c_erase
        bra     c_write                         ; r1 == 4 (only remaining entry)
        nop
c_init:
        bsr     op_init
        nop
        bra     c_done
        nop
c_deinit:
        bsr     op_deinit
        nop
        bra     c_done
        nop
c_erase:
        .if DIAG == 0
        bsr     op_erase
        nop
        bra     c_done
        nop
        .endif
c_write:
        .if DIAG == 0 and GUARD == 0
        bsr     op_write
        nop
        .else
        mov.l   cm_E_POLICY, r0                 ; no erase (DIAG) / no write (DIAG, GUARD) in this variant
        .endif
c_done:
        mov     r0, r13
        bsr     fw_note                         ; FSTATR1 after the operation, before anything else can reset it
        nop
        tst     r0, r0
        bt      c_store
c_fw:
        mov.l   cm_E_FCU_FW, r13
c_store:
        mov     r13, r0
        mov.w   r0, @(4,r14)                    ; param+4: u16 error code, read by the boot (0x3C2E/3CDA/3CFA)
        mov.l   @r15+, r2
        ldc     r2, vbr                         ; restore caller's VBR on every return path
        mov.l   @r15+, r2
        ldc     r2, sr                          ; restore caller's SR
        lds.l   @r15+, pr
        mov.l   @r15+, r14
        mov.l   @r15+, r13
        mov.l   @r15+, r12
        mov.l   @r15+, r11
        mov.l   @r15+, r10
        mov.l   @r15+, r9
        mov.l   @r15+, r8
        rts                                     ; r0 = error code as well
        nop
        .align  4
cm_VBR:         .long   vec_tab - 16            ; vector n at VBR + 4n: vec_tab holds vectors 4..16
cm_E_FCU_FW:    .long   E_FCU_FW
        .if DIAG or GUARD
cm_E_POLICY:    .long   E_RANGE_POLICY
        .endif

; ---------------------------------------------------------------------------------------------- init
; Checks everything the later calls rely on, then proves ROM P/E entry + clock notification + exit once.
; Stages (DESIGN.md 12): 1 selfsum, 2 callback, 3 FCU idle, 4 RAM copy, 5 clock, 6 CMT1, 7 P/E entry + exit,
; production: + notification. A DIAG=K build returns 0 right after stage K (later stages are not assembled).
; GUARD build: after a clean probe, erase + blank-check block 0x50000 (the validity word 0x5FFFE) through the same
; erase path the boot's FF00 uses. No data-flash access, so "Writ" is untouched whatever happens here.
op_init:
        sts.l   pr, @-r15
        bsr     chk_selfsum
        nop
        tst     r0, r0
        bf      oi_ret
        .if DIAG == 1
        bra     oi_ret                          ; r0 = 0
        nop
        .else
        bsr     chk_cb_ptr
        nop
        tst     r0, r0
        bf      oi_ret
        .if DIAG == 2
        bra     oi_ret
        nop
        .else
        bsr     chk_fcu_idle                    ; also guarantees FENTRYR == 0 before the ROM reads below
        nop
        tst     r0, r0
        bf      oi_ret
        .if DIAG == 3
        .if PIM
        bsr     chk_pim                         ; FENTRYR == 0 proven just above
        nop
        .endif
        bra     oi_ret
        nop
        .else
        bsr     chk_ramcopy
        nop
        tst     r0, r0
        bf      oi_ret
        .if DIAG == 4
        bra     oi_ret
        nop
        .else
        bsr     chk_clock
        nop
        tst     r0, r0
        bf      oi_ret
        .if DIAG == 5
        bra     oi_ret
        nop
        .else
        bsr     chk_cmt1
        nop
        tst     r0, r0
        bf      oi_ret
        .if DIAG == 6
        bra     oi_ret
        nop
        .else
        mov.l   oi_PROBE_PE, r12                ; RA used for the probe: alias of 0x10000 (in the window)
        bsr     pe_enter_notify                 ; (DIAG == 7: entry only, no notification)
        nop
        mov     r0, r8
        bsr     pe_leave                        ; always leave P/E mode, whatever enter returned
        nop
        tst     r8, r8
        .if GUARD
        bf      oi_enter_err
        tst     r0, r0
        bf      oi_ret                          ; exit not clean: no erase
        mov     #5, r8
        shll16  r8                              ; r8 = 0x50000
        mov     #1, r9
        shll16  r9                              ; r9 = 0x10000
        bsr     erase_r8r9                      ; all erase checks apply: range, policy, block shape, FCU idle
        nop
        bra     oi_ret                          ; r0 = erase result (0 = block 0x50000 erased and reads all FF)
        nop
oi_enter_err:
        .else
        bt      oi_ret                          ; enter ok -> return exit status
        .endif
        mov     r8, r0                          ; first error wins
        .endif
        .endif
        .endif
        .endif
        .endif
        .endif
oi_ret:
        lds.l   @r15+, pr
        rts
        nop

; ---------------------------------------------------------------------------------------------- deinit
; Leaves the FCU in ROM read mode. The boot then zeroes 0xFFF80000-0xFFF807FF (0x3C50..0x3C68).
op_deinit:
        sts.l   pr, @-r15
        bsr     chk_cb_ptr
        nop
        tst     r0, r0
        bf      od_ret
        mov.l   od_FENTRYR, r1
        mov.w   @r1, r0
        extu.w  r0, r0
        tst     r0, r0
        bt      od_ret                          ; already read mode -> 0
        mov.l   oi_PROBE_PE, r12
        bsr     pe_leave
        nop
od_ret:
        lds.l   @r15+, pr
        rts
        nop
        .align  4
od_FENTRYR:     .long   0xFFFFA902
oi_PROBE_PE:    .long   0x00010000 + PE_OFFSET  ; RA for init's probe and deinit: alias of 0x10000

        .if DIAG == 0
; ---------------------------------------------------------------------------------------------- erase
; param+8 = address, param+0xC = length (boot 0x3CEC/0x3CEE). Exactly one erase block per call.
; erase_r8r9: same with r8 = address, r9 = length (GUARD init); every check below applies to both.
op_erase:
        mov.l   @(8,r14), r8                    ; r8 = address
        mov.l   @(12,r14), r9                   ; r9 = length
erase_r8r9:
        sts.l   pr, @-r15
        bsr     chk_cb_ptr
        nop
        tst     r0, r0
        bf      oe_ret
        mov     r8, r4
        mov     r9, r5
        bsr     chk_range
        nop
        tst     r0, r0
        bf      oe_ret
        ; block size by address: EB04..EB07 are 8 KB (below 0x10000), EB08.. are 64 KB (manual Fig 24.2)
        mov.l   oe_BLK64K, r1                   ; 0x10000: 64 KB block size and the EB08 boundary
        cmp/hs  r1, r8                          ; T = addr >= 0x10000
        mov.l   oe_BLK8K, r10
        bf      oe_have_size
        mov     r1, r10
oe_have_size:
        mov.l   pf_E_ALIGN, r0
        cmp/eq  r10, r9                         ; length must be exactly one block
        bf      oe_ret
        mov     r10, r1
        add     #-1, r1
        tst     r1, r8                          ; T = (addr & (size-1)) == 0
        bf      oe_ret
        bsr     chk_fcu_idle
        nop
        tst     r0, r0
        bf      oe_ret
        ; ---- all checks passed: first FCU command below
        mov.l   pf_PE_OFFSET, r12
        add     r8, r12                         ; r12 = P/E alias of the block start
        bsr     pe_enter_notify
        nop
        tst     r0, r0
        bf      oe_fail_exit
        mov     #0x20, r0                       ; block erase: 20 @BA, D0 @BA (Table 24.13)
        mov.b   r0, @r12
        mov     #-48, r0                        ; 0xD0
        mov.b   r0, @r12
        mov.l   oe_ERASE_TMO, r4
        mov.l   oe_ERASE_CAP, r5
        bsr     wait_frdy
        nop
        bsr     pe_finish                       ; timeout -> reset; else status; leave P/E; cache flush
        nop
        tst     r0, r0
        bf      oe_ret
        mov     r8, r4
        mov     r9, r5
        bsr     verify_ff                       ; read-mode blank check of the whole block
        nop
        tst     r0, r0
        bt      oe_ret
        mov.l   oe_E_VERIFY_ERASE, r0
        bra     oe_ret
        nop
oe_fail_exit:
        bsr     pe_fail                         ; entry failed: leave P/E, keep the entry error, cache flush
        nop
oe_ret:
        lds.l   @r15+, pr
        rts
        nop
        .align  4
oe_BLK8K:       .long   0x00002000
oe_BLK64K:      .long   0x00010000
oe_ERASE_TMO:   .long   ERASE_TMO
oe_ERASE_CAP:   .long   ERASE_CAP
oe_E_VERIFY_ERASE: .long E_VERIFY_ERASE

        .endif

        .if DIAG == 0 and GUARD == 0

; ---------------------------------------------------------------------------------------------- write
; param+8 = address, param+0xC = length (always 0x100), param+0x10 = data pointer (boot 0x3CA6..0x3CAC).
op_write:
        sts.l   pr, @-r15
        bsr     chk_cb_ptr
        nop
        tst     r0, r0
        bf      ow_ret
        mov.l   @(8,r14), r8                    ; r8 = address
        mov.l   @(12,r14), r9                   ; r9 = length
        mov.l   @(16,r14), r10                  ; r10 = data pointer
        mov     r8, r4
        mov     r9, r5
        bsr     chk_range
        nop
        tst     r0, r0
        bf      ow_ret
        mov.l   pf_E_ALIGN, r0
        mov     #1, r1
        shll8   r1                              ; 0x100
        cmp/eq  r1, r9                          ; length must be exactly 0x100
        bf      ow_ret
        mov     r8, r1
        extu.b  r1, r1
        tst     r1, r1                          ; address must be 0x100 aligned
        bf      ow_ret
        mov.l   ow_E_DATAPTR, r0
        mov.l   ow_RAM_LO, r1
        cmp/hs  r1, r10                         ; T = data >= 0xFFF80800
        bf      ow_ret
        mov.l   ow_RAM_LAST, r1
        cmp/hs  r10, r1                         ; T = 0xFFF8BF00 >= data  (data+0x100 <= 0xFFF8C000)
        bf      ow_ret
        bsr     chk_fcu_idle
        nop
        tst     r0, r0
        bf      ow_ret
        mov     r8, r4                          ; never program over non-erased cells (manual 24.9.2 (6))
        mov     r9, r5                          ; 0x100
        bsr     verify_ff
        nop
        tst     r0, r0
        bt      ow_blank
        mov.l   ow_E_NOT_BLANK, r0
        bra     ow_ret
        nop
ow_blank:
        mov     r10, r5
        bsr     src_all_ff
        nop
        tst     r0, r0
        bt      ow_ret                          ; source page all 0xFF and target blank: nothing to program
        ; ---- all checks passed: first FCU command below
        mov.l   pf_PE_OFFSET, r12
        add     r8, r12                         ; r12 = P/E alias of the page
        bsr     pe_enter_notify
        nop
        tst     r0, r0
        bf      ow_fail_exit
        mov     #-24, r0                        ; 0xE8 @WA        (Table 24.13 program, 131 cycles)
        mov.b   r0, @r12
        mov     #-128, r0                       ; 0x80 @WA
        mov.b   r0, @r12
        mov     r12, r1                         ; r1 = P/E write pointer
        mov     r10, r2                         ; r2 = source pointer (RAM)
        mov.l   ow_WORDS, r3                    ; 128 words
ow_word:
        mov.b   @r2+, r0
        extu.b  r0, r0
        shll8   r0
        mov.b   @r2+, r4
        extu.b  r4, r4
        or      r4, r0
        mov.w   r0, @r1                         ; word n at WA + 2n (same order as Mazda 0x9A54..0x9A60)
        add     #2, r1
        dt      r3
        bf      ow_word
        mov     #-48, r0                        ; 0xD0 @WA
        mov.b   r0, @r12
        mov.l   ow_PROG_TMO, r4
        mov.l   ow_PROG_CAP, r5
        bsr     wait_frdy
        nop
        bsr     pe_finish
        nop
        tst     r0, r0
        bf      ow_ret
        mov     r8, r4
        mov     r10, r5
        bsr     verify_eq                       ; read-mode compare of the 256 programmed bytes
        nop
        tst     r0, r0
        bt      ow_ret
        mov.l   ow_E_VERIFY_PROG, r0
        bra     ow_ret
        nop
ow_fail_exit:
        bsr     pe_fail
        nop
ow_ret:
        lds.l   @r15+, pr
        rts
        nop
        .align  4
ow_E_DATAPTR:   .long   E_DATAPTR
ow_RAM_LO:      .long   0xFFF80800
ow_RAM_LAST:    .long   0xFFF8BF00
ow_E_NOT_BLANK: .long   E_NOT_BLANK
ow_WORDS:       .long   128
ow_PROG_TMO:    .long   PROG_TMO
ow_PROG_CAP:    .long   PROG_CAP
ow_E_VERIFY_PROG: .long E_VERIFY_PROG
        .endif

        .if DIAG == 0
; Finish a P/E command. r0 = wait_frdy result (0 ready, 1 timeout). Timeout: fcu_reset (re-notify, read mode) and
; E_CMD_TMO. Ready: cmd_status, then pe_leave; the command error wins over the exit status. Then ROM cache flush.
; pe_fail: r0 = pe_enter_notify error; leave P/E and keep that error. r0 = result. Clobbers r11.
pe_finish:
        sts.l   pr, @-r15
        tst     r0, r0
        bt      pf_ready
        bsr     fcu_reset                       ; FRDY timeout: FCU reset, re-notify, exit (Fig 24.20)
        nop
        mov.l   pf_E_CMD_TMO, r0
        bra     pf_flush
        nop
pe_fail:
        sts.l   pr, @-r15
        bra     pf_leave
        nop
pf_ready:
        bsr     cmd_status                      ; r0 = 0 or E_CMD|FPESTAT|FSTATR0
        nop
pf_leave:
        mov     r0, r11
        bsr     pe_leave
        nop
        tst     r11, r11
        bt      pf_flush
        mov     r11, r0                         ; command (or entry) error wins over exit status
pf_flush:
        mov     r0, r11
        bsr     rom_cache_flush
        nop
        mov     r11, r0
        lds.l   @r15+, pr
        rts
        nop
        .align  4
pf_E_CMD_TMO:   .long   E_CMD_TMO
pf_E_ALIGN:     .long   E_ALIGN                 ; shared by op_erase / op_write
pf_PE_OFFSET:   .long   PE_OFFSET


; ---------------------------------------------------------------------------------------------- range
; r4 = address, r5 = length. Two independent checks with separate constants. No hardware access.
chk_range:
        mov.l   cr_E_HARD, r0
        tst     r5, r5
        bt      cr_ret                          ; length 0
        mov     r4, r6
        add     r5, r6                          ; r6 = end (exclusive)
        cmp/hi  r4, r6                          ; T = end > addr (no 32-bit wrap)
        bf      cr_ret
        mov.l   cr_HARD_LO, r1
        cmp/hs  r1, r4                          ; T = addr >= 0x8000
        bf      cr_ret
        mov.l   cr_HARD_HI, r1
        cmp/hs  r6, r1                          ; T = 0x60000 >= end
        bf      cr_ret
        mov.l   cr_E_POLICY, r0
        mov.l   cr_POLICY_LO, r1
        cmp/hs  r1, r4                          ; T = addr >= POLICY_LO
        bf      cr_ret
        mov.l   cr_POLICY_HI, r1
        cmp/hs  r6, r1                          ; T = POLICY_HI >= end
        bf      cr_ret
        mov     #0, r0
cr_ret:
        rts
        nop
        .align  4
cr_E_HARD:      .long   E_RANGE_HARD
cr_HARD_LO:     .long   HARD_LO
cr_HARD_HI:     .long   HARD_HI
cr_E_POLICY:    .long   E_RANGE_POLICY
cr_POLICY_LO:   .long   POLICY_LO
cr_POLICY_HI:   .long   POLICY_HI
        .endif

; ---------------------------------------------------------------------------------------------- checks
; Sum of all longs of the blob (header..blob_end) must be 0.
chk_selfsum:
        mov.l   cs_BASE, r1
        mov.l   cs_NLONGS, r2
        mov     #0, r3
cs_loop:
        mov.l   @r1+, r4
        add     r4, r3
        dt      r2
        bf      cs_loop
        mov     #0, r0
        tst     r3, r3
        bt      cs_ret
        mov.l   cs_E_SELFSUM, r0
cs_ret:
        rts
        nop
        .align  4
cs_BASE:        .long   hdr
cs_NLONGS:      .long   (blob_end - hdr) >> 2
cs_E_SELFSUM:   .long   E_SELFSUM


        .if DIAG == 0 or DIAG >= 4
; The RAM code the callback runs must be byte-identical to the boot ROM it was copied from (0x49B2):
; 0x4A58..0x4BDB -> 0xFFF80DF0 (tick_service + its literal pool), 0x22EE..0x2359 -> 0xFFF80F74 (wdt_kick),
; and the kick pointer 0xFFF80FF8 must point at the RAM wdt_kick. Reads ROM: call only with FENTRYR == 0.
chk_ramcopy:
        sts.l   pr, @-r15
        mov.l   rc_WDTPTR, r1
        mov.l   @r1, r1
        mov.l   rc_WDT_RAM, r2
        mov.l   rc_E_WDTPTR, r0
        cmp/eq  r1, r2
        bf      rc_ret
        mov.l   rc_E_RAMCOPY, r0
        mov.l   rc_TICK_ROM, r1
        mov.l   cp_CALLBACK, r2                 ; RAM tick_service 0xFFF80DF0
        mov     #97, r3
        shll    r3                              ; 0x184 bytes = 194 halfwords
        bsr     rc_cmp
        nop
        bf      rc_ret
        mov.l   rc_WDT_ROM, r1
        mov.l   rc_WDT_RAM, r2
        mov     #54, r3                         ; 0x6C bytes = 54 halfwords
        bsr     rc_cmp
        nop
        bf      rc_ret
        mov     #0, r0
rc_ret:
        lds.l   @r15+, pr
        rts
        nop
; r3 halfwords at r1 (ROM) and r2 (RAM). T = 1 if equal. Clobbers r1-r5.
rc_cmp:
        mov.w   @r1+, r4
        mov.w   @r2+, r5
        cmp/eq  r4, r5
        bf      rc_cret
        dt      r3
        bf      rc_cmp
        sett
rc_cret:
        rts
        nop
        .align  4
rc_WDTPTR:      .long   0xFFF80FF8
rc_WDT_RAM:     .long   0xFFF80F74
rc_E_WDTPTR:    .long   E_WDTPTR
rc_E_RAMCOPY:   .long   E_RAMCOPY
rc_TICK_ROM:    .long   0x00004A58
rc_WDT_ROM:     .long   0x000022EE
        .endif

; The callback the boot hands over must be the RAM copy of tick_service (set at 0x3C20).
chk_cb_ptr:
        mov.l   @(20,r14), r1                   ; param+0x14
        mov.l   cp_CALLBACK, r2
        mov     #0, r0
        cmp/eq  r1, r2
        bt      cp_ret
        mov.l   cp_E_CALLBACK, r0
cp_ret:
        rts
        nop
        .align  4
cp_CALLBACK:    .long   0xFFF80DF0
cp_E_CALLBACK:  .long   E_CALLBACK

        .if DIAG == 0 or DIAG >= 5
; PBCDR (0xFF46E808) PBAD b25-24 must be 3 (/8): the clock the boot set at 0x4C6C, for which it notifies PBAN 10.
chk_clock:
        mov.l   ck_PBCDR, r1
        mov.l   @r1, r0
        shlr16  r0
        shlr8   r0
        and     #3, r0
        cmp/eq  #3, r0
        mov     #0, r0
        bt      ck_ret
        mov.l   ck_E_CLOCK, r0
ck_ret:
        rts
        nop
        .align  4
ck_PBCDR:       .long   0xFF46E808
ck_E_CLOCK:     .long   E_CLOCK
        .endif

        .if DIAG == 0 or DIAG >= 6
; CMT1 is the time base of every timeout: it must be started (CM01STR bit1, boot 0x3D60), count f(PBA)/8
; (CM1CR CKS = 0), run over 0..0xFFFF (CM1CMSE = 0xFFFF, reset value; boot never writes it) and advance.
chk_cmt1:
        mov.l   cm_CMT, r1                      ; CMT base: CM01STR +0, CM1CR +8, CM1CNT +10, CM1CMSE +12
        mov.w   @r1, r0
        tst     #2, r0
        bt      cm_fail                         ; STR1 = 0
        mov.w   @(8,r1), r0
        tst     #3, r0
        bf      cm_fail                         ; CKS != 0
        mov.w   @(12,r1), r0
        cmp/eq  #-1, r0                         ; CM1CMSE = 0xFFFF (sign-extended)
        bf      cm_fail
        mov.w   @(10,r1), r0
        mov     r0, r2                          ; first CM1CNT sample
        mov.l   cm_SPIN, r3
cm_spin:
        mov.w   @(10,r1), r0
        cmp/eq  r2, r0
        bf      cm_ok                           ; counter moved
        dt      r3
        bf      cm_spin
cm_fail:
        mov.l   cm_E_CMT, r0
        rts
        nop
cm_ok:
        mov     #0, r0
        rts
        nop
        .align  4
cm_CMT:         .long   0xFFFEC000
cm_E_CMT:       .long   E_CMT
cm_SPIN:        .long   CMT_SPIN                ; L3: bounded far below the watchdog, see CMT_SPIN
        .endif

        .if DIAG == 0 or DIAG >= 3
; FCU idle in ROM read mode: FENTRYR == 0, FSTATR0 = FRDY only (no error / suspend bits),
; FSTATR1 FCUERR/FRDTCT/FRCRCT == 0, FASTAT == 0, ROMMAT.ROMSEL == 0 (user MAT). Registers only.
chk_fcu_idle:
        mov.l   fi_E_NOT_IDLE, r0
        mov.l   px_FENTRYR, r1
        mov.w   @r1, r2
        extu.w  r2, r2
        tst     r2, r2
        bf      fi_ret
        mov.l   px_FSTATR0, r1
        mov.w   @r1, r2                         ; FSTATR0:FSTATR1 in one word access
        extu.w  r2, r2
        mov.l   fi_MASK, r3
        and     r3, r2
        mov.l   fi_WANT, r3
        cmp/eq  r3, r2
        bf      fi_ret
        mov.l   px_FASTAT, r1
        mov.b   @r1, r2
        extu.b  r2, r2
        tst     r2, r2
        bf      fi_ret
        mov.l   fi_ROMMAT, r1
        mov.w   @r1, r2
        mov     #1, r3
        tst     r3, r2
        bf      fi_ret
        mov     #0, r0
fi_ret:
        rts
        nop
        .align  4
fi_E_NOT_IDLE:  .long   E_FCU_NOT_IDLE
fi_MASK:        .long   0x0000FB83
fi_WANT:        .long   0x00008000
fi_ROMMAT:      .long   0xFFFFA820
        .endif

; ---------------------------------------------------------------------------------------------- FCU core
; Enter ROM P/E mode and notify f(PBA). r12 = ROM P/E address (RA) to send the command cycles to.
; Manual: FENTRYR write + read + 5 nops (24.3.8), notification E9 03 0F0F 0F0F 0F0F D0 (Table 24.13, Fig 24.18).
pe_enter_notify:
        sts.l   pr, @-r15
        mov.l   px_FENTRYR, r1
        mov.l   px_AA00, r0
        add     #1, r0                          ; AA01
        mov.w   r0, @r1
        mov.w   @r1, r0                         ; dummy read
        nop
        nop
        nop
        nop
        nop
        mov.w   @r1, r0
        extu.w  r0, r0
        cmp/eq  #1, r0
        bt      pn_entered
        mov.l   pn_E_FENTRY_SET, r0
        bra     pn_ret
        nop
pn_entered:
        .if DIAG == 7
        mov.l   pn_PROBE_PE, r1                 ; diag stage 7: no notification for the init probe (erase/write
        cmp/eq  r1, r12                         ;   are refused by the empty policy before they get here)
        bt      pn_ok
        .endif
        mov.l   pn_PBAN, r1
        mov     #PBAN_MHZ, r0
        mov.w   r0, @r1
        mov     #-23, r0                        ; 0xE9
        mov.b   r0, @r12
        mov     #3, r0
        mov.b   r0, @r12
        mov     #15, r0
        shll8   r0
        or      #15, r0                         ; 0x0F0F
        mov.w   r0, @r12
        mov.w   r0, @r12
        mov.w   r0, @r12
        mov     #-48, r0                        ; 0xD0
        mov.b   r0, @r12
        mov.l   px_NOTIFY_TMO, r4
        mov.l   px_NOTIFY_CAP, r5
        bsr     wait_frdy
        nop
        tst     r0, r0
        bt      pn_ready
        mov.l   pn_E_NOTIFY_TMO, r0
        bra     pn_ret
        nop
pn_ready:
        bsr     fw_note                         ; G7: FSTATR1 errors before any P/E command (latched)
        nop
        mov     r0, r2
        mov.l   px_FSTATR0, r1
        mov.b   @r1, r0
        and     #0x70, r0                       ; ILGLERR | ERSERR | PRGERR
        or      r2, r0                          ; | FCUERR | FRDTCT | FRCRCT
        tst     r0, r0
        bt      pn_ok
        mov.l   pn_E_NOTIFY_ERR, r1
        or      r1, r0
        bra     pn_ret
        nop
pn_ok:
        mov     #0, r0
pn_ret:
        lds.l   @r15+, pr
        rts
        nop
        .align  4
pn_E_FENTRY_SET: .long  E_FENTRY_SET
pn_PBAN:        .long   0xFFFFA938
pn_E_NOTIFY_TMO: .long  E_NOTIFY_TMO
pn_E_NOTIFY_ERR: .long  E_NOTIFY_ERR
        .if DIAG == 7
pn_PROBE_PE:    .long   0x00010000 + PE_OFFSET
        .endif

        .if DIAG == 0
; After FRDY: r0 = 0 if no ILGLERR/ERSERR/PRGERR, else E_CMD | (FPESTAT & 0x3F) << 8 | FSTATR0. (FSTATR1 is
; checked by fw_note at the end of the call, before any later FRESET.)
cmd_status:
        mov.l   px_FSTATR0, r1
        mov.b   @r1, r0
        extu.b  r0, r0
        tst     #0x70, r0
        bt      cd_ok
        mov     r0, r2
        mov.l   cd_FPESTAT, r1
        mov.w   @r1, r0
        and     #0x3F, r0
        shll8   r0
        or      r2, r0
        mov.l   cd_E_CMD, r1
        or      r1, r0
        rts
        nop
cd_ok:
        mov     #0, r0
        rts
        nop
        .align  4
cd_FPESTAT:     .long   0xFFFFA91C
cd_E_CMD:       .long   E_CMD
        .endif

; FSTATR1 FCUERR | FRDTCT | FRCRCT (manual p.922, 956: FCU firmware must be re-copied). Any set bit is latched in
; fw_sticky, which makes every later call of this driver session return E_FCU_FW. r0 = fw_sticky (0 = none).
; Called at entry and exit of every call, after a notification, and before every FRESET (which clears FSTATR1).
; Clobbers r0, r1.
fw_note:
        mov.l   px_FSTATR0, r1
        mov.b   @(1,r1), r0                     ; FSTATR1
        and     #0x83, r0
        mov.l   px_STICKY, r1
        tst     r0, r0
        bt      fn_ret
        mov.l   r0, @r1
fn_ret:
        mov.l   @r1, r0                         ; r0 = latch (0 = no FCU firmware error in this session)
        rts
        nop

; AA00 to FENTRYR, dummy read, five nops (24.3.8, Fig 24.13 note). r0 = FENTRYR read back (0 = read mode).
; Uses px_ literals (forward). Clobbers r0, r1.
pe_aa00:
        mov.l   px_FENTRYR, r1
        mov.l   px_AA00, r0
        mov.w   r0, @r1
        mov.w   @r1, r0                         ; dummy read
        nop
        nop
        nop
        nop
        nop
        mov.w   @r1, r0
        extu.w  r0, r0
        rts
        nop

; Leave P/E mode from any state an operation can end in: FRDY=1 -> pe_exit; FRDY=0 -> fcu_reset.
; r12 = RA. r0 = 0 only if read mode was reached cleanly without a reset.
pe_leave:
        sts.l   pr, @-r15
        mov.l   px_FSTATR0, r1
        mov.b   @r1, r0
        tst     #0x80, r0
        bt      pl_busy
        bsr     pe_exit
        nop
        bra     pl_ret
        nop
pl_busy:
        bsr     fcu_reset                       ; FRDY=0: reset, re-notify, back to read mode
        nop
        tst     r0, r0
        bf      pl_ret                          ; keep the more specific error
        mov.l   px_E_EXIT_RESET, r0
pl_ret:
        lds.l   @r15+, pr
        rts
        nop

; FCU reset followed by re-notification (review L1). FRESET clears FENTRYR and PBAN (Table 24.3 note 1) and the
; boot notifies only at start-up (0x1574), so without this the boot's later data-flash commands in the same power
; cycle ("Writ" erase/program on the next FF00, 0304) would run on an un-notified FCU. Used for every FRESET:
; erase/program FRDY timeout, pe_leave with FRDY=0, and both resets inside pe_exit.
; r12 = RA. r0 = 0: reset, entered, notified PBAN 10, back in read mode. r0 != 0: the notification (or AA00)
; failed; a second plain FRESET then forces read mode (FENTRYR 0, un-notified) and the error is returned; the
; caller reports 0x3004/0x3005 and the flasher demands a power cycle. Bounded: no pe_exit, no recursion.
fcu_reset:
        sts.l   pr, @-r15
        bsr     fcu_freset
        nop
        bsr     pe_enter_notify
        nop
        tst     r0, r0
        bf      fr_fail
        bsr     pe_aa00                         ; FRDY = 1 and no error bits after a clean notification
        nop
        tst     r0, r0
        bt      fr_ret                          ; r0 = 0
        mov.l   px_E_EXIT_FENTRY, r0
fr_fail:
        mov.l   r0, @-r15
        bsr     fcu_freset                      ; leave nothing in P/E mode: FENTRYR -> 0
        nop
        mov.l   @r15+, r0
fr_ret:
        lds.l   @r15+, pr
        rts
        nop

; Leave ROM P/E mode (manual Fig 24.16). r12 = RA. Clears command-lock errors with FASTAT=0x10 + status clear
; (only while FENTRYR == 0x0001), writes AA00, checks FENTRYR == 0 and FASTAT == 0. A reset inside goes through
; fcu_reset (re-notifies); fcu_reset never calls pe_exit.
pe_exit:
        sts.l   pr, @-r15
        mov.l   r8, @-r15
        mov.l   r9, @-r15
        mov     #0, r8                          ; r8 = result
        mov.l   px_FSTATR0, r1
        mov.b   @r1, r0
        extu.b  r0, r0
        tst     #0x80, r0
        bf      px_ready
        bsr     fcu_reset                       ; FRDY stuck: reset + re-notify (FENTRYR -> 0)
        nop
        mov.l   px_E_EXIT_RESET, r8
        bra     px_aa00
        nop
px_ready:
        mov     r0, r9                          ; r9 = FSTATR0
        tst     #0x70, r0
        bt      px_aa00                         ; no error bits
        mov.l   px_FENTRYR, r1
        mov.w   @r1, r0
        extu.w  r0, r0
        cmp/eq  #1, r0
        bt      px_inpe
        mov.l   px_E_EXIT_LOCKED, r8            ; not in ROM P/E mode: a status clear would itself be illegal
        bra     px_aa00
        nop
px_inpe:
        mov     r9, r0
        tst     #0x40, r0                       ; ILGLERR?
        bt      px_clear
        mov.l   px_FASTAT, r1
        mov.b   @r1, r0
        extu.b  r0, r0
        cmp/eq  #16, r0
        bt      px_clear
        mov     #16, r0                         ; FASTAT = 0x10 (clear ROMAE / EEP flags, keep CMDLK)
        mov.b   r0, @r1
px_clear:
        mov     #80, r0                         ; 0x50 status register clear @RA
        mov.b   r0, @r12
        mov.l   px_NOTIFY_TMO, r4
        mov.l   px_NOTIFY_CAP, r5
        bsr     wait_frdy
        nop
        mov.l   px_FSTATR0, r1
        mov.b   @r1, r0
        extu.b  r0, r0
        tst     #0x80, r0
        bf      px_cleared_rdy
        bsr     fcu_reset                       ; FRDY=0 after a status clear: FCU is wedged, reset + re-notify
        nop
        mov.l   px_E_EXIT_RESET, r8
        bra     px_aa00
        nop
px_cleared_rdy:
        tst     #0x70, r0
        bt      px_aa00
        mov.l   px_E_EXIT_LOCKED, r8
px_aa00:
        bsr     pe_aa00
        nop
        tst     r0, r0
        bt      px_fentry_ok
        tst     r8, r8
        bf      px_fentry_ok
        mov.l   px_E_EXIT_FENTRY, r8
px_fentry_ok:
        mov.l   px_FASTAT, r1
        mov.b   @r1, r0
        extu.b  r0, r0
        tst     r0, r0
        bt      px_done
        tst     r8, r8
        bf      px_done
        mov.l   px_E_EXIT_FASTAT, r8
px_done:
        mov     r8, r0
        mov.l   @r15+, r9
        mov.l   @r15+, r8
        lds.l   @r15+, pr
        rts
        nop
        .align  4
px_FSTATR0:     .long   0xFFFFA900
px_E_EXIT_RESET: .long  E_EXIT_RESET
px_FENTRYR:     .long   0xFFFFA902
px_E_EXIT_LOCKED: .long E_EXIT_LOCKED
px_FASTAT:      .long   0xFFFFA810
px_NOTIFY_TMO:  .long   NOTIFY_TMO
px_NOTIFY_CAP:  .long   NOTIFY_CAP
px_AA00:        .long   0x0000AA00
px_E_EXIT_FENTRY: .long E_EXIT_FENTRY
px_E_EXIT_FASTAT: .long E_EXIT_FASTAT
px_STICKY:      .long   fw_sticky

; Plain FCU reset: FRESETR = CC01, hold RESET_HOLD counts, FRESETR = CC00 (24.3.10). Resets FENTRYR and PBAN.
; Only fcu_reset calls this.
fcu_freset:
        sts.l   pr, @-r15
        bsr     fw_note                         ; record FSTATR1 errors before FRESET clears them (G4)
        nop
        mov.l   fr_FRESETR, r1
        mov.l   fr_CC01, r0
        mov.w   r0, @r1
        mov.l   fr_HOLD, r4
        mov.l   fr_CAP, r5
        bsr     wait_cmt
        nop
        mov.l   fr_FRESETR, r1
        mov.l   fr_CC00, r0
        mov.w   r0, @r1
        lds.l   @r15+, pr
        rts
        nop
        .align  4
fr_FRESETR:     .long   0xFFFFA906
fr_CC01:        .long   0x0000CC01
fr_CC00:        .long   0x0000CC00
fr_HOLD:        .long   RESET_HOLD
fr_CAP:         .long   RESET_CAP

; ---------------------------------------------------------------------------------------------- waits
; Poll FSTATR0.FRDY. r4 = timeout in CMT1 counts, r5 = iteration cap. Calls the boot's watchdog callback
; every iteration. r0 = 0 ready, 1 timeout.
wait_frdy:
        sts.l   pr, @-r15
        mov.l   r8, @-r15
        mov.l   r9, @-r15
        mov.l   r10, @-r15
        mov.l   r11, @-r15
        mov     r4, r10                         ; timeout
        mov     r5, r11                         ; iterations left
        mov     #0, r8                          ; elapsed counts
        mov.l   wf_CM1CNT, r1
        mov.w   @r1, r9
        extu.w  r9, r9                          ; last sample
wf_loop:
        mov.l   wf_FSTATR0, r1
        mov.b   @r1, r0
        tst     #0x80, r0
        bf      wf_ready
        bsr     cb_kick
        nop
        mov.l   wf_CM1CNT, r1
        mov.w   @r1, r2
        extu.w  r2, r2
        mov     r2, r3
        sub     r9, r3
        extu.w  r3, r3                          ; delta mod 2^16
        add     r3, r8
        mov     r2, r9
        cmp/hs  r10, r8                         ; T = elapsed >= timeout
        bt      wf_timeout
        dt      r11
        bt      wf_timeout
        bra     wf_loop
        nop
wf_timeout:
        mov.l   wf_FSTATR0, r1                  ; one last look, so a just-finished command is not reset
        mov.b   @r1, r0
        tst     #0x80, r0
        bf      wf_ready
        mov     #1, r0
        bra     wf_ret
        nop
wf_ready:
        mov     #0, r0
wf_ret:
        mov.l   @r15+, r11
        mov.l   @r15+, r10
        mov.l   @r15+, r9
        mov.l   @r15+, r8
        lds.l   @r15+, pr
        rts
        nop
        .align  4
wf_CM1CNT:      .long   0xFFFEC00A
wf_FSTATR0:     .long   0xFFFFA900

; Busy wait r4 CMT1 counts (cap r5 iterations). No callback (used only for the 200 us FCU reset hold).
wait_cmt:
        mov.l   wc_CM1CNT, r1
        mov.w   @r1, r2
        extu.w  r2, r2                          ; last
        mov     #0, r3                          ; elapsed
wc_loop:
        mov.w   @r1, r6
        extu.w  r6, r6
        mov     r6, r7
        sub     r2, r7
        extu.w  r7, r7
        add     r7, r3
        mov     r6, r2
        cmp/hs  r4, r3
        bt      wc_ret
        dt      r5
        bf      wc_loop
wc_ret:
        rts
        nop
        .align  4
wc_CM1CNT:      .long   0xFFFEC00A

; Call the boot's watchdog callback (RAM tick_service 0xFFF80DF0, equality with param+0x14 checked at entry).
cb_kick:
        sts.l   pr, @-r15
        mov.l   kk_CALLBACK, r0
        jsr     @r0
        nop
        lds.l   @r15+, pr
        rts
        nop
        .align  4
kk_CALLBACK:    .long   0xFFF80DF0

        .if DIAG == 0
; ---------------------------------------------------------------------------------------------- memory
; ROM cache flush: RCCR |= RCF (manual 26.3.1), longword access only.
rom_cache_flush:
        mov.l   rf_RCCR, r1
        mov.l   @r1, r0
        or      #8, r0
        mov.l   r0, @r1
        mov.l   @r1, r0                         ; read back
        rts
        nop
        .align  4
rf_RCCR:        .long   0xFFFC1400

; r4 = ROM address (4-aligned), r5 = byte count (multiple of 0x100). r0 = 0 if all 0xFF.
; Read mode only. Calls the watchdog callback every 0x100 bytes.
verify_ff:
        sts.l   pr, @-r15
        mov.l   r8, @-r15
        mov.l   r9, @-r15
        mov.l   r10, @-r15
        mov     r4, r8                          ; pointer
        mov     r5, r9
        shlr8   r9                              ; pages left
vf_page:
        mov     #64, r10                        ; 64 longs per page
vf_long:
        mov.l   @r8+, r0
        cmp/eq  #-1, r0
        bf      vf_bad
        dt      r10
        bf      vf_long
        bsr     cb_kick
        nop
        dt      r9
        bf      vf_page
        mov     #0, r0
        bra     vf_ret
        nop
vf_bad:
        mov     #1, r0
vf_ret:
        mov.l   @r15+, r10
        mov.l   @r15+, r9
        mov.l   @r15+, r8
        lds.l   @r15+, pr
        rts
        nop

        .endif
        .if DIAG == 0 and GUARD == 0
; r4 = ROM page address, r5 = source (RAM). r0 = 0 if the 0x100 bytes are equal. Read mode only.
verify_eq:
        mov     #1, r3
        shll8   r3                              ; 0x100
ve_loop:
        mov.b   @r4+, r0
        mov.b   @r5+, r1
        cmp/eq  r0, r1
        bf      ve_bad
        dt      r3
        bf      ve_loop
        mov     #0, r0
        rts
        nop
ve_bad:
        mov     #1, r0
        rts
        nop

; r5 = source (RAM). r0 = 0 if all 0x100 bytes are 0xFF, else 1.
src_all_ff:
        mov     #1, r3
        shll8   r3                              ; 0x100
sf_loop:
        mov.b   @r5+, r0
        cmp/eq  #-1, r0
        bf      sf_no
        dt      r3
        bf      sf_loop
        mov     #0, r0
        rts
        nop
sf_no:
        mov     #1, r0
        rts
        nop
        .endif

        .if PIM
; ---------------------------------------------------------------------------------------------- product MAT
; PIM variants only (manual 25.8, p.1003, 1020): EEPMAT = B301 maps the product information MAT at 0x80100000
; (device name, 8 ASCII bytes), B300 maps the data MAT back. Read mode only: called right after chk_fcu_idle
; proved FENTRYR == 0, and no data-flash command runs during 31 01 03 01. r0 = 0 if the name is "R5F72A0<PIM>".
chk_pim:
        mov.l   pm_EEPMAT, r1
        mov.l   pm_B301, r0
        mov.w   r0, @r1
        mov.w   @r1, r0                         ; dummy read: the select has taken effect
        mov.l   pm_NAME, r2
        mov.l   @r2, r4                         ; "R5F7"
        mov.l   @(4,r2), r5                     ; "2A07" / "2A08"
        mov.l   pm_B300, r0
        mov.w   r0, @r1                         ; data MAT back before anything else
        mov.w   @r1, r0
        mov.l   pm_E_PIM, r0
        mov.l   pm_W0, r6
        cmp/eq  r4, r6
        bf      pm_ret
        mov.l   pm_W1, r6
        cmp/eq  r5, r6
        bf      pm_ret
        mov     #0, r0
pm_ret:
        rts
        nop
        .align  4
pm_EEPMAT:      .long   0xFFFFAB00
pm_B301:        .long   0x0000B301
pm_B300:        .long   0x0000B300
pm_NAME:        .long   0x80100000
pm_E_PIM:       .long   E_PIM
pm_W0:          .long   0x52354637              ; "R5F7"
pm_W1:          .long   0x32413030 + PIM        ; "2A07" / "2A08"
        .endif

; ---------------------------------------------------------------------------------------------- exceptions
; Manual review G2 (manual p.917, 979): the boot leaves VBR = 0, so an NMI or CPU exception during P/E would fetch
; its vector from ROM, which is unreadable while FENTRYR != 0. Every driver call points VBR 16 bytes below vec_tab
; (common) and restores it in c_done. Vectors 4..16 (general/slot illegal instruction, CPU/DMAC address error, NMI,
; UBC, FPU, H-UDI, register bank over/underflow) land in exc_entry; IRQs stay masked (SR.I = 15). The
; handler never returns: it lets a running command finish (FRDY with the watchdog callback, erase timeout), FRESETs
; on timeout, leaves P/E with AA00 and then stops kicking, so the watchdog resets the MCU with the FCU in read mode
; and no command running. Unit state afterwards: as after any power loss at that point ("Writ" set by the boot).
exc_entry:
        mov.l   eh_TMO, r4
        mov.l   eh_CAP, r5
        bsr     wait_frdy
        nop
        tst     r0, r0
        bt      eh_ready
        bsr     fcu_freset                      ; command never finished: stop it (records FSTATR1 first)
        nop
eh_ready:
        bsr     pe_aa00                         ; read mode (harmless if already there)
        nop
eh_spin:
        bra     eh_spin                         ; no watchdog kick from here on: reset outside P/E
        nop
        .align  4
vec_tab:
        .long   exc_entry                       ; 4  general illegal instruction
fw_sticky:
        .long   0                               ; 5  (reserved vector, never fetched): FSTATR1 error latch, see fw_note
        .long   exc_entry                       ; 6  slot illegal instruction
eh_TMO:         .long   ERASE_TMO               ; 7  (reserved vector): literal for exc_entry
eh_CAP:         .long   ERASE_CAP               ; 8  (reserved vector): literal for exc_entry
        .long   exc_entry                       ; 9  CPU address error
        .long   exc_entry                       ; 10 DMAC address error
        .long   exc_entry                       ; 11 NMI
        .long   exc_entry                       ; 12 user break
        .long   exc_entry                       ; 13 FPU
        .long   exc_entry                       ; 14 H-UDI
        .long   exc_entry                       ; 15 register bank overflow
        .long   exc_entry                       ; 16 register bank underflow
                                                ; 17/18 (DIVS/DIVU only) not covered: neither this driver nor the
                                                ;   boot callback code (0x4A58-0x4BDB, 0x22EE-0x2359) has a divide

blob_end:
