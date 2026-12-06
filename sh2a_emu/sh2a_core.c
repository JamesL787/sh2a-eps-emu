/*
 * sh2a_core.c — strict SH-2A integer CPU core for firmware-in-the-loop emulation
 * of the Honda Clarity EPS (Renesas SH72A0).
 *
 * Target: Renesas SH72A0 group, R5F72A07FM on the Clarity EPS (not in the manual product list; R5F72A08 = RDX TJB). Semantics: the combined "SH72A2 Group, SH72A0 Group"
 * Hardware Manual R01UH0164EJ0100 (lab/shared/sh72a0-hw-manual.pdf), Section 2 (CPU is common to both groups)
 * (instruction tables; extracted to isa_table_from_manual.txt) and Section 6 (exceptions).
 * Big-endian. No FPU (the TRW-A020 image contains no floating point; FPU opcodes trap).
 *
 * STRICT by default: anything not modeled or not verified stops execution with a
 * status code and message, instead of guessing:
 *   - access to an address no region/callback claims
 *   - write to ROM
 *   - FPU opcode, undefined opcode, slot-illegal instruction (unless exceptions enabled)
 *   - PC-relative load in a delay slot (never occurs in the app; semantics unverified)
 *   - (MAC.L/MAC.W with S=1: hardware-verified via the firmware boot self-test sum; default macsat=3:
 *      MAC.L saturates at 48 bits, MAC.W saturates MACL at 32 bits and sets MACH=1 on overflow)
 *   - LDBANK/STBANK (never executed by the boot; semantics not modeled)
 *   - register bank overflow with BNR.BOVE=1 (bank overflow exception, vector 15: not modeled)
 * M2 (2026-11-16): interrupt acceptance + register banks (manual §6.6.3, §8.4.11, §8.6), RESBANK,
 *   SLEEP = CPU sleep mode (§5.5.1.1): the core idles until an acceptable interrupt or the host cycle limit.
 * Build: cc -O2 -ffp-contract=off -shared -fPIC -o libsh2a.dylib sh2a_core.c   (includes periph_core.c)
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#define MAXREG 8
typedef uint32_t u32; typedef int32_t s32; typedef uint64_t u64; typedef int64_t s64;

enum { ST_OK = 0, ST_STOP_PC = 1, ST_MAXSTEPS = 2, ST_UNMAPPED = 3, ST_ROMWRITE = 4,
       ST_ILLEGAL = 5, ST_SLOTILLEGAL = 6, ST_UNVERIFIED = 7, ST_DIVEXC = 8, ST_SLEEP = 9,
       ST_HOSTSTOP = 10, ST_TRAP = 11, ST_ALIGN = 12, ST_CYCLES = 13, ST_IRQ = 14, ST_SLEEPIDLE = 15, ST_BLOCKED = 16 };

/* SR bits */
#define SR_T  0x0001u
#define SR_S  0x0002u
#define SR_Q  0x0100u
#define SR_M  0x0200u
#define SR_CS 0x2000u
#define SR_BO 0x4000u
#define SR_MASK 0x000063F3u

typedef u32 (*periph_cb_t)(void *user, u32 addr, int size, int is_write, u32 value, int *ok);

typedef struct { u32 base, size; uint8_t *mem; int readonly; } region_t;

typedef struct {
    /* architectural state (layout mirrored in sh2a.py) */
    u32 r[16];
    u32 pc, sr, gbr, vbr, tbr, mach, macl, pr;
    u64 cycles, steps;
    u32 status, fault_addr, fault_pc, last_op;
    /* config */
    u32 strict, exceptions;      /* exceptions: 1 = take illegal/div/trap exception entry instead of stopping */
    u32 flat;                    /* 1 = unclaimed addresses are zero-filled sparse RAM (V0 lockstep mode) */
    char msg[160];
    /* memory */
    region_t reg[MAXREG]; int nreg;
    periph_cb_t cb; void *cb_user;
    /* flat sparse memory for V0 (4 KiB pages) */
    uint8_t **pages; /* 1M entries */
    /* breakpoints / stop */
    u32 stop_pc[64]; int nstop;
    /* write log for differential tests */
    u32 *wlog; int wlog_n, wlog_cap; /* triples addr,size,value */
    int macsat; /* -1 = strict stop on S=1; else bit0 MAC.L 48-bit sat, bits1-2 MAC.W mode 0 keep MACH,1 MACH=1 on ovf,2 MACH=sext */
    /* ---- M2: interrupts and register banks ---- */
    u32 irq_level, irq_vec;   /* request presented by the host INTC model (§8.4.11 step 2); level 0 = none */
    u32 irq_stop;             /* 1 = sh2a_run returns ST_IRQ right after each acceptance (host clears edge IR, §8.3.9) */
    u32 sleeping, sleep_new;  /* CPU sleep mode (§5.5.1.1); sleep_new: SLEEP just executed -> report to host once */
    u64 cycle_limit;          /* 0 = none; sh2a_run returns ST_CYCLES once cycles >= cycle_limit */
    u32 bank_be, bank_bcr, bank_bove, bn;   /* BNR.BE[1:0], BCR, BNR.BOVE, BNR.BN (§8.3.6, §8.3.7) */
    u32 bank[15][20];         /* R0..R14, GBR, MACH, MACL, PR, IVN (§8.6.1) */
    u32 irq_count, last_irq_vec, last_irq_level;
    /* read watch (debug): data reads of [rw_lo, rw_hi) logged as (pc, addr) pairs */
    u32 rw_lo, rw_hi, rw_n, rw_cap; u32 *rw_log;
    /* write watch (debug, M4): data writes of [ww_lo, ww_hi) logged as (pc, addr, size, value) quadruples */
    u32 ww_lo, ww_hi, ww_n, ww_cap; u32 *ww_log;
    /* M4 fast-read cache: values the host published for polled peripheral registers, so a busy-wait read does not
       cross into Python. Valid only until the next peripheral callback that misses the cache, the next return to the
       host (sh2a_run exit), or the entry's expiry (f(SYS) tick). kind 1 = constant, kind 2 = linear up-counter
       v = (cnt0 + (now_sys - t0 + frac) / tl) % P (the host's MTU normal-mode counter law, closed form).
       now_sys = clk_base_sys + (cycles - clk_base_cyc) * clk_div (the host's cycles -> f(SYS) mapping). */
    struct { u32 addr, size, kind; u64 expiry, cnt0, t0, frac, tl, per; } fast[16]; int nfast;
    u64 clk_base_sys, clk_base_cyc, clk_div;
    u64 fast_hits;
    uint8_t *pgmem[65536]; uint8_t pgro[65536];   /* SPEED: 64 KiB page -> region memory, set only for pages lying entirely
                                                     inside one region that no earlier region touches (same result as
                                                     find_region, which returns the first matching region) */
    void *pm;                    /* SPEED: C peripheral machine (periph_core.c); NULL = all peripheral accesses go to the host callback */
    /* MODESW (P1 proof, 2026-11-16): instructions whose PC lies in one of these ranges cost 0 cycles. Used only to put two
       images that differ by hooks/caves on identical timing; default empty (nfree = 0) = unchanged behaviour. */
    u32 free_lo[16], free_hi[16]; int nfree;   /* 8 -> 16 (11-21): the 0x0B equivalence needs a 10th span; <= 8 spans unchanged */
    u32 fc_ret; int fc_on;
    int romw_ignore; u64 romw_n; u32 romw_last;   /* TJB bench: CPU writes to the ROM read space have no effect (counted) */
    uint8_t *cov; u32 cov_n;      /* MODESW coverage: one byte per halfword address < cov_n*2 (NULL = off) */       /* MODESW: a routine called from a free range with return address fc_ret also costs 0 cycles */
    /* STRESS (2026-11-18, default off = unchanged): extra CPU cycles to emulate unmodelled wait states / slower silicon.
       slow_num: every instruction costs cyc * (1 + slow_num/1024) (fractional remainder carried in slow_acc);
       burn: instructions whose PC is in [burn_lo, burn_hi) cost burn_cyc extra cycles each (load-test one code range). */
    u32 slow_num, slow_acc, burn_lo, burn_hi, burn_cyc;
    u32 sp_track, sp_min, sp_min_pc;   /* STRESS: lowest R15 seen after each instruction (and its PC); off by default */
    /* TRACE (2026-11-18, off by default): one record per executed instruction for the offline pipeline model:
       pc, opcode (32-bit ops: hi word | lo word), first data address, data-access count, first access kind/size, IMASK, cycles.
       pc = 0xFFFFFFFF marks an interrupt acceptance (vector in a1). */
    struct trec { u32 pc, op, a1; uint8_t nacc, kind, imask, cyc; } *tr; u32 tr_n, tr_cap; int tr_on; u32 tr_cur_pc, tr_cur_pc2;
    /* FLASH (2026-12-05, default off = unchanged): CPU accesses (fetch, data read, data write) to [blk_lo, blk_hi) fault
       with ST_BLOCKED. Set by the FCU model while FENTRY0=1 (ROM P/E mode: the ROM read space is not readable, SH72A0
       manual R01UH0164EJ0100 Table 24.16 'ROM access error'). The 64 KiB fast-path pages of the range are unmapped
       while armed so every access takes rd_slow/wr_slow. */
    u32 blk_lo, blk_hi; int blk_on; char blk_why[64];
} cpu_t;
static int pm_access(cpu_t *c, u32 a, int n, int w, u32 v, u32 *out);
void pm_free(cpu_t *c);

/* ------------------------------------------------------------------ memory */
static uint8_t *flatp(cpu_t *c, u32 a, int alloc) {
    u32 p = a >> 12;
    if (!c->pages) { if (!alloc) return NULL; c->pages = calloc(1u << 20, sizeof(uint8_t *)); }
    if (!c->pages[p]) { if (!alloc) return NULL; c->pages[p] = calloc(4096, 1); }
    return c->pages[p] + (a & 0xFFF);
}

static int find_region(cpu_t *c, u32 a, int n) {
    for (int i = 0; i < c->nreg; i++) {
        region_t *r = &c->reg[i];
        if (a >= r->base && (u64)a + n <= (u64)r->base + r->size) return i;
    }
    return -1;
}

static void fault(cpu_t *c, u32 st, u32 addr, const char *why) {
    if (c->status) return;
    c->status = st; c->fault_addr = addr; c->fault_pc = c->pc;
    snprintf(c->msg, sizeof c->msg, "%s addr=%08x pc=%08x op=%04x", why, addr, c->pc, c->last_op);
}

static u32 rd_slow(cpu_t *c, u32 a, int n) {
    if (n > 1 && (a & (n - 1))) { fault(c, ST_ALIGN, a, "misaligned read"); return 0; }
    if (c->blk_on && a < c->blk_hi && a + (u32)n > c->blk_lo) { fault(c, ST_BLOCKED, a, c->blk_why); return 0; }
    if (a < c->rw_hi && a >= c->rw_lo && c->rw_n + 2 <= c->rw_cap && a != c->pc && a != c->pc + 2) { c->rw_log[c->rw_n++] = c->pc; c->rw_log[c->rw_n++] = a; }
    { uint8_t *pg = c->pgmem[a >> 16];
      if (pg) { const uint8_t *p = pg + (a & 0xFFFF);
                return n == 2 ? ((u32)p[0] << 8) | p[1] : n == 4 ? ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | p[3] : p[0]; } }
    int i = find_region(c, a, n);
    if (i >= 0) {
        uint8_t *p = c->reg[i].mem + (a - c->reg[i].base); u32 v = 0;
        for (int k = 0; k < n; k++) v = (v << 8) | p[k];
        return v;
    }
    if (c->nfast) {
        u64 now = c->clk_base_sys + (c->cycles - c->clk_base_cyc) * c->clk_div;
        for (int k = 0; k < c->nfast; k++) {
            if (c->fast[k].addr != a || c->fast[k].size != (u32)n) continue;
            if (c->fast[k].expiry && now >= c->fast[k].expiry) break;
            c->fast_hits++;
            if (c->fast[k].kind == 1) return (u32)c->fast[k].cnt0;
            u64 kk = (now > c->fast[k].t0) ? (now - c->fast[k].t0 + c->fast[k].frac) / c->fast[k].tl : 0;
            return (u32)((c->fast[k].cnt0 + kk) % c->fast[k].per);
        }
        c->nfast = 0;
    }
    if (c->pm) { u32 v; if (pm_access(c, a, n, 0, 0, &v)) return v; }
    if (c->cb) { int ok = 0; u32 v = c->cb(c->cb_user, a, n, 0, 0, &ok); if (ok) return v; if (c->status) return 0; }
    if (c->flat) { u32 v = 0; for (int k = 0; k < n; k++) { uint8_t *p = flatp(c, a + k, 0); v = (v << 8) | (p ? *p : 0); } return v; }
    fault(c, ST_UNMAPPED, a, "unmapped read"); return 0;
}

static void wr_slow(cpu_t *c, u32 a, int n, u32 v) {
    if (n > 1 && (a & (n - 1))) { fault(c, ST_ALIGN, a, "misaligned write"); return; }
    if (c->blk_on && a < c->blk_hi && a + (u32)n > c->blk_lo) { fault(c, ST_BLOCKED, a, c->blk_why); return; }
    if (n < 4) v &= (1u << (8 * n)) - 1;
    if (c->wlog && c->wlog_n + 3 <= c->wlog_cap) { c->wlog[c->wlog_n++] = a; c->wlog[c->wlog_n++] = n; c->wlog[c->wlog_n++] = v; }
    if (a < c->ww_hi && a + n > c->ww_lo && c->ww_n + 4 <= c->ww_cap) { c->ww_log[c->ww_n++] = c->pc; c->ww_log[c->ww_n++] = a; c->ww_log[c->ww_n++] = n; c->ww_log[c->ww_n++] = v; }
    { uint8_t *pg = c->pgmem[a >> 16];
      if (pg) { if (c->pgro[a >> 16]) { if (c->romw_ignore) { c->romw_n++; c->romw_last = a; return; } fault(c, ST_ROMWRITE, a, "write to ROM"); return; }
                uint8_t *p = pg + (a & 0xFFFF); for (int k = n - 1; k >= 0; k--) { p[k] = v & 0xFF; v >>= 8; } return; } }
    int i = find_region(c, a, n);
    if (i >= 0) {
        if (c->reg[i].readonly) { if (c->romw_ignore) { c->romw_n++; c->romw_last = a; return; } fault(c, ST_ROMWRITE, a, "write to ROM"); return; }
        uint8_t *p = c->reg[i].mem + (a - c->reg[i].base);
        for (int k = n - 1; k >= 0; k--) { p[k] = v & 0xFF; v >>= 8; }
        return;
    }
    c->nfast = 0;
    if (c->pm) { u32 dummy; if (pm_access(c, a, n, 1, v, &dummy)) return; }
    if (c->cb) { int ok = 0; c->cb(c->cb_user, a, n, 1, v, &ok); if (ok || c->status) return; }
    if (c->flat) { for (int k = n - 1; k >= 0; k--) { *flatp(c, a + k, 1) = v & 0xFF; v >>= 8; } return; }
    fault(c, ST_UNMAPPED, a, "unmapped write");
}


/* SPEED: always-inline fast path for aligned RAM/ROM accesses when no debug read/write log or watch is armed; anything
   else takes the original path above (identical semantics: same region, same byte order, ROM write -> rd_slow/wr_slow). */
static inline void tr_note(cpu_t *c, u32 a, int n, int w) {
    if (c->tr_n >= c->tr_cap) return;
    if (a == c->tr_cur_pc || a == c->tr_cur_pc2) return;          /* instruction fetch, not data */
    struct trec *t = &c->tr[c->tr_n];
    if (t->nacc == 0) { t->a1 = a; t->kind = (uint8_t)((w ? 0x80 : 0) | n); }
    if (t->nacc < 255) t->nacc++;
}
static inline __attribute__((always_inline)) u32 rd(cpu_t *c, u32 a, int n) {
    if (__builtin_expect(c->tr_on, 0)) tr_note(c, a, n, 0);
    if (!(a & (u32)(n - 1)) && !c->rw_cap) {
        const uint8_t *pg = c->pgmem[a >> 16];
        if (pg) { const uint8_t *p = pg + (a & 0xFFFF);
                  return n == 2 ? ((u32)p[0] << 8) | p[1] : n == 4 ? ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | p[3] : p[0]; }
    }
    return rd_slow(c, a, n);
}
static inline __attribute__((always_inline)) void wr(cpu_t *c, u32 a, int n, u32 v) {
    if (__builtin_expect(c->tr_on, 0)) tr_note(c, a, n, 1);
    if (!(a & (u32)(n - 1)) && !c->wlog && !c->ww_cap && !c->pgro[a >> 16]) {
        uint8_t *pg = c->pgmem[a >> 16];
        if (pg) { uint8_t *p = pg + (a & 0xFFFF);
                  if (n == 1) p[0] = v; else if (n == 2) { p[0] = v >> 8; p[1] = v; } else { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }
                  return; }
    }
    wr_slow(c, a, n, v);
}

static inline u32 sx8(u32 v) { return (u32)(s32)(int8_t)v; }
static inline u32 sx16(u32 v) { return (u32)(s32)(int16_t)v; }
static inline u32 sx12(u32 v) { v &= 0xFFF; return (v & 0x800) ? v | 0xFFFFF000u : v; }
static inline u32 sx20(u32 v) { v &= 0xFFFFF; return (v & 0x80000) ? v | 0xFFF00000u : v; }
#define T (c->sr & SR_T)
static inline void setT(cpu_t *c, int t) { if (t) c->sr |= SR_T; else c->sr &= ~SR_T; }
#define R c->r

/* ------------------------------------------------------------------ exceptions */
static void take_exception(cpu_t *c, u32 vec, u32 saved_pc, const char *why, u32 st) {
    if (!c->exceptions) { fault(c, st, saved_pc, why); return; }
    u32 handler = rd(c, c->vbr + vec * 4, 4);
    R[15] -= 4; wr(c, R[15], 4, c->sr);
    R[15] -= 4; wr(c, R[15], 4, saved_pc);
    c->pc = handler;
}

/* ------------------------------------------------------------------ interrupts / register banks (M2) */
/* Is use of a register bank enabled for an interrupt of this level?  BNR.BE: 00 disabled, 01 all (except NMI/UBC),
   11 per-level via BCR.E<level> (§8.3.6, §8.3.7). BE=10 "do not set" -> strict stop. */
static int bank_enabled(cpu_t *c, u32 level) {
    if (level >= 16) return 0;                        /* NMI / voltage monitor: never banked (§6.6.3) */
    switch (c->bank_be & 3) {
    case 0: return 0;
    case 1: return 1;
    case 3: return (c->bank_bcr >> level) & 1;
    default: fault(c, ST_UNVERIFIED, c->pc, "BNR.BE=10 (manual: do not set)"); return 0;
    }
}
/* Interrupt exception handling, §6.6.3 / §8.4.11 (5)-(8) and §8.6.2-8.6.3. Called between instructions. */
static void accept_irq(cpu_t *c) {
    u32 level = c->irq_level, vec = c->irq_vec, oldsr = c->sr;
    u32 handler = rd(c, c->vbr + vec * 4, 4);           /* (5) fetch start address from VBR + 4*vec */
    R[15] -= 4; wr(c, R[15], 4, oldsr);                 /* (6) save SR */
    R[15] -= 4; wr(c, R[15], 4, c->pc);                 /* (7) save PC (next instruction / after SLEEP) */
    int cyc = 8;                                         /* Table 8.17: 5 Icyc + m1 + m2 (m1,m2 taken as 1+2) */
    if (bank_enabled(c, level)) {
        if (c->bn < 15) {                                /* §8.6.2(1): save to bank BN, BN += 1 */
            u32 *b = c->bank[c->bn];
            for (int i = 0; i < 15; i++) b[i] = R[i];
            b[15] = c->gbr; b[16] = c->mach; b[17] = c->macl; b[18] = c->pr; b[19] = vec;
            c->bn++;
        } else if (c->bank_bove) {                       /* §8.6.4(1): bank overflow exception (vector 15) */
            fault(c, ST_UNVERIFIED, c->pc, "register bank overflow with BOVE=1 (not modeled)"); return;
        } else {                                         /* §8.6.3(1): save to stack MACL, MACH, GBR, PR, R14..R0; SR.BO=1 */
            R[15] -= 4; wr(c, R[15], 4, c->macl); R[15] -= 4; wr(c, R[15], 4, c->mach);
            R[15] -= 4; wr(c, R[15], 4, c->gbr);  R[15] -= 4; wr(c, R[15], 4, c->pr);
            for (int i = 14; i >= 0; i--) { R[15] -= 4; wr(c, R[15], 4, R[i]); }
            c->sr |= SR_BO; cyc += 19;                   /* BN stays 15 (§8.6.3(1)(d)) */
        }
    }
    if (c->tr_on && c->tr_n < c->tr_cap) { struct trec *t = &c->tr[c->tr_n++]; memset(t, 0, sizeof *t); t->pc = 0xFFFFFFFFu; t->a1 = vec; t->cyc = (uint8_t)cyc; }
    u32 imask = level >= 16 ? 15 : level;               /* level-16 sources set IMASK to 15 (§6.6.3) */
    c->sr = (c->sr & ~0xF0u) | (imask << 4);
    c->pc = handler;                                    /* (8) not a delayed branch */
    c->sleeping = 0; c->cycles += cyc;
    c->irq_count++; c->last_irq_vec = vec; c->last_irq_level = level;
}
static int irq_acceptable(cpu_t *c) {
    return c->irq_level && (c->irq_level >= 16 || c->irq_level > ((c->sr >> 4) & 0xF));
}
/* RESBANK. BO=1: restore R0..R14, PR, GBR, MACH, MACL from the stack (§8.6.3(2)), BN stays 15.
   BO=0: BN==0 -> bank underflow exception, vector 16, saved PC = RESBANK address (§8.6.4(2), §8.6.5);
   else BN -= 1 and restore bank BN (§8.6.2(2)). Cycles: 9 (19 from the stack), ISA table. */
static void take_exception(cpu_t *c, u32 vec, u32 saved_pc, const char *why, u32 st);
static int resbank(cpu_t *c, u32 pc, int *br) {
    if (c->sr & SR_BO) {
        for (int i = 0; i <= 14; i++) { R[i] = rd(c, R[15], 4); R[15] += 4; }
        c->pr = rd(c, R[15], 4); R[15] += 4; c->gbr = rd(c, R[15], 4); R[15] += 4;
        c->mach = rd(c, R[15], 4); R[15] += 4; c->macl = rd(c, R[15], 4); R[15] += 4;
        return 19;
    }
    if (c->bn == 0) { take_exception(c, 16, pc, "register bank underflow", ST_UNVERIFIED); *br = -1; return 9; }
    c->bn--;
    u32 *b = c->bank[c->bn];
    for (int i = 0; i < 15; i++) R[i] = b[i];
    c->gbr = b[15]; c->mach = b[16]; c->macl = b[17]; c->pr = b[18];
    return 9;
}

/* ------------------------------------------------------------------ helpers */
static int is32(u32 op) {
    u32 t = op >> 12, lo = op & 0xF;
    if (t == 0 && (lo == 0 || lo == 1)) return 1;           /* MOVI20, MOVI20S */
    if (t == 3 && (lo == 1 || lo == 9)) return 1;           /* disp12 moves, bit ops .B */
    return 0;
}

/* Is this a PC-rewriting instruction? (illegal in a delay slot) */
static int rewrites_pc(u32 op) {
    u32 t = op >> 12, lo = op & 0xF, mid = (op >> 4) & 0xF, low8 = op & 0xFF;
    if (t == 0xA || t == 0xB) return 1;                                  /* BRA BSR */
    if (t == 8) { u32 s = (op >> 8) & 0xF; if (s == 9 || s == 0xB || s == 0xD || s == 0xF || s == 3) return 1; } /* BT BF BT/S BF/S JSR/N@@ */
    if (t == 0) {
        if (op == 0x000B || op == 0x002B || op == 0x006B) return 1;      /* RTS RTE RTS/N */
        if (lo == 3 && (mid == 0 || mid == 2)) return 1;                 /* BSRF BRAF */
        if (low8 == 0x7B) return 1;                                      /* RTV/N */
    }
    if (t == 4 && (low8 == 0x0B || low8 == 0x2B || low8 == 0x4B)) return 1; /* JSR JMP JSR/N */
    if (t == 0xC && ((op >> 8) & 0xF) == 3) return 1;                    /* TRAPA */
    return 0;
}
static int slot_illegal_raw(u32 op) {
    if (rewrites_pc(op) || is32(op)) return 1;
    if (op == 0x005B) return 1;                                          /* RESBANK */
    if ((op & 0xF0FF) == 0x4094 || (op & 0xF0FF) == 0x4084) return 1;    /* DIVS DIVU */
    return 0;
}
/* SPEED: slot_illegal_raw tabulated once for all 65536 opcodes (pure function of the opcode) */
static uint8_t slot_ill_tab[65536]; static int slot_ill_init;
static inline int slot_illegal(u32 op) {
    if (!slot_ill_init) { for (u32 o = 0; o < 65536; o++) slot_ill_tab[o] = (uint8_t)slot_illegal_raw(o); slot_ill_init = 1; }
    return slot_ill_tab[op & 0xFFFF];
}

/* DIV1 per SH programming-manual pseudocode */
static void div1(cpu_t *c, int n, int m) {
    u32 old_q = (c->sr & SR_Q) ? 1 : 0, M = (c->sr & SR_M) ? 1 : 0, Q, tmp0, tmp1, tmp2 = R[m];
    Q = (R[n] >> 31) & 1;
    R[n] = (R[n] << 1) | T;
    if (old_q == 0) {
        if (M == 0) { tmp0 = R[n]; R[n] -= tmp2; tmp1 = R[n] > tmp0; Q = Q == 0 ? tmp1 : (tmp1 == 0); }
        else        { tmp0 = R[n]; R[n] += tmp2; tmp1 = R[n] < tmp0; Q = Q == 0 ? (tmp1 == 0) : tmp1; }
    } else {
        if (M == 0) { tmp0 = R[n]; R[n] += tmp2; tmp1 = R[n] < tmp0; Q = Q == 0 ? tmp1 : (tmp1 == 0); }
        else        { tmp0 = R[n]; R[n] -= tmp2; tmp1 = R[n] > tmp0; Q = Q == 0 ? (tmp1 == 0) : tmp1; }
    }
    if (Q) c->sr |= SR_Q; else c->sr &= ~SR_Q;
    setT(c, Q == M);
}

/* Execute one instruction at pc. Returns cycles. Sets *br (1 = delayed branch pending) and *tgt.
   in_slot: executing as delay-slot instruction. */
static inline __attribute__((always_inline)) int exec1(cpu_t *c, u32 pc, int in_slot, int *br, u32 *tgt, u32 *npc) {
    u32 op = rd(c, pc, 2); if (c->status) return 0;
    c->last_op = op;
    u32 t = op >> 12, n = (op >> 8) & 0xF, m = (op >> 4) & 0xF, lo = op & 0xF, d8 = op & 0xFF;
    u32 nx = pc + 2; *br = 0; *npc = nx;
    if (in_slot && slot_illegal(op)) {
        if (c->exceptions) { take_exception(c, 6, *tgt, "slot illegal", ST_SLOTILLEGAL); *br = -1; return 5; }
        fault(c, ST_SLOTILLEGAL, pc, "slot-illegal instruction in delay slot"); return 0;
    }
#define PCREL_GUARD() do { if (in_slot) { fault(c, ST_UNVERIFIED, pc, "PC-relative load in delay slot (semantics unverified)"); return 0; } } while (0)
#define ILLEGAL() do { if (c->exceptions) { take_exception(c, 4, pc, "general illegal", ST_ILLEGAL); *br = -1; return 5; } fault(c, ST_ILLEGAL, pc, "undefined/unimplemented opcode"); return 0; } while (0)

    /* ---------------- 32-bit forms ---------------- */
    if (t == 0 && (lo == 0 || lo == 1)) {           /* MOVI20 / MOVI20S */
        u32 w2 = rd(c, pc + 2, 2); u32 imm = sx20((m << 16) | w2);
        R[n] = lo == 1 ? imm << 8 : imm; *npc = pc + 4; return 1;
    }
    if (t == 3 && lo == 1) {                        /* disp12 moves */
        u32 w2 = rd(c, pc + 2, 2), k = w2 >> 12, d = w2 & 0xFFF; *npc = pc + 4;
        switch (k) {
        case 0: wr(c, R[n] + d, 1, R[m]); break;
        case 1: wr(c, R[n] + 2 * d, 2, R[m]); break;
        case 2: wr(c, R[n] + 4 * d, 4, R[m]); break;
        case 4: R[n] = sx8(rd(c, R[m] + d, 1)); break;
        case 5: R[n] = sx16(rd(c, R[m] + 2 * d, 2)); break;
        case 6: R[n] = rd(c, R[m] + 4 * d, 4); break;
        case 8: R[n] = rd(c, R[m] + d, 1); break;   /* MOVU.B */
        case 9: R[n] = rd(c, R[m] + 2 * d, 2); break; /* MOVU.W */
        default: ILLEGAL();                          /* 3,7 = FMOV (no FPU) */
        }
        return 1;
    }
    if (t == 3 && lo == 9) {                        /* bit ops .B @(disp12,Rn) */
        u32 w2 = rd(c, pc + 2, 2), k = w2 >> 12, d = w2 & 0xFFF; *npc = pc + 4;
        if (m & 8) ILLEGAL();
        u32 bit = m & 7, a = R[n] + d, v = rd(c, a, 1), b = (v >> bit) & 1;
        switch (k) {
        case 0x0: wr(c, a, 1, v & ~(1u << bit)); break;                         /* BCLR.B */
        case 0x1: wr(c, a, 1, v | (1u << bit)); break;                          /* BSET.B */
        case 0x2: wr(c, a, 1, (v & ~(1u << bit)) | ((u32)T << bit)); break;     /* BST.B */
        case 0x3: setT(c, b); break;                                            /* BLD.B */
        case 0x4: setT(c, T & b); break;                                        /* BAND.B */
        case 0x5: setT(c, T | b); break;                                        /* BOR.B */
        case 0x6: setT(c, T ^ b); break;                                        /* BXOR.B */
        case 0xB: setT(c, !b); break;                                           /* BLDNOT.B */
        case 0xC: setT(c, T & !b); break;                                       /* BANDNOT.B */
        case 0xD: setT(c, T | !b); break;                                       /* BORNOT.B */
        default: ILLEGAL();
        }
        return 3;
    }

    switch (t) {
    /* ---------------- 0000 ---------------- */
    case 0x0:
        switch (op) {
        case 0x0009: return 1;                                         /* NOP */
        case 0x0008: setT(c, 0); return 1;                             /* CLRT */
        case 0x0018: setT(c, 1); return 1;                             /* SETT */
        case 0x0068: setT(c, !T); return 1;                            /* NOTT */
        case 0x0028: c->mach = c->macl = 0; return 1;                  /* CLRMAC */
        case 0x0048: c->sr &= ~SR_S; return 1;                         /* CLRS */
        case 0x0058: c->sr |= SR_S; return 1;                          /* SETS */
        case 0x0019: c->sr &= ~(SR_M | SR_Q | SR_T); return 1;         /* DIV0U */
        case 0x000B: *br = 1; *tgt = c->pr; return 2;                  /* RTS */
        case 0x006B: c->pc = c->pr; *br = 2; return 3;                 /* RTS/N */
        case 0x002B: {                                                 /* RTE */
            u32 newpc = rd(c, R[15], 4); R[15] += 4;
            u32 newsr = rd(c, R[15], 4); R[15] += 4;
            c->sr = newsr & SR_MASK; *br = 1; *tgt = newpc; return 6; }
        case 0x001B: c->sleeping = 1; c->sleep_new = 1; return 5;                      /* SLEEP: CPU sleep mode, §5.5.1.1 (host checks SLCR0.SSBY) */
        case 0x005B: return resbank(c, pc, br);                         /* RESBANK, §8.6.2(2), §8.6.3(2), §8.6.4(2) */
        }
        if ((op & 0xFF) == 0x7B) { R[0] = R[n]; c->pc = c->pr; *br = 2; return 3; }  /* RTV/N Rm */
        switch (lo) {
        case 0x2: switch (m) { case 0: R[n] = c->sr; return 2; case 1: R[n] = c->gbr; return 1;
                               case 2: R[n] = c->vbr; return 1; } break;
        case 0x3: switch (m) {
            case 0: c->pr = pc + 4; *br = 1; *tgt = pc + 4 + R[n]; return 2;         /* BSRF */
            case 2: *br = 1; *tgt = pc + 4 + R[n]; return 2;                         /* BRAF */
            case 8: return 1;                                                        /* PREF */
            } break;
        case 0x4: wr(c, R[0] + R[n], 1, R[m]); return 1;
        case 0x5: wr(c, R[0] + R[n], 2, R[m]); return 1;
        case 0x6: wr(c, R[0] + R[n], 4, R[m]); return 1;
        case 0x7: c->macl = (u32)((s64)(s32)R[n] * (s64)(s32)R[m]); return 2;         /* MUL.L */
        case 0x9: switch (m) { case 2: R[n] = T; return 1; case 3: R[n] = !T; return 1; } break; /* MOVT MOVRT */
        case 0xA: switch (m) { case 0: R[n] = c->mach; return 1; case 1: R[n] = c->macl; return 1;
                               case 2: R[n] = c->pr; return 1; case 4: R[n] = c->tbr; return 1; } break; /* STS / STC TBR */
        case 0xC: R[n] = sx8(rd(c, R[0] + R[m], 1)); return 1;
        case 0xD: R[n] = sx16(rd(c, R[0] + R[m], 2)); return 1;
        case 0xE: R[n] = rd(c, R[0] + R[m], 4); return 1;
        case 0xF: {                                                                   /* MAC.L @Rm+,@Rn+ */
            if ((c->sr & SR_S) && c->macsat < 0) { fault(c, ST_UNVERIFIED, pc, "MAC.L with S=1 (saturation unverified)"); return 0; }
            s64 a = (s32)rd(c, R[n], 4); R[n] += 4; s64 b = (s32)rd(c, R[m], 4); R[m] += 4;
            u64 mac = ((u64)c->mach << 32) | c->macl; mac += (u64)(a * b);
            if ((c->sr & SR_S) && (c->macsat & 1)) { s64 v = (s64)mac; if (v > 0x00007FFFFFFFFFFFLL) v = 0x00007FFFFFFFFFFFLL; if (v < -0x0000800000000000LL) v = -0x0000800000000000LL; mac = (u64)v; }
            c->mach = (u32)(mac >> 32); c->macl = (u32)mac; return 4; }
        }
        ILLEGAL();
    /* ---------------- 0001 ---------------- */
    case 0x1: wr(c, R[n] + 4 * lo, 4, R[m]); return 1;
    /* ---------------- 0010 ---------------- */
    case 0x2:
        switch (lo) {
        case 0x0: wr(c, R[n], 1, R[m]); return 1;
        case 0x1: wr(c, R[n], 2, R[m]); return 1;
        case 0x2: wr(c, R[n], 4, R[m]); return 1;
        case 0x4: case 0x5: case 0x6:
            if (n == m) { fault(c, ST_UNVERIFIED, pc, "MOV.x Rm,@-Rn with n==m (manual ambiguous; never compiler-emitted)"); return 0; }
            break;
        }
        switch (lo) {
        case 0x4: { u32 v = R[m]; wr(c, R[n] - 1, 1, v); if (!c->status) R[n] -= 1; return 1; }
        case 0x5: { u32 v = R[m]; wr(c, R[n] - 2, 2, v); if (!c->status) R[n] -= 2; return 1; }
        case 0x6: { u32 v = R[m]; wr(c, R[n] - 4, 4, v); if (!c->status) R[n] -= 4; return 1; }
        case 0x7: {                                                                   /* DIV0S */
            u32 q = R[n] >> 31, mm = R[m] >> 31;
            c->sr = (c->sr & ~(SR_Q | SR_M)) | (q ? SR_Q : 0) | (mm ? SR_M : 0); setT(c, q ^ mm); return 1; }
        case 0x8: setT(c, (R[n] & R[m]) == 0); return 1;
        case 0x9: R[n] &= R[m]; return 1;
        case 0xA: R[n] ^= R[m]; return 1;
        case 0xB: R[n] |= R[m]; return 1;
        case 0xC: { u32 x = R[n] ^ R[m];                                              /* CMP/STR */
            setT(c, !(x & 0xFF000000u) || !(x & 0x00FF0000u) || !(x & 0x0000FF00u) || !(x & 0x000000FFu)); return 1; }
        case 0xD: R[n] = (R[m] << 16) | (R[n] >> 16); return 1;                       /* XTRCT */
        case 0xE: c->macl = (R[n] & 0xFFFF) * (R[m] & 0xFFFF); return 1;              /* MULU.W */
        case 0xF: c->macl = (u32)((s32)(int16_t)R[n] * (s32)(int16_t)R[m]); return 1; /* MULS.W */
        }
        ILLEGAL();
    /* ---------------- 0011 ---------------- */
    case 0x3: {
        u32 a = R[n], b = R[m];
        switch (lo) {
        case 0x0: setT(c, a == b); return 1;
        case 0x2: setT(c, a >= b); return 1;
        case 0x3: setT(c, (s32)a >= (s32)b); return 1;
        case 0x4: div1(c, n, m); return 1;
        case 0x5: { u64 p = (u64)a * b; c->mach = p >> 32; c->macl = (u32)p; return 2; }        /* DMULU.L */
        case 0x6: setT(c, a > b); return 1;
        case 0x7: setT(c, (s32)a > (s32)b); return 1;
        case 0x8: R[n] = a - b; return 1;
        case 0xA: { u32 t1 = a - b, r = t1 - T; setT(c, (a < t1) || (t1 < r)); R[n] = r; return 1; } /* SUBC */
        case 0xB: { u32 r = a - b; setT(c, (((a ^ b) & (a ^ r)) >> 31) & 1); R[n] = r; return 1; }  /* SUBV */
        case 0xC: R[n] = a + b; return 1;
        case 0xD: { s64 p = (s64)(s32)a * (s32)b; c->mach = (u32)((u64)p >> 32); c->macl = (u32)p; return 2; } /* DMULS.L */
        case 0xE: { u32 t1 = a + b, r = t1 + T; setT(c, (a > t1) || (t1 > r)); R[n] = r; return 1; } /* ADDC */
        case 0xF: { u32 r = a + b; setT(c, ((~(a ^ b) & (a ^ r)) >> 31) & 1); R[n] = r; return 1; } /* ADDV */
        }
        ILLEGAL(); }
    /* ---------------- 0100 ---------------- */
    case 0x4: {
        u32 v = R[n], low8 = op & 0xFF;
        if (lo == 0xC) { s32 sh = (s32)R[m];                                         /* SHAD */
            if (sh >= 0) R[n] = v << (sh & 31);
            else if ((sh & 31) == 0) R[n] = ((s32)v < 0) ? 0xFFFFFFFFu : 0;
            else R[n] = (u32)((s32)v >> ((~sh & 31) + 1));
            return 1; }
        if (lo == 0xD) { s32 sh = (s32)R[m];                                         /* SHLD */
            if (sh >= 0) R[n] = v << (sh & 31);
            else if ((sh & 31) == 0) R[n] = 0;
            else R[n] = v >> ((~sh & 31) + 1);
            return 1; }
        if (lo == 0xF) {                                                             /* MAC.W @Rm+,@Rn+ */
            if ((c->sr & SR_S) && c->macsat < 0) { fault(c, ST_UNVERIFIED, pc, "MAC.W with S=1 (saturation unverified)"); return 0; }
            s32 a = (int16_t)rd(c, R[n], 2); R[n] += 2; s32 b = (int16_t)rd(c, R[m], 2); R[m] += 2;
            if (c->sr & SR_S) {
                s64 r = (s64)(s32)c->macl + (s64)(a * b); int mode = (c->macsat >> 1) & 3;
                if (r > 0x7FFFFFFFLL || r < -0x80000000LL) { r = r > 0 ? 0x7FFFFFFFLL : -0x80000000LL; if (mode == 1) c->mach = 1; }
                c->macl = (u32)r; if (mode == 2) c->mach = ((s32)c->macl < 0) ? 0xFFFFFFFFu : 0;
                return 3; }
            u64 mac = ((u64)c->mach << 32) | c->macl; mac += (u64)(s64)(a * b);
            c->mach = (u32)(mac >> 32); c->macl = (u32)mac; return 3; }
        switch (low8) {
        case 0x00: setT(c, v >> 31); R[n] = v << 1; return 1;                         /* SHLL */
        case 0x01: setT(c, v & 1); R[n] = v >> 1; return 1;                           /* SHLR */
        case 0x20: setT(c, v >> 31); R[n] = v << 1; return 1;                         /* SHAL */
        case 0x21: setT(c, v & 1); R[n] = (u32)((s32)v >> 1); return 1;               /* SHAR */
        case 0x04: setT(c, v >> 31); R[n] = (v << 1) | (v >> 31); return 1;           /* ROTL */
        case 0x05: setT(c, v & 1); R[n] = (v >> 1) | (v << 31); return 1;             /* ROTR */
        case 0x24: { u32 tt = T; setT(c, v >> 31); R[n] = (v << 1) | tt; return 1; }  /* ROTCL */
        case 0x25: { u32 tt = T; setT(c, v & 1); R[n] = (v >> 1) | (tt << 31); return 1; } /* ROTCR */
        case 0x08: R[n] = v << 2; return 1;
        case 0x09: R[n] = v >> 2; return 1;
        case 0x18: R[n] = v << 8; return 1;
        case 0x19: R[n] = v >> 8; return 1;
        case 0x28: R[n] = v << 16; return 1;
        case 0x29: R[n] = v >> 16; return 1;
        case 0x10: R[n] = v - 1; setT(c, R[n] == 0); return 1;                        /* DT */
        case 0x11: setT(c, (s32)v >= 0); return 1;                                    /* CMP/PZ */
        case 0x15: setT(c, (s32)v > 0); return 1;                                     /* CMP/PL */
        case 0x1B: { u32 b = rd(c, v, 1); setT(c, b == 0); wr(c, v, 1, b | 0x80); return 3; } /* TAS.B */
        case 0x80: R[n] = (u32)((s32)R[0] * (s32)v); return 2;                        /* MULR */
        case 0x81: if (v > 0xFF) { R[n] = 0xFF; c->sr |= SR_CS; } return 1;           /* CLIPU.B */
        case 0x85: if (v > 0xFFFF) { R[n] = 0xFFFF; c->sr |= SR_CS; } return 1;       /* CLIPU.W */
        case 0x91: if ((s32)v > 0x7F) { R[n] = 0x7F; c->sr |= SR_CS; }                /* CLIPS.B */
                   else if ((s32)v < -0x80) { R[n] = 0xFFFFFF80u; c->sr |= SR_CS; } return 1;
        case 0x95: if ((s32)v > 0x7FFF) { R[n] = 0x7FFF; c->sr |= SR_CS; }            /* CLIPS.W */
                   else if ((s32)v < -0x8000) { R[n] = 0xFFFF8000u; c->sr |= SR_CS; } return 1;
        case 0x94: {                                                                  /* DIVS R0,Rn */
            s32 d = (s32)R[0], x = (s32)v;
            if (d == 0) { take_exception(c, 17, pc, "integer division by zero", ST_DIVEXC); *br = -1; return 36; }
            if (x == (s32)0x80000000 && d == -1) { take_exception(c, 18, pc, "integer division overflow", ST_DIVEXC); *br = -1; return 36; }
            R[n] = (u32)(x / d); return 36; }                                         /* C truncates toward zero */
        case 0x84:                                                                    /* DIVU R0,Rn */
            if (R[0] == 0) { take_exception(c, 17, pc, "integer division by zero", ST_DIVEXC); *br = -1; return 34; }
            R[n] = v / R[0]; return 34;
        /* control register loads */
        case 0x0E: c->sr = v & SR_MASK; return 3;                                     /* LDC Rm,SR */
        case 0x1E: c->gbr = v; return 1;
        case 0x2E: c->vbr = v; return 1;
        case 0x4A: c->tbr = v; return 1;                                              /* LDC Rm,TBR */
        case 0x0A: c->mach = v; return 1;
        case 0x1A: c->macl = v; return 1;
        case 0x2A: c->pr = v; return 1;
        case 0x07: c->sr = rd(c, v, 4) & SR_MASK; R[n] = v + 4; return 5;             /* LDC.L @Rm+,SR */
        case 0x17: c->gbr = rd(c, v, 4); R[n] = v + 4; return 1;
        case 0x27: c->vbr = rd(c, v, 4); R[n] = v + 4; return 1;
        case 0x06: c->mach = rd(c, v, 4); R[n] = v + 4; return 1;
        case 0x16: c->macl = rd(c, v, 4); R[n] = v + 4; return 1;
        case 0x26: c->pr = rd(c, v, 4); R[n] = v + 4; return 1;
        /* control register stores */
        case 0x03: wr(c, v - 4, 4, c->sr); if (!c->status) R[n] = v - 4; return 2;   /* STC.L SR */
        case 0x13: wr(c, v - 4, 4, c->gbr); if (!c->status) R[n] = v - 4; return 1;
        case 0x23: wr(c, v - 4, 4, c->vbr); if (!c->status) R[n] = v - 4; return 1;
        case 0x02: wr(c, v - 4, 4, c->mach); if (!c->status) R[n] = v - 4; return 1;
        case 0x12: wr(c, v - 4, 4, c->macl); if (!c->status) R[n] = v - 4; return 1;
        case 0x22: wr(c, v - 4, 4, c->pr); if (!c->status) R[n] = v - 4; return 1;
        /* post-inc / pre-dec R0 forms */
        case 0x8B: wr(c, v, 1, R[0]); R[n] = v + 1; return 1;
        case 0x9B: wr(c, v, 2, R[0]); R[n] = v + 2; return 1;
        case 0xAB: wr(c, v, 4, R[0]); R[n] = v + 4; return 1;
        case 0xCB: R[n] = v - 1; R[0] = sx8(rd(c, R[n], 1)); return 1;
        case 0xDB: R[n] = v - 2; R[0] = sx16(rd(c, R[n], 2)); return 1;
        case 0xEB: R[n] = v - 4; R[0] = rd(c, R[n], 4); return 1;
        /* branches */
        case 0x0B: c->pr = pc + 4; *br = 1; *tgt = v; return 2;                      /* JSR @Rm */
        case 0x2B: *br = 1; *tgt = v; return 2;                                       /* JMP @Rm */
        case 0x4B: c->pr = pc + 2; c->pc = v; *br = 2; return 3;                      /* JSR/N @Rm */
        /* MOVML / MOVMU */
        case 0xF1: {                                                                  /* MOVML.L Rm,@-R15 */
            int cnt = 0; for (int i = (int)n; i >= 0; i--) { u32 val = (i == 15) ? c->pr : R[i]; R[15] -= 4; wr(c, R[15], 4, val); cnt++; }
            return cnt; }
        case 0xF5: {                                                                  /* MOVML.L @R15+,Rn */
            int cnt = 0; for (int i = 0; i <= (int)n; i++) { u32 val = rd(c, R[15], 4); R[15] += 4; if (i == 15) c->pr = val; else R[i] = val; cnt++; }
            return cnt; }
        case 0xF0: {                                                                  /* MOVMU.L Rm,@-R15 */
            int cnt = 0; R[15] -= 4; wr(c, R[15], 4, c->pr); cnt++;
            for (int i = 14; i >= (int)n; i--) { R[15] -= 4; wr(c, R[15], 4, R[i]); cnt++; }
            return cnt; }
        case 0xF4: {                                                                  /* MOVMU.L @R15+,Rn */
            int cnt = 0; for (int i = (int)n; i <= 14; i++) { R[i] = rd(c, R[15], 4); R[15] += 4; cnt++; }
            c->pr = rd(c, R[15], 4); R[15] += 4; cnt++; return cnt; }
        case 0xE5: case 0xE1: fault(c, ST_UNVERIFIED, pc, "LDBANK/STBANK (register bank model not built)"); return 0;
        }
        ILLEGAL(); }
    /* ---------------- 0101 ---------------- */
    case 0x5: R[n] = rd(c, R[m] + 4 * lo, 4); return 1;
    /* ---------------- 0110 ---------------- */
    case 0x6: {
        u32 v = R[m];
        switch (lo) {
        case 0x0: R[n] = sx8(rd(c, v, 1)); return 1;
        case 0x1: R[n] = sx16(rd(c, v, 2)); return 1;
        case 0x2: R[n] = rd(c, v, 4); return 1;
        case 0x3: R[n] = v; return 1;
        case 0x4: { u32 x = sx8(rd(c, v, 1)); if (n != m) R[m] = v + 1; R[n] = x; return 1; }
        case 0x5: { u32 x = sx16(rd(c, v, 2)); if (n != m) R[m] = v + 2; R[n] = x; return 1; }
        case 0x6: { u32 x = rd(c, v, 4); if (n != m) R[m] = v + 4; R[n] = x; return 1; }
        case 0x7: R[n] = ~v; return 1;
        case 0x8: R[n] = (v & 0xFFFF0000u) | ((v & 0xFF) << 8) | ((v >> 8) & 0xFF); return 1;
        case 0x9: R[n] = (v << 16) | (v >> 16); return 1;
        case 0xA: { u32 t1 = 0 - v, r = t1 - T; setT(c, (0 < t1) || (t1 < r)); R[n] = r; return 1; } /* NEGC */
        case 0xB: R[n] = 0 - v; return 1;
        case 0xC: R[n] = v & 0xFF; return 1;
        case 0xD: R[n] = v & 0xFFFF; return 1;
        case 0xE: R[n] = sx8(v); return 1;
        case 0xF: R[n] = sx16(v); return 1;
        }
        ILLEGAL(); }
    /* ---------------- 0111 ---------------- */
    case 0x7: R[n] += sx8(d8); return 1;
    /* ---------------- 1000 ---------------- */
    case 0x8:
        switch (n) {
        case 0x0: wr(c, R[m] + lo, 1, R[0]); return 1;
        case 0x1: wr(c, R[m] + 2 * lo, 2, R[0]); return 1;
        case 0x4: R[0] = sx8(rd(c, R[m] + lo, 1)); return 1;
        case 0x5: R[0] = sx16(rd(c, R[m] + 2 * lo, 2)); return 1;
        case 0x8: setT(c, R[0] == sx8(d8)); return 1;
        case 0x3: {                                                                   /* JSR/N @@(disp8,TBR) */
            u32 dest = rd(c, c->tbr + 4 * d8, 4); c->pr = pc + 2; c->pc = dest; *br = 2; return 5; }
        case 0x6: { u32 bit = op & 7, rn = m;                                         /* BCLR/BSET #imm3,Rn */
            if (op & 8) R[rn] |= 1u << bit; else R[rn] &= ~(1u << bit); return 1; }
        case 0x7: { u32 bit = op & 7, rn = m;                                         /* BLD/BST #imm3,Rn */
            if (op & 8) setT(c, (R[rn] >> bit) & 1); else R[rn] = (R[rn] & ~(1u << bit)) | ((u32)T << bit); return 1; }
        case 0x9: if (T)  { c->pc = pc + 4 + 2 * sx8(d8); *br = 2; return 3; } return 1;   /* BT */
        case 0xB: if (!T) { c->pc = pc + 4 + 2 * sx8(d8); *br = 2; return 3; } return 1;   /* BF */
        case 0xD: *br = 1; *tgt = T  ? pc + 4 + 2 * sx8(d8) : pc + 4; return T ? 2 : 1;    /* BT/S */
        case 0xF: *br = 1; *tgt = !T ? pc + 4 + 2 * sx8(d8) : pc + 4; return !T ? 2 : 1;   /* BF/S */
        }
        ILLEGAL();
    /* ---------------- 1001 / 1101 PC-relative loads ---------------- */
    case 0x9: PCREL_GUARD(); R[n] = sx16(rd(c, pc + 4 + 2 * d8, 2)); return 1;
    case 0xD: PCREL_GUARD(); R[n] = rd(c, (pc & ~3u) + 4 + 4 * d8, 4); return 1;
    /* ---------------- 1010 / 1011 ---------------- */
    case 0xA: *br = 1; *tgt = pc + 4 + 2 * sx12(op); return 2;                        /* BRA */
    case 0xB: c->pr = pc + 4; *br = 1; *tgt = pc + 4 + 2 * sx12(op); return 2;        /* BSR */
    /* ---------------- 1100 ---------------- */
    case 0xC: {
        u32 g = c->gbr;
        switch (n) {
        case 0x0: wr(c, g + d8, 1, R[0]); return 1;
        case 0x1: wr(c, g + 2 * d8, 2, R[0]); return 1;
        case 0x2: wr(c, g + 4 * d8, 4, R[0]); return 1;
        case 0x3: take_exception(c, d8, pc + 2, "TRAPA", ST_TRAP); *br = -1; return 5;  /* TRAPA */
        case 0x4: R[0] = sx8(rd(c, g + d8, 1)); return 1;
        case 0x5: R[0] = sx16(rd(c, g + 2 * d8, 2)); return 1;
        case 0x6: R[0] = rd(c, g + 4 * d8, 4); return 1;
        case 0x7: PCREL_GUARD(); R[0] = (pc & ~3u) + 4 + 4 * d8; return 1;             /* MOVA */
        case 0x8: setT(c, (R[0] & d8) == 0); return 1;
        case 0x9: R[0] &= d8; return 1;
        case 0xA: R[0] ^= d8; return 1;
        case 0xB: R[0] |= d8; return 1;
        case 0xC: { u32 b = rd(c, g + R[0], 1); setT(c, (b & d8) == 0); return 3; }    /* TST.B */
        case 0xD: { u32 a = g + R[0], b = rd(c, a, 1); wr(c, a, 1, b & d8); return 3; } /* AND.B */
        case 0xE: { u32 a = g + R[0], b = rd(c, a, 1); wr(c, a, 1, b ^ d8); return 3; } /* XOR.B */
        case 0xF: { u32 a = g + R[0], b = rd(c, a, 1); wr(c, a, 1, b | d8); return 3; } /* OR.B */
        }
        ILLEGAL(); }
    /* ---------------- 1110 ---------------- */
    case 0xE: R[n] = sx8(d8); return 1;
    /* ---------------- 1111: FPU ---------------- */
    case 0xF: ILLEGAL();
    }
    ILLEGAL();
}

/* One architectural step: an instruction, plus its delay slot if it is a delayed branch. */
static inline int is_free(cpu_t *c, u32 pc) {
    for (int i = 0; i < c->nfree; i++) if (pc >= c->free_lo[i] && pc < c->free_hi[i]) return 1;
    return 0;
}

static inline __attribute__((always_inline)) int stress_cyc(cpu_t *c, u32 pc, int cyc) {
    if (cyc <= 0) return cyc;
    if (c->burn_cyc && pc >= c->burn_lo && pc < c->burn_hi) cyc += (int)c->burn_cyc;
    if (c->slow_num) { c->slow_acc += (u32)cyc * c->slow_num; cyc += (int)(c->slow_acc >> 10); c->slow_acc &= 1023; }
    return cyc;
}

static inline void tr_begin(cpu_t *c, u32 pc) {
    if (c->tr_n >= c->tr_cap) return;
    struct trec *t = &c->tr[c->tr_n]; memset(t, 0, sizeof *t); t->pc = pc;
    c->tr_cur_pc = pc; c->tr_cur_pc2 = pc + 2;
}
static inline void tr_end(cpu_t *c, u32 pc, int cyc, int is32) {
    if (c->tr_n >= c->tr_cap) return;
    struct trec *t = &c->tr[c->tr_n]; int saved = c->tr_on; c->tr_on = 0;
    u32 op = rd(c, pc, 2);
    if (is32) { op = (op << 16) | rd(c, pc + 2, 2); t->kind |= 0x40; }     /* kind bit 6 = 32-bit instruction */
    t->op = op; t->imask = (uint8_t)((c->sr >> 4) & 15); t->cyc = (uint8_t)(cyc > 255 ? 255 : cyc);
    c->tr_on = saved; c->tr_n++;
}
static inline __attribute__((always_inline)) void step(cpu_t *c) {
    int br; u32 tgt = 0, npc; u32 pc = c->pc;
    if (__builtin_expect(c->tr_on, 0)) tr_begin(c, pc);
    int cyc = exec1(c, pc, 0, &br, &tgt, &npc);
    if (c->status) return;
    if (c->cov && (pc >> 1) < c->cov_n) c->cov[pc >> 1] = 1;
    if (c->fc_ret) {
        if (!c->fc_on && c->pr == c->fc_ret && !is_free(c, pc)) c->fc_on = 1;
        else if (c->fc_on && pc == c->fc_ret) c->fc_on = 0;
    }
    if ((c->nfree && is_free(c, pc)) || c->fc_on) cyc = 0;
    if (c->slow_num | c->burn_cyc) cyc = stress_cyc(c, pc, cyc);
    if (c->sp_track && c->r[15] < c->sp_min) { c->sp_min = c->r[15]; c->sp_min_pc = pc; }
    if (__builtin_expect(c->tr_on, 0)) tr_end(c, pc, cyc, npc == pc + 4);
    c->steps++;
    if (br == 1) {                                         /* delayed branch: run slot, then jump */
        int br2; u32 tgt2 = tgt, npc2;
        if (__builtin_expect(c->tr_on, 0)) tr_begin(c, npc);
        int cyc2 = exec1(c, npc, 1, &br2, &tgt2, &npc2);
        if (c->status) return;
        if (c->cov && (npc >> 1) < c->cov_n) c->cov[npc >> 1] = 1;       /* coverage: the delay slot ran too */
        if ((c->nfree && is_free(c, npc)) || c->fc_on) cyc2 = 0;
        if (c->slow_num | c->burn_cyc) cyc2 = stress_cyc(c, npc, cyc2);
        if (__builtin_expect(c->tr_on, 0)) tr_end(c, npc, cyc2, 0);
        c->steps++;
        if (br2 == -1) { c->cycles += cyc + cyc2; return; } /* exception taken inside slot */
        c->pc = tgt; c->cycles += cyc + cyc2; return;
    }
    if (br == 2 || br == -1) { c->cycles += cyc; return; } /* non-delayed branch / exception set pc */
    c->pc = npc; c->cycles += cyc;
}

/* ------------------------------------------------------------------ API */
cpu_t *sh2a_new(void) { cpu_t *c = calloc(1, sizeof(cpu_t)); c->strict = 1; c->sr = 0xF0; c->macsat = 3; /* S=1 MAC semantics VERIFIED on silicon via the boot self-test sum 0x989310C6 (2026-11-16) */ return c; }
void sh2a_set_macsat(cpu_t *c, int m) { c->macsat = m; }
void sh2a_free(cpu_t *c) {
    if (!c) return;
    if (c->pm) pm_free(c);
    if (c->pages) { for (u32 i = 0; i < (1u << 20); i++) free(c->pages[i]); free(c->pages); }
    free(c->wlog); free(c->rw_log); free(c->ww_log); free(c);
}
void sh2a_romw_ignore(cpu_t *c, int on) { c->romw_ignore = on; }
unsigned long long sh2a_romw_n(cpu_t *c) { return c->romw_n; }
int sh2a_add_region(cpu_t *c, u32 base, u32 size, uint8_t *mem, int readonly) {
    if (c->nreg >= MAXREG) return -1;
    c->reg[c->nreg].base = base; c->reg[c->nreg].size = size; c->reg[c->nreg].mem = mem; c->reg[c->nreg].readonly = readonly;
    for (u64 pa = ((u64)base + 0xFFFF) & ~0xFFFFull; pa + 0x10000 <= (u64)base + size; pa += 0x10000) {
        int clash = 0;
        for (int i = 0; i < c->nreg; i++) { region_t *r = &c->reg[i]; if ((u64)r->base < pa + 0x10000 && (u64)r->base + r->size > pa) clash = 1; }
        if (!clash) { c->pgmem[pa >> 16] = mem + (pa - base); c->pgro[pa >> 16] = readonly ? 1 : 0; }
    }
    return c->nreg++;
}
static void pgmem_rebuild(cpu_t *c) {
    memset(c->pgmem, 0, sizeof c->pgmem); memset(c->pgro, 0, sizeof c->pgro);
    for (int j = 0; j < c->nreg; j++) {
        u32 base = c->reg[j].base, size = c->reg[j].size;
        for (u64 pa = ((u64)base + 0xFFFF) & ~0xFFFFull; pa + 0x10000 <= (u64)base + size; pa += 0x10000) {
            int clash = 0;
            for (int i = 0; i < j; i++) { region_t *r = &c->reg[i]; if ((u64)r->base < pa + 0x10000 && (u64)r->base + r->size > pa) clash = 1; }
            if (!clash) { c->pgmem[pa >> 16] = c->reg[j].mem + (pa - base); c->pgro[pa >> 16] = c->reg[j].readonly ? 1 : 0; }
        }
    }
    if (c->blk_on) for (u64 pa = c->blk_lo & ~0xFFFFu; pa < c->blk_hi; pa += 0x10000) { c->pgmem[pa >> 16] = NULL; c->pgro[pa >> 16] = 0; }
}
/* FLASH: arm (lo < hi) or disarm (lo >= hi) the blocked range; why = fault message prefix. */
void sh2a_set_block(cpu_t *c, u32 lo, u32 hi, const char *why) {
    c->blk_on = lo < hi; c->blk_lo = lo; c->blk_hi = hi;
    snprintf(c->blk_why, sizeof c->blk_why, "%s", why ? why : "blocked access");
    pgmem_rebuild(c);
}
void sh2a_set_cb(cpu_t *c, periph_cb_t cb, void *user) { c->cb = cb; c->cb_user = user; }
void sh2a_set_stops(cpu_t *c, const u32 *pcs, int n) { if (n > 64) n = 64; memcpy(c->stop_pc, pcs, n * 4); c->nstop = n; }
void sh2a_wlog(cpu_t *c, int cap) { free(c->wlog); c->wlog = cap ? malloc(cap * 4 * 3) : NULL; c->wlog_cap = cap * 3; c->wlog_n = 0; }
int sh2a_wlog_n(cpu_t *c) { return c->wlog_n / 3; }
u32 *sh2a_wlog_ptr(cpu_t *c) { return c->wlog; }
void sh2a_wlog_clear(cpu_t *c) { c->wlog_n = 0; }
void sh2a_flat_clear(cpu_t *c) { if (c->pages) for (u32 i = 0; i < (1u << 20); i++) if (c->pages[i]) memset(c->pages[i], 0, 4096); }
u32 sh2a_read(cpu_t *c, u32 a, int n) { u32 st = c->status; c->status = 0; u32 v = rd(c, a, n); u32 bad = c->status; c->status = st; return bad ? 0xDEADBEEF : v; }
int sh2a_write(cpu_t *c, u32 a, int n, u32 v) { u32 st = c->status; c->status = 0; void *wl = c->wlog; c->wlog = NULL; wr(c, a, n, v); c->wlog = wl; int bad = c->status; c->status = st; return bad; }

/* Run until a stop PC is reached, a fault occurs, or max_steps instructions execute. */
static u32 run_inner(cpu_t *c, u64 max_steps);
u32 sh2a_run(cpu_t *c, u64 max_steps) { u32 st = run_inner(c, max_steps); c->nfast = 0; return st; }
void sh2a_set_stress(cpu_t *c, u32 slow_num, u32 burn_lo, u32 burn_hi, u32 burn_cyc) { c->slow_num = slow_num; c->slow_acc = 0; c->burn_lo = burn_lo; c->burn_hi = burn_hi; c->burn_cyc = burn_cyc; }
void sh2a_trace(cpu_t *c, void *buf, u32 cap) { c->tr = (struct trec *)buf; c->tr_cap = cap; c->tr_n = 0; c->tr_on = buf != NULL; }
u32 sh2a_trace_n(cpu_t *c) { return c->tr_n; }
void sh2a_sp_track(cpu_t *c, u32 on) { c->sp_track = on; c->sp_min = 0xFFFFFFFFu; c->sp_min_pc = 0; }
u32 sh2a_sp_min(cpu_t *c, u32 *pc) { if (pc) *pc = c->sp_min_pc; return c->sp_min; }
void sh2a_fast_clock(cpu_t *c, u64 base_sys, u64 base_cyc, u64 div) { c->clk_base_sys = base_sys; c->clk_base_cyc = base_cyc; c->clk_div = div; c->nfast = 0; }
int sh2a_fast_add(cpu_t *c, u32 addr, u32 size, u32 kind, u64 expiry, u64 cnt0, u64 t0, u64 frac, u64 tl, u64 per) {
    if (c->nfast >= 16 || (kind == 2 && (tl == 0 || per == 0))) return -1;
    for (int k = 0; k < c->nfast; k++) if (c->fast[k].addr == addr) { c->fast[k] = c->fast[--c->nfast]; break; }
    int k = c->nfast++;
    c->fast[k].addr = addr; c->fast[k].size = size; c->fast[k].kind = kind; c->fast[k].expiry = expiry;
    c->fast[k].cnt0 = cnt0; c->fast[k].t0 = t0; c->fast[k].frac = frac; c->fast[k].tl = tl; c->fast[k].per = per;
    return k;
}
u64 sh2a_fast_hits(cpu_t *c) { return c->fast_hits; }
static u32 run_inner(cpu_t *c, u64 max_steps) {
    c->status = 0; c->msg[0] = 0;
    u64 end = c->steps + max_steps;
    while (!c->status) {
        /* interrupt acceptance between architectural steps; a step already includes a delayed branch's slot, so an
           interrupt is never accepted between a delayed branch and its slot (§6.8, Table 6.10) */
        if (c->irq_level && irq_acceptable(c)) {
            accept_irq(c);
            if (c->status) return c->status;
            if (c->irq_stop) { c->status = ST_IRQ; return c->status; }
        }
        if (c->cycle_limit && c->cycles >= c->cycle_limit) { c->status = ST_CYCLES; return c->status; }
        if (c->sleeping) {                                /* CPU sleep: time passes until the host's next event */
            if (c->cycle_limit) { c->cycles = c->cycle_limit; c->status = ST_CYCLES; return c->status; }
            c->status = ST_SLEEPIDLE; snprintf(c->msg, sizeof c->msg, "sleeping with no pending event source pc=%08x", c->pc);
            return c->status;
        }
        for (int i = 0; i < c->nstop; i++) if (c->pc == c->stop_pc[i]) { c->status = ST_STOP_PC; return c->status; }
        if (c->steps >= end) { c->status = ST_MAXSTEPS; return c->status; }
        step(c);
        if (c->sleep_new && !c->status) {                 /* report SLEEP entry so the host can check SLCR0.SSBY */
            c->sleep_new = 0; c->status = ST_SLEEP; snprintf(c->msg, sizeof c->msg, "SLEEP executed at %08x", c->pc - 2);
        }
    }
    return c->status;
}
void sh2a_set_irq(cpu_t *c, u32 level, u32 vec) { c->irq_level = level; c->irq_vec = vec; }
void sh2a_set_bankctl(cpu_t *c, u32 be, u32 bcr, u32 bove) { c->bank_be = be; c->bank_bcr = bcr; c->bank_bove = bove; }
u32 sh2a_get_bn(cpu_t *c) { return c->bn; }
void sh2a_set_irq_stop(cpu_t *c, u32 on) { c->irq_stop = on; }
void sh2a_set_cycle_limit(cpu_t *c, u64 lim) { c->cycle_limit = lim; }
u32 sh2a_sleeping(cpu_t *c) { return c->sleeping; }
void sh2a_irq_info(cpu_t *c, u32 *out) { out[0] = c->irq_count; out[1] = c->last_irq_vec; out[2] = c->last_irq_level; out[3] = c->bn; }
void sh2a_set_cov(cpu_t *c, uint8_t *buf, u32 n) { c->cov = buf; c->cov_n = n; }
void sh2a_set_free_call(cpu_t *c, u32 ret) { c->fc_ret = ret; c->fc_on = 0; }
void sh2a_set_free(cpu_t *c, int i, u32 lo, u32 hi) { if (i < 0 || i >= 16) return; c->free_lo[i] = lo; c->free_hi[i] = hi; if (i + 1 > c->nfree) c->nfree = i + 1; }
void sh2a_set_rwatch(cpu_t *c, u32 lo, u32 hi, u32 cap) { free(c->rw_log); c->rw_log = cap ? malloc(cap * 8) : NULL; c->rw_cap = cap * 2; c->rw_n = 0; c->rw_lo = lo; c->rw_hi = hi; }
int sh2a_rwatch_n(cpu_t *c) { return c->rw_n / 2; }
void sh2a_set_wwatch(cpu_t *c, u32 lo, u32 hi, u32 cap) { free(c->ww_log); c->ww_log = cap ? malloc(cap * 16) : NULL; c->ww_cap = cap * 4; c->ww_n = 0; c->ww_lo = lo; c->ww_hi = hi; }
int sh2a_wwatch_n(cpu_t *c) { return c->ww_n / 4; }
u32 *sh2a_wwatch_ptr(cpu_t *c) { return c->ww_log; }
void sh2a_wwatch_clear(cpu_t *c) { c->ww_n = 0; }
u32 *sh2a_rwatch_ptr(cpu_t *c) { return c->rw_log; }
u32 sh2a_bank_word(cpu_t *c, int bank, int idx) { return (bank >= 0 && bank < 15 && idx >= 0 && idx < 20) ? c->bank[bank][idx] : 0; }
u32 sh2a_step(cpu_t *c) { c->status = 0; c->msg[0] = 0; step(c); return c->status; }
size_t sh2a_sizeof(void) { return sizeof(cpu_t); }

/* SPEED: peripheral models in C (see periph_core.c) */
#undef T
#undef R
#include "periph_core.c"
