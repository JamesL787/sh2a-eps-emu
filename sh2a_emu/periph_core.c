/*
 * periph_core.c — SPEED (2026-11-16): C implementation of the hot SH72A0 peripheral models of periph.py and of the
 * Boot.run event loop, so the 20 kHz carrier -> ADC -> DMA chain, the SBI0 placeholder master, CAN reception, INTC
 * selection, ports and plain latches no longer return to Python.
 *
 * RULE: this is a statement-by-statement transliteration of the Python models in periph.py (classes INTC, MTUChannel,
 * MTU, DMAC, CMT, Ports, Latch, SBI, ADC, CANChannel, Machine._access/sync/reschedule, Boot.run) and of the replay
 * sensor model (sensors.Sensors.ad0/ad1). Behaviour, including the *time at which* lazy state is brought up to date,
 * the order of side effects and the Python floor-division / float semantics, must stay identical (checked by
 * speed_check.py against the pre-SPEED sources: same steps, cycles, interrupt counts, RAM hash, TX stream).
 * Manual citations live in periph.py next to the Python originals; they are not repeated here.
 * Python keeps: Clock, FCU/EEPROM, WDT (its deadline is mirrored here), notes formatting, logging, splitting of
 * accesses that touch a Python-owned register, the replay driver and the SBI0 frame-end hooks (called back).
 *
 * Included at the end of sh2a_core.c (needs cpu_t, rd/wr, run_inner). Build flags must keep -ffp-contract=off so the
 * sensor arithmetic rounds exactly like CPython.
 */
#include <math.h>
#include <stdarg.h>

typedef int64_t i64;
#define NONE_T INT64_MAX
static inline i64 fdiv(i64 a, i64 b) { i64 q = a / b; if ((a % b) != 0 && ((a < 0) != (b < 0))) q--; return q; }
static inline i64 fmodp(i64 a, i64 b) { i64 r = a % b; if (r != 0 && ((r < 0) != (b < 0))) r += b; return r; }
static inline i64 imin(i64 a, i64 b) { return a < b ? a : b; }
static inline i64 imax(i64 a, i64 b) { return a > b ? a : b; }

enum { OW_LATCH = 0, OW_PY = 1, OW_INTC = 2, OW_MTU = 3, OW_DMAC = 4, OW_CMT = 5, OW_PORTS = 6, OW_ADC0 = 7, OW_ADC1 = 8,
       OW_SBI0 = 9, OW_CAN0 = 13, OW_SCI0 = 19, OW_N = 23 };
enum { PM_ST_STRICT = 100, PM_ST_WDT = 101 };
enum { PYCB_FRAME = 1, PYCB_ADC = 2, PYCB_PIN = 3 };
enum { TRG4AN = 1, TRG4BN = 2, TRGA6N = 3, TRGA0N = 4, TRGA1N = 5, TRGA2N = 6, TRGA3N = 7, TRGA4N = 8, TRGA7N = 9, TRG0N = 10 };

typedef i64 (*pm_pycb_t)(int kind, int a, int b, i64 c);

/* ---------------------------------------------------------------- hash (address -> index) */
#define HSZ 16384
typedef struct { u32 key; int val; } hent_t;
static int h_get(const hent_t *h, u32 key) {
    u32 i = (key * 2654435761u) & (HSZ - 1);
    while (h[i].val) { if (h[i].key == key) return h[i].val - 1; i = (i + 1) & (HSZ - 1); }
    return -1;
}
static void h_put(hent_t *h, u32 key, int v) {
    u32 i = (key * 2654435761u) & (HSZ - 1);
    while (h[i].val) { if (h[i].key == key) { h[i].val = v + 1; return; } i = (i + 1) & (HSZ - 1); }
    h[i].key = key; h[i].val = v + 1;
}

/* SCI (§17): H'FFFF6000 + i*H'100. A TB write starts one character. At completion TBEF/TEND are set and,
   if receive is enabled, the peer's byte is placed in RB and RBFF is set. */
typedef struct { u32 base, md, br, cr, sr, rb, tb, emd, sr_read; i64 tx_done; int tx_busy; u64 bytes;
                 uint8_t reply[64]; int reply_len, reply_pos; } sci_t;
typedef struct { u32 addr; int width; u32 reset; int owner; u32 val; int written; } preg_t;

/* ---------------------------------------------------------------- device state */
typedef struct { int valid; u32 cr, md, ien, sr, cnt; u32 gr[6]; int grmask; int vec[5]; int running; i64 t0, frac; u32 sr_read;
                 int tl_ok, P_ok, clr_c; i64 tl_c, P_c; } mch_t;   /* *_ok/_c: SPEED caches of tick_len()/period() */
typedef struct { u32 md, cr0, cr1, sa, da, cnt, sar, dar, cntr; i64 busy_until, pending; int req_latched, ack, pending_ack; } dch_t;
typedef struct { int unit; u32 base, cr, adf; i64 active_until, scan_start; int trig_kind, scan_sel; int cp_n, cp_ch[3]; u32 cp_v[3]; u32 data[48]; u32 csr_read; u64 scans;
                 int vec, dctg; int vmode; int live[48]; u64 unknown[48];
                 i64 ic_until; int ic_ch; u32 ic_pend, ic_esr0, ic_esr_read; u64 ics; } adc_t;   /* AD1 interrupt conversion (TJB) */
typedef struct { int present; int phase; int k; u64 frames, words, underruns, ignored; i64 frame_start, last, period, word, lead, trail;
                 int n; u32 data[64]; i64 frame_rx; int on_frame; int wait_slave; u32 req_port; int req_bit; } master_t;
typedef struct { u32 base; u32 cr0, sptef, sprf, err; int has_txbuf, has_shift; u32 txbuf, shift, rxbuf; int tx_cond, rx_cond; u32 sr_read;
                 u64 tx_words; master_t ms; } sbi_t;
typedef struct { i64 t; u32 ident; uint8_t ext, rtr, dlc, data[8]; } canfr_t;
typedef struct { u32 ident; uint8_t ext; uint8_t outcome; } canrx_t;
typedef struct { i64 t; int j; uint8_t mb[16]; } cantx_t;
typedef struct { u32 base; u32 ctlr; int slp, mode; uint8_t mctl[64]; uint8_t mem[0x440], memw[0x440]; uint8_t regs[0x800], regsw[0x800];
                 i64 ts_origin; u64 oneshot; i64 txp[64]; int txp_n;
                 canfr_t *rx; int rx_n, rx_cap, rx_pos; canrx_t *rlog; int rlog_n, rlog_cap; cantx_t *tx; int tx_n, tx_cap; } can_t;
typedef struct { u32 addr_r; u32 mask; u32 fnbase; int has_fn; int fn_idx[16]; u32 pr, dr; int pin_kind[16]; i64 pin_val[16]; int pin_in[16]; i64 pin_in_val[16]; } port_t;
typedef struct { u64 steps; u32 pc; int kind; u32 a, b, c; } note_t;

typedef struct pm_s {
    cpu_t *c;
    preg_t reg[4096]; int nreg; hent_t rh[HSZ]; hent_t bh[HSZ]; hent_t mh[HSZ];
    /* clock mirror */
    i64 base_sys, base_cyc, cpu_div; u32 ccdr, pbcdr; i64 mtu_div, pba_div, pbb_div;
    /* error */
    int err, err_kind; char msg[256]; u32 acc_a; int acc_n, acc_w;
    /* INTC */
    uint8_t ir[512]; u32 icr[512]; uint8_t icr_set[512]; uint8_t level_type[512]; int lvl_ch[512], lvl_bit[512];
    u32 bcr, bnr; u32 sint[9]; u64 accepted[512]; int acc_order[512], nacc_order;
    int en_valid, en_n; int en_vec[512], en_lvl[512];
    /* MTU */
    mch_t ch[8]; u32 str01234, str67, sy01234; int syc_valid, syc[8]; int cev_valid, cev_n; i64 cev_off[8]; int cev_code[8];
    i64 cg_last, cg_origin; int tioc0a_level; i64 tioc_t0; u64 mtu_events[4];
    int adcsync; i64 tioc_eval_t;                                   /* TJB ADC sync (opt-in, 0 = off) */
    u64 mtu_epoch, cc_epoch; int cc_valid, cc_code; i64 cc_lo, cc_t; int pfs0_idx;
    /* DMAC */
    dch_t dch[8]; u32 dmst, dmicr, dmcsr; u64 dma_completions[8], dma_requests[256]; i64 dma_bcyc;
    /* CMT */
    u32 cmt_str[3], cmt_cr[6], cmt_cnt[6], cmt_cmse[6]; i64 cmt_t0[6], cmt_frac[6]; u64 cmt_fired[6];
    /* others */
    adc_t adc[2]; sbi_t sbi[4]; can_t can[6]; port_t port[16]; int nport; u64 ports_unknown; i64 can_frame_ticks;
    /* WDT mirror, budget */
    int wdt_valid; i64 wdt_deadline; int wdt_hit; int has_max; i64 max_sys;
    pm_pycb_t pycb; u64 c_reads; u64 n_loops, n_resched, n_access;
    note_t notes[256]; int nnotes;
    /* sensors */
    int sens_on; double *ang_t, *ang_v, *tq_t, *tq_v; int ang_n, tq_n; double ke, phase, a_res, F, start, V0, K, boot; int has_tmap;
    int use_torque, use_resolver; u64 n_res;
    /* CURRENT: PWM buffer transfer, motor electrical model, supply model (periph.py MTU.buf_sync / Motor / Supply) */
    i64 buf_pend;
    int mot_on; double mot_id, mot_iq; i64 mot_t; u64 mot_nint; double mot_ke, mot_phase;
    int mot_push; i64 push_t0; double push_th, push_w;
    double mR, mL, mLam, mG, mThOff; i64 mDtMax; u32 mMask;
    u32 mEnAddr;                    /* FAMILY_CURRENT (opt-in, pm_motor_enaddr): bridge-command cell; 0 = Clarity 0xFFF8891A (default) */
    int mot_ext; double mot_vext;   /* TJB_POWER (opt-in, pm_motor_ext): 0 = Clarity enable cell 0xFFF8891A & mMask + live/supply Vbus
                                       (default, unchanged); 1 = host says bridge off; 2 = host says on, gated by PD0-5 on MTU */
    int sup_on; double sup_v; i64 sup_t; double sup_ramp, sup_vmain, sup_pre, sup_tau[3];
    sci_t sci[4]; u32 sci_mask;  /* one bit per modeled SCI channel */
    /* Mazda CX-5 replay inputs (adc vmode 3), see mz_ad */
    double *mz_tt, *mz_tv, *mz_at, *mz_av; int mz_tn, mz_an;
    double mz_start, mz_V0, mz_K, mz_clock, mz_ke, mz_angle_start, mz_tq_k; int mz_res_amp;
} pm_t;

static void strict(pm_t *p, const char *fmt, ...) {
    if (p->err) return;
    p->err = 1; va_list ap; va_start(ap, fmt); vsnprintf(p->msg, sizeof p->msg, fmt, ap); va_end(ap);
}
static void note(pm_t *p, int kind, u32 a, u32 b, u32 c) {
    if (p->nnotes < 256) { note_t *n = &p->notes[p->nnotes++]; n->steps = p->c->steps; n->pc = p->c->pc; n->kind = kind; n->a = a; n->b = b; n->c = c; }
}
static inline i64 now_(pm_t *p) { return p->base_sys + ((i64)p->c->cycles - p->base_cyc) * p->cpu_div; }

static u32 store_get(pm_t *p, u32 a, u32 dflt) { int i = h_get(p->rh, a); if (i < 0 || !p->reg[i].written) return dflt; return p->reg[i].val; }
static u32 store_rd(pm_t *p, u32 a) {   /* other.get(a, reset_value(regdb[a])) ; 0 if not in regdb */
    int i = h_get(p->rh, a); if (i < 0) return 0; return p->reg[i].written ? p->reg[i].val : p->reg[i].reset;
}
static void store_set(pm_t *p, u32 a, u32 v) { int i = h_get(p->rh, a); if (i >= 0) { p->reg[i].val = v; p->reg[i].written = 1; } }

/* forward */
static void intc_request(pm_t *p, int vec);
static void dmac_periph_request(pm_t *p, int dctg, int ack);
static void adc_mtu_trigger(pm_t *p, adc_t *d, int name);
static u32 adc_value(pm_t *p, adc_t *d, int ch, int n);
static int mtu_tioc0a(pm_t *p);
static void pm_reschedule(pm_t *p);
static void intc_update(pm_t *p);
static int sbi_pg01(pm_t *p, int i);

/* ================================================================= INTC */
static int intc_pending(pm_t *p, int vec) {
    if (p->lvl_ch[vec] >= 0) { mch_t *c = &p->ch[p->lvl_ch[vec]]; int b = p->lvl_bit[vec]; return ((c->sr >> b) & 1) && ((c->ien >> b) & 1); }
    return p->ir[vec];
}
static void intc_request(pm_t *p, int vec) {
    if (p->level_type[vec]) { strict(p, "edge request on level-type vector %d", vec); return; }
    p->ir[vec] = 1;
}
static void intc_enabled(pm_t *p) {
    if (p->en_valid) return;
    p->en_n = 0;
    for (int v = 0; v < 512; v++) if (p->icr_set[v] && (p->icr[v] & 0x8000) && (p->icr[v] & 0xF)) { p->en_vec[p->en_n] = v; p->en_lvl[p->en_n] = p->icr[v] & 0xF; p->en_n++; }
    p->en_valid = 1;
}
static void intc_update(pm_t *p) {
    u32 bl = 0, bv = 0;
    for (int i = 8; i >= 1; i--) if (p->sint[i]) { bl = i; bv = 102 - i; break; }
    intc_enabled(p);
    for (int k = 0; k < p->en_n; k++) {
        int vec = p->en_vec[k]; u32 lvl = p->en_lvl[k];
        if (lvl > bl && (p->ir[vec] || (p->lvl_ch[vec] >= 0 && intc_pending(p, vec)))) { bl = lvl; bv = vec; }
    }
    p->c->irq_level = bl; p->c->irq_vec = bv;
}
static void intc_on_accept(pm_t *p, int vec) {
    if (vec < 0 || vec >= 512) return;
    if (!p->accepted[vec]) p->acc_order[p->nacc_order++] = vec;
    p->accepted[vec]++;
    if (vec >= 102 && !p->level_type[vec] && p->lvl_ch[vec] < 0) p->ir[vec] = 0;
}
static void intc_bank(pm_t *p) { u32 be = (p->bnr >> 14) & 3; p->c->bank_be = be; p->c->bank_bcr = p->bcr; p->c->bank_bove = (p->bnr >> 13) & 1; }
static u32 intc_read(pm_t *p, u32 a, int n) {
    if (a >= 0xFFFD9800u && a < 0xFFFD9978u) return intc_pending(p, a - 0xFFFD9800u + 102);
    if (a >= 0xFFFD999Au && a <= 0xFFFD9C88u) { int v = (a - 0xFFFD999Au) / 2 + 102; return p->icr_set[v] ? p->icr[v] : 0x8000; }
    if (a == 0xFFFD940Eu) return p->bcr;
    if (a == 0xFFFD9410u) return (p->bnr & 0xE000) | (p->c->bn & 0xF);
    if (a >= 0xFFFD9412u && a <= 0xFFFD9419u) return p->sint[a - 0xFFFD9412u + 1];
    return store_rd(p, a);
}
static void intc_write(pm_t *p, u32 a, int n, u32 v) {
    if (a >= 0xFFFD9800u && a < 0xFFFD9978u) {
        int vec = a - 0xFFFD9800u + 102;
        if (p->lvl_ch[vec] < 0 && !p->level_type[vec] && !(v & 1)) p->ir[vec] = 0;
    } else if (a >= 0xFFFD999Au && a <= 0xFFFD9C88u) {
        int vec = (a - 0xFFFD999Au) / 2 + 102; p->icr[vec] = v & 0x800F; p->icr_set[vec] = 1; p->en_valid = 0;
    } else if (a == 0xFFFD940Eu) { p->bcr = v & 0xFFFE; intc_bank(p); }
    else if (a == 0xFFFD9410u) { p->bnr = v & 0xE000; intc_bank(p); }
    else if (a >= 0xFFFD9412u && a <= 0xFFFD9419u) {
        int i = a - 0xFFFD9412u + 1;
        if (v == 1) p->sint[i] = p->sint[i] + 1 > 0xFF ? 0xFF : p->sint[i] + 1;
        else if (v == 0) p->sint[i] = p->sint[i] ? p->sint[i] - 1 : 0;
        else strict(p, "SINT%d write %#x (only 0/1 allowed, \xc2\xa7" "8.3.8)", i, v);
    } else store_set(p, a, v);
}

/* ================================================================= MTU */
static int mtu_psc(pm_t *p, mch_t *c, int ch) {
    static const int t0[8] = {1, 4, 16, 64, 0, 0, 0, 0}, t1[8] = {1, 4, 16, 64, 0, 0, 256, 0}, t2[8] = {1, 4, 16, 64, 0, 0, 0, 1024},
                     t3[8] = {0, 4, 16, 64, 256, 1024, 0, 0};
    const int *t = ch == 0 ? t0 : ch == 1 ? t1 : ch == 2 ? t2 : t3; int tp = c->cr & 7;
    if (!t[tp]) { strict(p, "MT%dCR TPSC=%d (external clock / cascade) not modeled", ch, tp); return 1; }
    return t[tp];
}
static i64 mtu_tick_len_raw(pm_t *p, int ch) {
    mch_t *c = &p->ch[ch];
    if (!(ch == 0 || ch == 1 || ch == 2) && (c->cr & 7) == 0) return p->pbb_div;
    return p->mtu_div * mtu_psc(p, c, ch);
}
static i64 mtu_period_raw(pm_t *p, int ch, int *clr);
/* SPEED: tick_len()/period() are pure functions of CR, GR and the clock dividers; cached until any MTU write, MTU
   invalidation or clock change. A computation that hits a strict stop is never cached (it re-raises every call). */
static inline i64 mtu_tick_len(pm_t *p, int ch) {
    mch_t *c = &p->ch[ch];
    if (c->tl_ok) return c->tl_c;
    i64 v = mtu_tick_len_raw(p, ch);
    if (!p->err) { c->tl_c = v; c->tl_ok = 1; }
    return v;
}
static inline i64 mtu_period(pm_t *p, int ch, int *clr) {
    mch_t *c = &p->ch[ch];
    if (c->P_ok) { *clr = c->clr_c; return c->P_c; }
    i64 v = mtu_period_raw(p, ch, clr);
    if (!p->err) { c->P_c = v; c->clr_c = *clr; c->P_ok = 1; }
    return v;
}
static void mtu_tlp_invalidate(pm_t *p) { for (int i = 0; i < 8; i++) { p->ch[i].tl_ok = 0; p->ch[i].P_ok = 0; } }
static i64 mtu_period_raw(pm_t *p, int ch, int *clr) {
    mch_t *c = &p->ch[ch]; int cclr = (c->cr >> 5) & 7;
    if (ch == 1 || ch == 2) cclr &= 3;
    int g = cclr == 1 ? 0 : cclr == 2 ? 1 : cclr == 5 ? 2 : cclr == 6 ? 3 : -1;
    if (cclr == 3 || cclr == 7) { strict(p, "MT%d CCLR=%d synchronous clearing not modeled", ch, cclr); *clr = -1; return 0x10000; }
    *clr = g;
    if (g < 0) return 0x10000;
    return (i64)c->gr[g] + 1;
}
static void mch_advance(pm_t *p, int ch, i64 now) {
    mch_t *c = &p->ch[ch];
    if (!c->running) { c->t0 = now; return; }
    i64 dt = now - c->t0; if (dt <= 0) return;
    i64 tl = mtu_tick_len(p, ch); i64 total = c->frac + dt, k;       /* total > 0 */
    if ((tl & (tl - 1)) == 0) { int sh = __builtin_ctzll((u64)tl); k = total >> sh; c->frac = total & (tl - 1); }
    else { k = fdiv(total, tl); c->frac = fmodp(total, tl); }
    c->t0 = now;
    if (k == 0) return;
    if (c->md & 0xF) { strict(p, "MT%dMD0 MD=%d (non-normal mode) not modeled", ch, c->md & 0xF); return; }
    int clr; i64 P = mtu_period(p, ch, &clr); i64 c0 = c->cnt;
    for (int bit = 0; bit < 4; bit++) {
        if (!((c->grmask >> bit) & 1)) continue;
        i64 v = c->gr[bit]; if (v >= P) continue;
        i64 d;
        if (c0 < P) { d = v - c0; if (d <= 0) d += P; }               /* == (v - c0) % P or P, for 0 <= c0, v < P */
        else { d = fmodp(v - c0, P); if (d == 0) d = P; }
        if (k >= d) c->sr |= 1u << bit;
    }
    if (clr < 0) { if (c0 + k > 0xFFFF) c->sr |= 0x10; }
    { i64 s = c0 + k; c->cnt = (u32)(s < P ? s : s % P); }           /* s >= 0 */
}
static i64 mch_next_event(pm_t *p, int ch, i64 now) {
    mch_t *c = &p->ch[ch];
    if (!c->running) return NONE_T;
    u32 en = c->ien & 0x1F; if (!en) return NONE_T;
    i64 tl = mtu_tick_len(p, ch); int clr; i64 P = mtu_period(p, ch, &clr); i64 best = NONE_T;
    for (int bit = 0; bit < 4; bit++) {
        if (!((c->grmask >> bit) & 1) || !((en >> bit) & 1) || ((c->sr >> bit) & 1)) continue;
        i64 v = c->gr[bit]; if (v >= P) continue;
        i64 d, c0 = c->cnt;
        if (c0 < P) { d = v - c0; if (d <= 0) d += P; } else { d = fmodp(v - c0, P); if (d == 0) d = P; }
        i64 t = now + d * tl - c->frac; best = imin(best, t);
    }
    if ((en & 0x10) && clr < 0 && !(c->sr & 0x10)) { i64 t = now + (0x10000 - (i64)c->cnt) * tl - c->frac; best = imin(best, t); }
    return best;
}
static void mtu_invalidate(pm_t *p) { p->cev_valid = 0; p->syc_valid = 0; p->mtu_epoch++; mtu_tlp_invalidate(p); }
static int mtu_cpwm(pm_t *p);
static int mtu_synced_compute(pm_t *p, int i) {
    mch_t *c = &p->ch[i];
    if (!p->ch[0].running || ((p->ch[0].cr >> 5) & 7) != 6) return 0;
    if (i == 3 || i == 4) { u32 cclr = (c->cr >> 5) & 7;   /* CURRENT: CCLR=000 in complementary PWM keeps the carrier law */
        return (cclr == 3 || (cclr == 0 && mtu_cpwm(p))) && ((p->sy01234 >> (i == 3 ? 6 : 7)) & 1) && (p->sy01234 & 1); }
    if (i == 6) return ((c->cr >> 5) & 7) == 3 && (store_get(p, 0xFFFF9250u, 0) & 0x10) != 0;
    if (i == 2) return ((c->cr >> 5) & 3) == 3 && ((p->sy01234 >> 2) & 1) && (p->sy01234 & 1);   /* TJB: MT2 sync-cleared by MT0 */
    return 0;
}
static int mtu_synced(pm_t *p, int i) {
    if (!p->syc_valid) { for (int j = 0; j < 8; j++) p->syc[j] = p->ch[j].valid ? mtu_synced_compute(p, j) : 0; p->syc_valid = 1; }
    return p->syc[i];
}
static i64 mtu_period0(pm_t *p) { return ((i64)p->ch[0].gr[3] + 1) * mtu_tick_len(p, 0); }
static i64 mtu_last_clear(pm_t *p, i64 t) {
    mch_t *c0 = &p->ch[0];
    i64 anchor = c0->t0 - ((i64)c0->cnt * mtu_tick_len(p, 0) + c0->frac);
    i64 P = mtu_period0(p);
    return anchor + fdiv(t - anchor, P) * P;
}
static int mtu_cpwm(pm_t *p) { u32 m = p->ch[3].md & 0xF; return m >= 0xD && m <= 0xF; }
static u32 mtu_cnt_synced(pm_t *p, int i, i64 now) {
    i64 ph = now - mtu_last_clear(p, now);
    i64 tl = mtu_tick_len(p, i); i64 k = fdiv(ph, tl);
    if ((i == 3 || i == 4) && mtu_cpwm(p)) {
        i64 tcdr = store_get(p, 0xFFFF8214u, 0xFFFF);
        i64 u = k <= tcdr ? k : imax(0, 2 * tcdr - k);
        return (u32)((u + (i == 3 ? (i64)store_get(p, 0xFFFF8216u, 0) : 0)) & 0xFFFF);
    }
    if ((i == 3 || i == 4) && (p->ch[i].md & 0xF)) { strict(p, "MT%d synchronous clearing in MD=%#x not modeled", i, p->ch[i].md & 0xF); return 0; }
    return (u32)(k & 0xFFFF);
}
static void mtu_cev_compute(pm_t *p) {
    i64 off[8]; int code[8]; int n = 0;
    i64 P = mtu_period0(p);
    if (mtu_synced(p, 4) && mtu_synced(p, 3) && mtu_cpwm(p)) {
        i64 tl = mtu_tick_len(p, 4); i64 tcdr = store_get(p, 0xFFFF8214u, 0xFFFF);
        u32 adsr = store_get(p, 0xFFFF8240u, 0);
        i64 sea = store_get(p, 0xFFFF8244u, 0xFFFF), seb = store_get(p, 0xFFFF8246u, 0xFFFF);
        if (adsr & 0x0F) strict(p, "MT4ADSRCR interrupt-skipping link bits not modeled");
        i64 ck[4]; int cn[4]; int nc = 0;
        if ((adsr & 0x80) && sea <= tcdr) { ck[nc] = sea; cn[nc++] = TRG4AN; }
        if ((adsr & 0x40) && sea <= tcdr) { ck[nc] = 2 * tcdr - sea; cn[nc++] = TRG4AN; }
        if ((adsr & 0x20) && seb <= tcdr) { ck[nc] = seb; cn[nc++] = TRG4BN; }
        if ((adsr & 0x10) && seb <= tcdr) { ck[nc] = 2 * tcdr - seb; cn[nc++] = TRG4BN; }
        for (int q = 0; q < nc; q++) { i64 o = ck[q] * tl; if (o < P) { off[n] = o; code[n++] = cn[q]; } }
        if ((p->ch[3].ien & 1) || (p->ch[4].ien & 0x10)) strict(p, "complementary-PWM TGIA3/TCIV4 interrupts enabled: not modeled");
    }
    if (mtu_synced(p, 2) && !(p->ch[2].md & 0xF)) {
        mch_t *c2 = &p->ch[2]; i64 tl2 = mtu_tick_len(p, 2);
        i64 o = (i64)c2->gr[0] * tl2 + tl2;
        if ((c2->ien & 0x80) && o < P) { off[n] = o; code[n++] = TRGA2N; }
        if (c2->ien & 0x1F) strict(p, "MT2 TGI interrupts in synchronous mode not modeled");
    }
    if (mtu_synced(p, 6) && !(p->ch[6].md & 0xF)) {
        mch_t *c6 = &p->ch[6]; i64 tl6 = mtu_tick_len(p, 6);
        i64 o = (i64)c6->gr[0] * tl6 + tl6;
        if ((c6->ien & 0x80) && o < P) { off[n] = o; code[n++] = TRGA6N; }
        if (c6->ien & 0x1F) strict(p, "MT6 TGI interrupts in synchronous mode not modeled");
    }
    for (int i = 1; i < n; i++) {                      /* sorted((off, ("ad", name))): stable insertion sort by (off, name) */
        i64 o = off[i]; int cd = code[i]; int j = i - 1;
        while (j >= 0 && (off[j] > o || (off[j] == o && code[j] > cd))) { off[j + 1] = off[j]; code[j + 1] = code[j]; j--; }
        off[j + 1] = o; code[j + 1] = cd;
    }
    p->cev_n = n; memcpy(p->cev_off, off, sizeof(i64) * n); memcpy(p->cev_code, code, sizeof(int) * n); p->cev_valid = 1;
}
static void mtu_cev(pm_t *p) { if (!p->cev_valid) mtu_cev_compute(p); }
static int mtu_next_carrier_raw(pm_t *p, i64 after, i64 *tout);
/* SPEED: the carrier events form the fixed set E = {anchor + j*P + off}; the MT0 anchor is invariant mod P under
   advance, and E changes only through an MTU write / invalidation (epoch) or cg_origin. _next_carrier(after) is the
   first element of E above `after`, so for after in [lo, t) it equals the value computed at lo. */
static int mtu_next_carrier(pm_t *p, i64 after, i64 *tout) {
    if (p->cc_valid && p->cc_epoch == p->mtu_epoch && p->cev_valid && after >= p->cc_lo && after < p->cc_t
        && p->cc_lo >= p->cg_origin) { *tout = p->cc_t; return p->cc_code; }
    int code = mtu_next_carrier_raw(p, after, tout);
    if (code && !p->err && after >= p->cg_origin) { p->cc_valid = 1; p->cc_epoch = p->mtu_epoch; p->cc_lo = after; p->cc_t = *tout; p->cc_code = code; }
    else p->cc_valid = 0;
    return code;
}
static int mtu_next_carrier_raw(pm_t *p, i64 after, i64 *tout) {   /* returns code or 0 */
    i64 P = mtu_period0(p);
    i64 base = after >= p->cg_origin ? mtu_last_clear(p, after) : p->cg_origin;
    i64 bt = 0; int bc = 0;
    for (int k = 0; k < 2; k++) {
        i64 b = base + k * P;
        for (int q = 0; q < p->cev_n; q++) { i64 t = b + p->cev_off[q]; if (t > after && (!bc || t < bt)) { bt = t; bc = p->cev_code[q]; } }
        if (bc) { *tout = bt; return bc; }
    }
    return 0;
}
static void mtu_fire(pm_t *p, int code) {
    p->mtu_events[code]++;
    adc_mtu_trigger(p, &p->adc[0], code); adc_mtu_trigger(p, &p->adc[1], code);
}
static int mtu_any_synced(pm_t *p) { return mtu_synced(p, 2) || mtu_synced(p, 3) || mtu_synced(p, 4) || mtu_synced(p, 6); }
static void mtu_advance(pm_t *p, i64 now) {
    static const int order[7] = {0, 1, 2, 3, 4, 6, 7};
    for (int q = 0; q < 7; q++) {
        int i = order[q];
        if ((i == 2 || i == 3 || i == 4 || i == 6) && mtu_synced(p, i)) continue;
        mch_advance(p, i, now);
    }
    if (p->ch[0].running && mtu_any_synced(p)) {
        mtu_cev(p);
        if (p->cev_n) {
            i64 t = p->cg_last;
            for (;;) {
                i64 tn; int code = mtu_next_carrier(p, t, &tn);
                if (!code || tn > now) break;
                t = tn; mtu_fire(p, code);
                if (p->err) break;
            }
            p->cg_last = now;
        }
    }
}
static i64 mtu_next_event(pm_t *p) {
    static const int order[7] = {0, 1, 2, 3, 4, 6, 7};
    i64 now = now_(p), best = NONE_T;
    for (int q = 0; q < 7; q++) {
        int i = order[q];
        if ((i == 2 || i == 3 || i == 4 || i == 6) && mtu_synced(p, i)) continue;
        best = imin(best, mch_next_event(p, i, now));
    }
    if (p->ch[0].running && mtu_any_synced(p)) {
        mtu_cev(p);
        if (p->cev_n) { i64 tn; if (mtu_next_carrier(p, imax(now, p->cg_last), &tn)) best = imin(best, tn); }
    }
    return best;
}
static int mtu_tioc0a(pm_t *p) {
    u32 ioa = store_get(p, 0xFFFF8302u, 0) & 0xF;
    if (ioa == 0 || ioa == 4 || (ioa & 8)) return p->tioc0a_level;
    mch_t *c0 = &p->ch[0];
    if (!c0->running) return p->tioc0a_level;
    if (p->adcsync) {                    /* TJB ADC sync (a): exact TGRA compare-match count since the IOCR write */
        i64 now = now_(p); mch_advance(p, 0, now);
        i64 t = p->tioc_eval_t >= 0 ? p->tioc_eval_t : now;      /* only reached with adcsync on */
        i64 tl = mtu_tick_len(p, 0); i64 P = ((i64)c0->gr[3] + 1) * tl; i64 g = (i64)c0->gr[0];
        i64 anchor = mtu_last_clear(p, now);                 /* any clear instant; matches at anchor + k*P + (g+1)*tl */
        i64 off = (g + 1) * tl;
        i64 m_t = fdiv(t - anchor - off, P), m_0 = fdiv(p->tioc_t0 - anchor - off, P);   /* index of last match <= time */
        i64 matches = m_t - m_0;
        int init = (ioa & 4) ? 1 : 0;
        if (matches <= 0) return init;
        int mode = ioa & 3;
        return mode == 1 ? 0 : mode == 2 ? 1 : init ^ (int)(matches & 1);
    }
    i64 now = now_(p); mch_advance(p, 0, now);
    i64 tl = mtu_tick_len(p, 0); i64 P = (i64)c0->gr[3] + 1; i64 g = c0->gr[0];
    i64 n = fdiv(now - p->tioc_t0, P * tl);
    i64 last = mtu_last_clear(p, now); i64 within = fdiv(now - last, tl);
    i64 matches = n + (within > g ? 1 : 0);
    int init = (ioa & 4) ? 1 : 0;
    if (matches == 0) return init;
    int mode = ioa & 3;
    return mode == 1 ? 0 : mode == 2 ? 1 : init ^ (int)(matches & 1);
}
static void mtu_set_run(pm_t *p) {
    i64 now = now_(p); mtu_invalidate(p);
    if (!p->ch[0].running && (p->str01234 & 1)) { p->cg_last = now; p->cg_origin = now; }
    static const int a1[5][2] = {{0, 0}, {1, 1}, {2, 2}, {3, 6}, {4, 7}}, a2[2][2] = {{6, 6}, {7, 7}};
    for (int q = 0; q < 7; q++) {
        int i = q < 5 ? a1[q][0] : a2[q - 5][0], bit = q < 5 ? a1[q][1] : a2[q - 5][1];
        u32 sreg = q < 5 ? p->str01234 : p->str67;
        mch_t *c = &p->ch[i]; int r = (sreg >> bit) & 1;
        if (r != c->running) {
            mch_advance(p, i, now); c->running = r; c->t0 = now; c->frac = 0;
            if (r && !mtu_synced(p, i)) { int clr; mtu_tick_len(p, i); mtu_period(p, i, &clr); }
        }
    }
}
static void mtu_adv_now(pm_t *p) { mtu_advance(p, now_(p)); }
/* CURRENT: complementary-PWM buffer transfer at the crest (periph.py MTU.buf_sync) */
static void motor_integrate(pm_t *p, i64 t1);
static i64 mtu_crest_after(pm_t *p, i64 t) {
    i64 tcdr = store_get(p, 0xFFFF8214u, 0xFFFF);
    i64 c = mtu_last_clear(p, t) + tcdr * mtu_tick_len(p, 4);
    if (c <= t) c += mtu_period0(p);
    return c;
}
static void mtu_buf_sync(pm_t *p, i64 now) {
    if (p->buf_pend < 0) return;
    i64 c = mtu_crest_after(p, p->buf_pend);
    if (c > now) return;
    motor_integrate(p, c);
    p->ch[3].gr[1] = p->ch[3].gr[3]; p->ch[4].gr[0] = p->ch[4].gr[2]; p->ch[4].gr[1] = p->ch[4].gr[3];
    p->buf_pend = -1;
}
static int mtu_buf_active(pm_t *p) { return p->ch[0].running && mtu_synced(p, 3) && mtu_synced(p, 4) && mtu_cpwm(p); }
static u32 mtu_read(pm_t *p, u32 a, int n) {
    mtu_adv_now(p);
    if (a == 0xFFFF8280u) return p->str01234;
    if (a == 0xFFFF9280u) return p->str67;
    int m = h_get(p->mh, a);
    if (m >= 0) {
        int ch = m >> 4, f = m & 15; mch_t *c = &p->ch[ch];
        switch (f) {
        case 0: return c->cr;
        case 1: return c->md;
        case 2: return c->ien;
        case 3: c->sr_read = c->sr; return c->sr;
        case 4: return mtu_synced(p, ch) ? mtu_cnt_synced(p, ch, now_(p)) : c->cnt;
        default: if (ch == 3 || ch == 4) mtu_buf_sync(p, now_(p)); return c->gr[f - 5];
        }
    }
    if (a == 0xFFFF8281u) return p->sy01234;
    if (a == 0xFFFF8282u) return 0;
    return store_rd(p, a);
}
static void mtu_write(pm_t *p, u32 a, int n, u32 v) {
    mtu_adv_now(p); mtu_invalidate(p);
    if (a == 0xFFFF8280u) { p->str01234 = v & 0xC7; mtu_set_run(p); return; }
    if (a == 0xFFFF9280u) { p->str67 = v & 0xC0; mtu_set_run(p); return; }
    if (a == 0xFFFF8281u) { p->sy01234 = v & 0xC7; mtu_invalidate(p); return; }
    if (a == 0xFFFF8282u) {
        static const int m01234[5][2] = {{7, 0}, {6, 1}, {5, 2}, {4, 6}, {3, 7}}, m67[2][2] = {{1, 6}, {0, 7}};
        for (int q = 0; q < 5; q++) if ((v >> m01234[q][0]) & 1) p->str01234 |= 1u << m01234[q][1];
        for (int q = 0; q < 2; q++) if ((v >> m67[q][0]) & 1) p->str67 |= 1u << m67[q][1];
        note(p, 1, v, p->str01234, p->str67);
        mtu_set_run(p); mtu_invalidate(p); return;
    }
    if (a == 0xFFFF8302u) { store_set(p, a, v); u32 ioa = v & 0xF; p->tioc0a_level = (ioa & 4) ? 1 : 0; p->tioc_t0 = now_(p); mtu_invalidate(p); return; }
    int m = h_get(p->mh, a);
    if (m >= 0) {
        int ch = m >> 4, f = m & 15; mch_t *c = &p->ch[ch];
        switch (f) {
        case 0: c->cr = v & ((ch == 1 || ch == 2) ? 0x7F : 0xFF); break;
        case 1: c->md = v; break;
        case 2: c->ien = v; break;
        case 3: { u32 rd_ = c->sr_read; u32 clr = (~v) & rd_ & 0x3F; c->sr &= ~clr; break; }
        case 4: c->cnt = v & 0xFFFF; c->frac = 0; break;
        default:
            if (ch == 3 || ch == 4) {
                i64 now = now_(p); mtu_buf_sync(p, now); int g = f - 5;
                if (((ch == 3 && g == 3) || (ch == 4 && (g == 2 || g == 3))) && p->buf_pend < 0 && mtu_buf_active(p)) p->buf_pend = now;
            }
            c->gr[f - 5] = v & 0xFFFF;
        }
        mtu_invalidate(p);
        return;
    }
    store_set(p, a, v);
    mtu_invalidate(p);
}

/* ================================================================= DMAC */
static int dma_unit(pm_t *p, dch_t *c) {
    int u = (c->md >> 16) & 7;
    if (u == 0) return 1; if (u == 1) return 2; if (u == 2) return 4;
    strict(p, "DMA unit size code %d", u); return 1;
}
static int dma_request_present(pm_t *p, dch_t *c) {
    if (((c->cr0 >> 16) & 3) == 3) return 0;                  /* periph_level is empty in every configuration */
    return (c->cr1 & 0x00010000) != 0;
}
static void dmac_schedule(pm_t *p) {
    if (!p->dmst) return;
    i64 now = now_(p);
    for (int i = 0; i < 8; i++) {
        dch_t *c = &p->dch[i];
        if (c->busy_until >= 0 || !(c->cr1 & 0x01000000)) continue;
        if (!dma_request_present(p, c)) continue;
        int strg = (c->cr0 >> 16) & 3;
        if (strg == 0 || strg == 2) c->cr1 &= ~0x00010000u;
        if (strg == 2 && c->ack) { c->pending_ack = c->ack; c->ack = 0; }
        i64 cnt = c->cnt ? c->cnt : (1 << 26);
        int unit = dma_unit(p, c); i64 nbytes;
        if (((c->cr0 >> 24) & 3) == 0) { i64 ops = (i64)1 << ((c->md >> 24) & 0xF); nbytes = imin(cnt, ops * unit); }
        else nbytes = cnt;
        i64 units = nbytes / unit;
        i64 bcyc = ((c->cr0 >> 28) & 3) == 0 ? p->dma_bcyc : 2;
        i64 bus_div = (i64)1 << ((p->ccdr >> 4) & 3);
        c->pending = nbytes;
        c->busy_until = now + imax(1, units * bcyc * bus_div);
    }
}
static void dmac_periph_request(pm_t *p, int dctg, int ack) {
    for (int i = 0; i < 8; i++) {
        dch_t *c = &p->dch[i];
        if (((c->cr0 >> 16) & 3) == 2 && (int)(c->cr0 & 0xFF) == dctg) { c->req_latched = 1; c->cr1 |= 0x00010000; c->ack = ack; }
    }
    p->dma_requests[dctg & 255]++;
    dmac_schedule(p);
}
static u32 dma_step(pm_t *p, u32 a, int mode, int unit) {
    switch (mode) { case 0: return a; case 1: return a + unit; case 2: return a - unit; case 3: return a + unit; }
    strict(p, "DMA address mode %d", mode); return a;
}
static void dmac_complete(pm_t *p, int i) {
    dch_t *c = &p->dch[i];
    i64 nbytes = c->pending; int unit = dma_unit(p, c);
    int sad = (c->md >> 12) & 7, dad = (c->md >> 8) & 7;
    u32 src = c->sa, dst = c->da;
    int fcu = src >= 0x00402000u && src < 0x00404000u && dst >= 0x80FF8000u && dst < 0x80FFA000u;
    if (fcu) {
        src += (sad == 1 || sad == 3) ? (u32)nbytes : 0; dst += (dad == 1 || dad == 3) ? (u32)nbytes : 0;
    } else {
        cpu_t *cp = p->c;
        for (i64 k = 0; k < nbytes / unit; k++) {
            u32 v = sh2a_read(cp, src, unit);
            if (v == 0xDEADBEEFu && unit == 4) { strict(p, "DMA%d read of unmapped %#x", i, src); return; }
            if (sh2a_write(cp, dst, unit, v)) { strict(p, "DMA%d write to unmapped/ROM %#x", i, dst); return; }
            src = dma_step(p, src, sad, unit); dst = dma_step(p, dst, dad, unit);
        }
    }
    if (sad == 3) src = c->sa;
    if (dad == 3) dst = c->da;
    c->sa = src; c->da = dst;
    c->cnt = (u32)((c->cnt - nbytes) & 0x03FFFFFF);
    c->busy_until = -1; c->pending = -1;
    if (c->pending_ack) { int ack = c->pending_ack; if (ack == 1 || ack == 2) { adc_t *ad = &p->adc[ack - 1]; ad->adf = 0;
            for (int q = 0; q < ad->cp_n; q++) ad->data[ad->cp_ch[q]] = ad->cp_v[q]; ad->cp_n = 0; } c->pending_ack = 0; }
    if (c->cnt == 0) {
        p->dma_completions[i]++;
        p->dmcsr |= 1u << (15 - i);
        if (p->dmicr & (1u << (15 - i))) intc_request(p, 102 + i);
        if (c->cr1 & 0x100) c->cr1 &= ~0x01000000u;
        if (c->cr0 & 0x200) c->sa = c->sar;
        if (c->cr0 & 0x100) c->da = c->dar;
        if (c->cr0 & 0x400) c->cnt = c->cntr;
    }
}
static void dmac_advance(pm_t *p, i64 now) {
    for (;;) {
        int best = -1;
        for (int i = 0; i < 8; i++) { i64 b = p->dch[i].busy_until; if (b >= 0 && b <= now && (best < 0 || b < p->dch[best].busy_until)) best = i; }
        if (best < 0) break;
        dmac_complete(p, best); if (p->err) return;
        dmac_schedule(p);
    }
}
static i64 dmac_next_event(pm_t *p) {
    i64 best = NONE_T;
    for (int i = 0; i < 8; i++) if (p->dch[i].busy_until >= 0) best = imin(best, p->dch[i].busy_until);
    return best;
}
static int dma_field(u32 a, int *ch) {   /* field codes: 0 sa 1 da 2 cnt 3 md 4 sar 5 dar 6 cntr 7 cr0 8 cr1 ; -1 none */
    u32 o = a - 0xFF460000u;
    if (o < 0x80) { *ch = o / 16; switch (o % 16) { case 0: return 0; case 4: return 1; case 8: return 2; case 0xC: return 3; } return -1; }
    if (o >= 0x200 && o < 0x280) { *ch = (o - 0x200) / 16; switch ((o - 0x200) % 16) { case 0: return 4; case 4: return 5; case 8: return 6; } return -1; }
    if (o >= 0x400 && o < 0x440) { *ch = (o - 0x400) / 8; switch ((o - 0x400) % 8) { case 0: return 7; case 4: return 8; } return -1; }
    return -1;
}
static u32 dmac_read(pm_t *p, u32 a, int n) {
    dmac_advance(p, now_(p));
    if (a == 0xFF460501u) return p->dmst;
    if (a == 0xFF460508u) return p->dmicr;
    if (a == 0xFF460514u) return p->dmcsr;
    if (a == 0xFF460518u) { u32 s = 0; for (int i = 0; i < 8; i++) if (p->dch[i].busy_until >= 0) s += 1u << (15 - i); return s; }
    int ch; int f = dma_field(a, &ch);
    if (f < 0) return store_rd(p, a);
    dch_t *c = &p->dch[ch];
    switch (f) {
    case 0: return c->sa; case 1: return c->da; case 2: return c->cnt; case 3: return c->md; case 4: return c->sar; case 5: return c->dar;
    case 6: return c->cntr; case 7: return c->cr0;
    default: { u32 v = c->cr1 & 0x01000100; if (dma_request_present(p, c)) v |= 0x00010000; return v; }
    }
}
static void dmac_write(pm_t *p, u32 a, int n, u32 v) {
    dmac_advance(p, now_(p));
    if (a == 0xFF460501u) p->dmst = v & 1;
    else if (a == 0xFF460508u) p->dmicr = v & 0xFF00;
    else if (a == 0xFF460514u) p->dmcsr &= ~(v & 0xFF00);
    else if (a == 0xFF460518u) { }
    else {
        int ch; int f = dma_field(a, &ch);
        if (f < 0) { store_set(p, a, v); return; }
        dch_t *c = &p->dch[ch];
        switch (f) {
        case 8:
            if (v & 1) { c->busy_until = -1; c->pending = -1; }
            c->cr1 = v & 0x01010100;
            if (!(v & 0x00010000)) c->req_latched = 0;
            break;
        case 0: c->sa = v; break; case 1: c->da = v; break; case 4: c->sar = v; break; case 5: c->dar = v; break;
        case 2: c->cnt = v & 0x03FFFFFF; break; case 6: c->cntr = v & 0x03FFFFFF; break;
        case 3: c->md = v; break; case 7: c->cr0 = v; break;
        }
    }
    dmac_schedule(p);
}

/* ================================================================= CMT */
static int cmt_running(pm_t *p, int i) { return (p->cmt_str[i / 2] >> (i % 2)) & 1; }
static i64 cmt_tick_len(pm_t *p, int i) {
    if (p->cmt_cr[i] & 4) { strict(p, "CMT%d LOCO count source not modeled", i); return 8; }
    static const int div[4] = {8, 32, 128, 512};
    return p->pba_div * div[p->cmt_cr[i] & 3];
}
static void cmt_adv(pm_t *p, int i, i64 now) {
    if (!cmt_running(p, i)) { p->cmt_t0[i] = now; return; }
    i64 dt = now - p->cmt_t0[i]; if (dt <= 0) return;
    i64 tl = cmt_tick_len(p, i); i64 tot = p->cmt_frac[i] + dt; i64 k = fdiv(tot, tl);
    p->cmt_frac[i] = fmodp(tot, tl); p->cmt_t0[i] = now;
    if (k == 0) return;
    i64 P = (i64)p->cmt_cmse[i] + 1; i64 c = p->cmt_cnt[i];
    i64 d = (c <= (i64)p->cmt_cmse[i]) ? (P - c) : (0x10000 - c + P);
    i64 n = 0;
    if (k >= d) n = 1 + fdiv(k - d, P);
    if (n) {
        p->cmt_cnt[i] = (u32)fmodp(k - d, P);
        p->cmt_fired[i] += n;
        if (p->cmt_cr[i] & 0x40) intc_request(p, 142 + i);
        dmac_periph_request(p, 1 + i, 0);
    } else p->cmt_cnt[i] = (u32)((c + k) & 0xFFFF);
}
static void cmt_advance(pm_t *p, i64 now) { for (int i = 0; i < 6; i++) cmt_adv(p, i, now); }
static i64 cmt_next_event(pm_t *p) {
    i64 now = now_(p), best = NONE_T;
    for (int i = 0; i < 6; i++) {
        if (!cmt_running(p, i)) continue;
        i64 P = (i64)p->cmt_cmse[i] + 1, c = p->cmt_cnt[i];
        i64 d = (c <= (i64)p->cmt_cmse[i]) ? (P - c) : (0x10000 - c + P);
        best = imin(best, now + d * cmt_tick_len(p, i) - p->cmt_frac[i]);
    }
    return best;
}
static int cmt_decode(pm_t *p, u32 a, int *idx) {   /* 0 str, 1 cr, 2 cnt, 3 cmse */
    u32 o = a - 0xFFFEC000u, u = o / 16, r = o % 16;
    if (r == 0) { *idx = u; return 0; }
    *idx = 2 * u + (r < 8 ? 0 : 1);
    switch (r) { case 2: case 8: return 1; case 4: case 0xA: return 2; case 6: case 0xC: return 3; }
    strict(p, "CMT register offset %#x not decodable", o); return -1;
}
static u32 cmt_read(pm_t *p, u32 a, int n) {
    cmt_advance(p, now_(p));
    int i; int f = cmt_decode(p, a, &i);
    switch (f) { case 0: return p->cmt_str[i]; case 1: return p->cmt_cr[i]; case 2: return p->cmt_cnt[i]; case 3: return p->cmt_cmse[i]; }
    return 0;
}
static void cmt_write(pm_t *p, u32 a, int n, u32 v) {
    cmt_advance(p, now_(p));
    int i; int f = cmt_decode(p, a, &i);
    if (f == 0) { i64 now = now_(p); for (int ch = 2 * i; ch <= 2 * i + 1; ch++) { p->cmt_t0[ch] = now; p->cmt_frac[ch] = 0; } p->cmt_str[i] = v & 3; }
    else if (f == 1) p->cmt_cr[i] = v & 0x47;
    else if (f == 2) { p->cmt_cnt[i] = v & 0xFFFF; p->cmt_frac[i] = 0; }
    else if (f == 3) p->cmt_cmse[i] = v & 0xFFFF;
}

/* ================================================================= sensors (replay; sensors.Sensors.ad0/ad1) */
static double series_at(const double *ts, const double *vs, int n, double t) {
    int lo = 0, hi = n;                                   /* bisect_right */
    while (lo < hi) { int mid = (lo + hi) / 2; if (t < ts[mid]) hi = mid; else lo = mid + 1; }
    int i = lo;
    if (i <= 0) return vs[0];
    if (i >= n) return vs[n - 1];
    double t0 = ts[i - 1], t1 = ts[i], v0 = vs[i - 1], v1 = vs[i];
    return t1 > t0 ? v0 + (v1 - v0) * (t - t0) / (t1 - t0) : v1;
}
static double sens_tlog(pm_t *p, i64 now) {
    double tv = (double)now / p->F;
    if (p->has_tmap) return p->start + (tv - p->V0) / p->K;
    return tv - p->boot + p->start;
}
static i64 sens_T(pm_t *p, i64 now) { double x = series_at(p->tq_t, p->tq_v, p->tq_n, sens_tlog(p, now)); return (i64)rint(x * 16 / 31); }
static int sens_ad(pm_t *p, int unit, int ch, i64 now, i64 *out) {
    static const double degToRad = M_PI / 180.0;
    if (unit == 0) {
        if ((ch == 3 || ch == 4) && p->use_resolver) {
            int L = mtu_tioc0a(p) ? 1 : -1;
            double th = (p->ke * series_at(p->ang_t, p->ang_v, p->ang_n, sens_tlog(p, now)) + p->phase) * degToRad;
            p->n_res++;
            double v = p->a_res * (ch == 3 ? sin(th) : cos(th));
            i64 r = (i64)rint(32768.0 + (double)L * v);
            *out = imax(0, imin(0xFFF0, r)); return 1;
        }
        if (ch == 5 && p->use_torque) { i64 T = sens_T(p, now); *out = 0x8000 + 16 * fdiv(T + 1, 2); return 1; }
        return 0;
    }
    if (ch == 5 && p->use_torque) { i64 T = sens_T(p, now); *out = 0x8000 - 16 * fdiv(T, 2); return 1; }
    return 0;
}
/* sensors.MazdaSensors.ad0/ad1, same arithmetic in the same order (rint = Python's round) */
static double mz_log(pm_t *p, i64 now) {
    double t = p->mz_start + ((double)now / p->mz_clock - p->mz_V0) / p->mz_K;
    return t > p->mz_start ? t : p->mz_start;
}
static int mz_ad(pm_t *p, int unit, int ch, i64 now, i64 *out) {
    if (unit == 0) {
        if (!p->mz_tn || (ch != 3 && ch != 5)) return 0;
        i64 d = 16 * (i64)rint(series_at(p->mz_tt, p->mz_tv, p->mz_tn, mz_log(p, now)) * p->mz_tq_k / 16);
        *out = imax(0, imin(0xFFF0, 0x8000 + (ch == 5 ? d : -d))); return 1;
    }
    if (!p->mz_an || (ch != 4 && ch != 5)) return 0;
    double angle = series_at(p->mz_at, p->mz_av, p->mz_an, mz_log(p, now)) - p->mz_angle_start;
    double theta = (180.0 + p->mz_ke * angle) * (M_PI / 180.0);
    int exc = (mtu_tioc0a(p) ? 1 : -1) * p->mz_res_amp;
    *out = (i64)rint(32768.0 + (double)exc * (ch == 4 ? sin(theta) : cos(theta))); return 1;
}

/* ================================================================= CURRENT: motor electrical model + supply (periph.py Motor/Supply) */
#define MOT_F 80000000.0
static const double TWO_PI_3 = 2.0 * 3.141592653589793 / 3.0, DEGR = 3.141592653589793 / 180.0;
static u32 ram16(pm_t *p, u32 a) { return sh2a_read(p->c, a, 2); }
static u32 mot_en_cell(pm_t *p) { return p->mEnAddr ? p->mEnAddr : 0xFFF8891Au; }
static void motor_angle(pm_t *p, i64 t, double *th, double *w) {
    if (p->mot_push) { *th = p->push_th + p->push_w * ((double)(t - p->push_t0) / MOT_F); *w = p->push_w; return; }
    if (p->sens_on && p->use_resolver) {
        double tl = sens_tlog(p, t); const double *ts = p->ang_t, *vs = p->ang_v; int n = p->ang_n;
        int lo = 0, hi = n;
        while (lo < hi) { int mid = (lo + hi) / 2; if (tl < ts[mid]) hi = mid; else lo = mid + 1; }
        int i = lo;
        if (i <= 0) { *th = vs[0]; *w = 0.0; return; }
        if (i >= n) { *th = vs[n - 1]; *w = 0.0; return; }
        double t0 = ts[i - 1], t1 = ts[i], v0 = vs[i - 1], v1 = vs[i], sl, thv;
        if (t1 > t0) { sl = (v1 - v0) / (t1 - t0); thv = v0 + (v1 - v0) * (tl - t0) / (t1 - t0); }
        else { sl = 0.0; thv = v1; }
        if (p->has_tmap) sl = sl / p->K;
        *th = thv; *w = sl; return;
    }
    *th = 0.0; *w = 0.0;
}
static double supply_ramp(pm_t *p, i64 t) { double x = ((double)t / MOT_F) / p->sup_ramp; return x >= 1.0 ? 1.0 : x; }
static double supply_vbridge(pm_t *p, i64 t) {
    if (t > p->sup_t) {
        u32 c = ram16(p, mot_en_cell(p));
        double vm = p->sup_vmain * supply_ramp(p, t), tgt, tau;
        if ((c & 0x18) == 0x18) { tgt = vm; tau = p->sup_tau[0]; }
        else if (c & 0x04) { tgt = vm * p->sup_pre; tau = p->sup_tau[1]; }
        else { tgt = 0.0; tau = p->sup_tau[2]; }
        p->sup_v = tgt + (p->sup_v - tgt) * exp(-((double)(t - p->sup_t) / MOT_F) / tau);
        p->sup_t = t;
    }
    return p->sup_v;
}
static double motor_vbus(pm_t *p, i64 t) {
    if (p->mot_ext) return p->mot_vext;
    if (p->sup_on) return supply_vbridge(p, t);
    return (double)p->adc[1].live[16] * 30.0 / 65536.0;
}
static int motor_gates_mtu(pm_t *p) {          /* TJB_POWER: gate lines PD0-PD5 assigned to MTU3/4 (PDnS = 0x12, 0xFF464088..8D) */
    for (u32 k = 0; k < 6; k++) if (store_rd(p, 0xFF464088u + k) != 0x12) return 0;
    return 1;
}
static void motor_integrate(pm_t *p, i64 t1) {
    i64 t = p->mot_t;
    if (t1 <= t) return;
    p->mot_t = t1;
    if (!p->mot_on) return;
    if (p->mot_ext) { if (p->mot_ext != 2 || !motor_gates_mtu(p)) { p->mot_id = 0.0; p->mot_iq = 0.0; return; } }
    else if ((ram16(p, mot_en_cell(p)) & p->mMask) != p->mMask) { p->mot_id = 0.0; p->mot_iq = 0.0; return; }
    i64 tcdr = store_get(p, 0xFFFF8214u, 0xFFFF), dtd = store_get(p, 0xFFFF8216u, 0);
    if (!mtu_buf_active(p) || tcdr == 0 || tcdr == 0xFFFF) { p->mot_id = 0.0; p->mot_iq = 0.0; return; }
    u32 C[3] = {p->ch[4].gr[1], p->ch[4].gr[0], p->ch[3].gr[1]};
    double d[3];
    for (int k = 0; k < 3; k++) {
        double x = ((double)tcdr + (double)dtd / 2.0 - (double)C[k]) / (double)tcdr;
        x = x > 0.0 ? x : 0.0; d[k] = x < 1.0 ? x : 1.0;
    }
    double tdf = (double)dtd / (2.0 * (double)tcdr);
    double R = p->mR, L = p->mL, lam = p->mLam;
    while (t < t1) {
        i64 t2 = imin(t1, t + p->mDtMax);
        double h = (double)(t2 - t) / MOT_F;
        double th_s, w_s; motor_angle(p, t + fdiv(t2 - t, 2), &th_s, &w_s);
        double th = (p->mThOff - (p->mot_ke * th_s + p->mot_phase)) * DEGR;
        double we = -p->mot_ke * w_s * DEGR;
        double vb = motor_vbus(p, t);
        double vd = 0.0, vq = 0.0;
        for (int k = 0; k < 3; k++) {
            double a = th - (double)k * TWO_PI_3;
            double ca = cos(a), sa = sin(a);
            double ik = p->mot_id * ca - p->mot_iq * sa;
            double vk = vb * d[k];
            if (ik > 0.0) vk = vk - vb * tdf; else if (ik < 0.0) vk = vk + vb * tdf;
            vd = vd + vk * ca; vq = vq - vk * sa;
        }
        vd = vd * (2.0 / 3.0); vq = vq * (2.0 / 3.0);
        double are = R / L;
        double ex = exp(-are * h);
        double e_re = ex * cos(we * h), e_im = -(ex * sin(we * h));
        double n_re = 1.0 - e_re, n_im = -e_im;
        double den = are * are + we * we;
        double g_re = (n_re * are + n_im * we) / den, g_im = (n_im * are - n_re * we) / den;
        double u_re = vd / L, u_im = (vq - we * lam) / L;
        double i_d = p->mot_id * e_re - p->mot_iq * e_im + u_re * g_re - u_im * g_im;
        double i_q = p->mot_id * e_im + p->mot_iq * e_re + u_re * g_im + u_im * g_re;
        p->mot_id = i_d; p->mot_iq = i_q;
        p->mot_nint++;
        t = t2;
    }
}
static u32 motor_sample(pm_t *p, adc_t *d, int ch, int n, i64 t_end, int sel) {
    mtu_buf_sync(p, t_end); motor_integrate(p, t_end);
    i64 live = p->adc[0].live[ch];
    if (p->mot_id == 0.0 && p->mot_iq == 0.0) return (u32)live;
    i64 C = ch == 0 ? p->ch[4].gr[1] : ch == 1 ? p->ch[4].gr[0] : p->ch[3].gr[1];
    i64 tcdr = store_get(p, 0xFFFF8214u, 0xFFFF), dtd = store_get(p, 0xFFFF8216u, 0);
    i64 cyc = (d->trig_kind ? 6 : 7) + 30 + ((store_get(p, d->base + 0x30, 0) & 0x0800) ? 50 : 0) + 50 * (i64)n;
    i64 mt = fdiv(cyc * p->pba_div, mtu_tick_len(p, 4)), k;
    if (sel == 11) { i64 sea = store_get(p, 0xFFFF8244u, 0xFFFF); k = mt <= sea ? sea - mt : mt - sea; }
    else { i64 u = (i64)store_get(p, 0xFFFF8246u, 0xFFFF) + mt; k = u <= tcdr ? u : 2 * tcdr - u; }
    if (!(k < C - dtd)) return (u32)live;
    double th_s, w_s; motor_angle(p, t_end, &th_s, &w_s);
    double a = (p->mThOff - (p->mot_ke * th_s + p->mot_phase)) * DEGR - (double)ch * TWO_PI_3;
    double ik = p->mot_id * cos(a) - p->mot_iq * sin(a);
    i64 v = live - (i64)rint(p->mG * ik);
    return (u32)imax(0, imin(0xFFF0, v));
}
static int supply_sample(pm_t *p, int ch, i64 t_end, u32 *out) {
    if (ch == 4) { i64 v = (i64)rint((double)p->adc[1].live[4] * supply_ramp(p, t_end)); *out = (u32)imax(0, imin(0xFFF0, v)); return 1; }
    if (ch == 16) { i64 v = (i64)rint(supply_vbridge(p, t_end) * 65536.0 / 30.0); *out = (u32)imax(0, imin(0xFFF0, v)); return 1; }
    return 0;
}

/* ================================================================= ADC */
static int adc_channels(pm_t *p, adc_t *d, int *out) {
    int n = 0;
    if (d->unit == 0) { u32 m = store_get(p, d->base + 0x20, 0); for (int c = 0; c < 6; c++) if ((m >> c) & 1) out[n++] = c; return n; }
    u32 csl[3] = {store_get(p, d->base + 0x26, 0), store_get(p, d->base + 0x28, 0), store_get(p, d->base + 0x2A, 0)};
    for (int q = 0; q < 3; q++) for (int c = 0; c < 16; c++) if ((csl[q] >> c) & 1) out[n++] = 16 * q + c;
    return n;
}
static i64 adc_scan_time(pm_t *p, adc_t *d, int trig_mtu) {
    int ch[48]; int n = adc_channels(p, d, ch); i64 cyc;
    u32 r30 = store_get(p, d->base + 0x30, 0);
    if (d->unit == 0) cyc = (trig_mtu ? 6 : 7) + 30 + ((r30 & 0x0800) ? 50 : 0) + 50 * n + 12;
    else cyc = !(r30 & 0x80) ? (7 + 20 + 30 * n + 4) : (12 + 40 + 60 * n + 7);
    return cyc * p->pba_div;
}
static void adc_start(pm_t *p, adc_t *d, int trig_mtu) {
    if (d->active_until >= 0) return;
    if (d->unit == 1 && (store_get(p, d->base + 0x06, 0) || store_get(p, d->base + 0x08, 0))) {
        strict(p, "AD1 interrupt conversion on AD1IN16-47 (AD1ICEN1/2) not modeled"); return;
    }
    d->scan_start = now_(p); d->scan_sel = (int)(store_get(p, d->base + 0x90, 0) & 0x1F);
    d->active_until = now_(p) + adc_scan_time(p, d, trig_mtu); d->trig_kind = trig_mtu;
}
/* AD1 interrupt conversion, AD1IN00-07 only (manual §22.3.4, Table 22.5): source 3 (MTU-III, AD1CEX.ITTRGS=11) triggers
   IN00/01 TRGA0N, IN02/03 TRGA1N, IN04/05 TRGA2N, IN06/07 TRGA3N. One channel per request, lower channel first; a running
   scan is suspended for the interrupt conversion's duration. AD1ICESRn set on completion. Completion interrupt/DMA
   (AD1ICIEN), software trigger (AD1ICSSL=1) and TPU sources (ITTRGS 00/01) are strict. */
static i64 adc_ic_time(pm_t *p, adc_t *d) {
    u32 r30 = store_get(p, d->base + 0x30, 0);
    return (i64)(!(r30 & 0x80) ? (7 + 20 + 30 + 4) : (12 + 40 + 60 + 7)) * p->pba_div;
}
static void adc_ic_kick(pm_t *p, adc_t *d) {
    if (d->ic_until >= 0 || !d->ic_pend) return;
    int ch = __builtin_ctz(d->ic_pend); d->ic_pend &= ~(1u << ch);
    i64 dur = adc_ic_time(p, d);
    d->ic_ch = ch; d->ic_until = now_(p) + dur;
    if (d->active_until >= 0) d->active_until += dur;                 /* scan suspended, resumed after */
}
static void adc_ic_advance(pm_t *p, adc_t *d, i64 now) {
    while (d->ic_until >= 0 && now >= d->ic_until) {
        i64 save = d->active_until; i64 t = d->ic_until; d->active_until = t;
        if (p->adcsync) p->tioc_eval_t = t;                         /* TJB ADC sync (b) */
        d->data[d->ic_ch] = adc_value(p, d, d->ic_ch, 0); d->active_until = save;
        p->tioc_eval_t = -1;
        d->ic_esr0 |= 1u << d->ic_ch; d->ics++;
        if (store_get(p, d->base + 0x1C, 0) & (1u << d->ic_ch)) strict(p, "AD1 interrupt conversion end interrupt/DMA (AD1ICIEN) not modeled");
        d->ic_until = -1;
        if (d->ic_pend) { int ch = __builtin_ctz(d->ic_pend); d->ic_pend &= ~(1u << ch); d->ic_ch = ch; d->ic_until = t + adc_ic_time(p, d);
                          if (d->active_until >= 0) d->active_until += adc_ic_time(p, d); }
    }
}
static void adc_ic_trigger(pm_t *p, adc_t *d, int name) {
    u32 en = store_get(p, d->base + 0x04, 0) & 0xFF; if (!en) return;
    u32 ssl = store_get(p, d->base + 0x10, 0) & 0xFF;
    if (en & ssl) { strict(p, "AD1 interrupt conversion software trigger (AD1ICSSL) not modeled"); return; }
    u32 itt = store_get(p, d->base + 0x30, 0) & 3;
    if (itt != 3) { strict(p, "AD1 interrupt conversion TPU source (AD1CEX.ITTRGS=%d) not modeled", itt); return; }
    static const int src3[8] = {TRGA0N, TRGA0N, TRGA1N, TRGA1N, TRGA2N, TRGA2N, TRGA3N, TRGA3N};
    for (int c = 0; c < 8; c++) if (((en >> c) & 1) && src3[c] == name) d->ic_pend |= 1u << c;
    adc_ic_kick(p, d);
}
static void adc_mtu_trigger(pm_t *p, adc_t *d, int name) {
    if (d->unit == 1) { adc_ic_advance(p, d, now_(p)); adc_ic_trigger(p, d, name); }
    if (!(d->cr & 0x02) || (d->cr & 0x01)) return;
    if (d->unit == 0) {
        u32 sel = store_get(p, d->base + 0x90, 0) & 0x1F;
        if (sel >= 12 && sel <= 16) { strict(p, "AD0STRSL=%d (interrupt skipping 2 / MT7) not modeled", sel); return; }
        int ok = 0;
        switch (sel) {
        case 1: ok = name == TRGA0N; break; case 2: ok = name == TRGA1N; break; case 3: ok = name == TRGA2N; break;
        case 4: ok = name == TRGA3N; break; case 5: ok = name == TRGA4N; break; case 6: ok = name == TRGA6N; break;
        case 7: ok = name == TRGA7N; break; case 8: ok = name == TRG0N; break; case 9: ok = name == TRG4AN; break;
        case 10: ok = name == TRG4BN; break; case 11: ok = name == TRG4AN || name == TRG4BN; break;
        }
        if (ok) adc_start(p, d, 1);
    } else {
        u32 scen1 = store_get(p, d->base + 0x2E, 0);
        if (((scen1 >> 15) & 1) && name == TRG0N) adc_start(p, d, 1);
        if (((scen1 >> 14) & 1) && name == TRGA7N) adc_start(p, d, 1);
        if (((scen1 >> 13) & 1) && name == TRGA6N) adc_start(p, d, 1);
    }
}
static u32 adc_value(pm_t *p, adc_t *d, int ch, int n) {
    i64 tv = (p->adcsync && p->tioc_eval_t >= 0) ? p->tioc_eval_t : now_(p);   /* TJB ADC sync (b): conversion time */
    if (d->vmode == 1) { i64 v; if (sens_ad(p, d->unit, ch, tv, &v)) return (u32)(v & 0xFFF0); }
    else if (d->vmode == 2 && p->pycb) { i64 v = p->pycb(PYCB_ADC, d->unit, ch, tv); if (v != -1) return (u32)(v & 0xFFF0); }
    else if (d->vmode == 3) {                                 /* Mazda: AD1 channel 16 is the power stage, still in Python */
        i64 v; if (mz_ad(p, d->unit, ch, tv, &v)) return (u32)(v & 0xFFF0);
        if (d->unit == 1 && ch == 16 && p->pycb && (v = p->pycb(PYCB_ADC, d->unit, ch, tv)) != -1) return (u32)(v & 0xFFF0);
    }
    if (d->unit == 0 && ch < 3 && p->mot_on) return motor_sample(p, d, ch, n, d->active_until, (int)(store_get(p, d->base + 0x90, 0) & 0x1F)) & 0xFFF0;
    if (d->unit == 1 && p->sup_on) { u32 v; if (supply_sample(p, ch, d->active_until, &v)) return v & 0xFFF0; }
    if (d->live[ch] >= 0) return (u32)d->live[ch];
    d->unknown[ch]++; return 0x8000;
}
static void adc_advance(pm_t *p, adc_t *d, i64 now) {
    if (d->active_until >= 0 && now >= d->active_until) {
        int ch[48]; int n = adc_channels(p, d, ch);
        d->cp_n = 0;
        for (int q = 0; q < n; q++) d->data[ch[q]] = adc_value(p, d, ch[q], q);
        if (d->unit == 0 && p->mot_on && (store_get(p, d->base + 0x90, 0) & 0x1F) == 11)      /* CURRENT: crest pair (periph.py) */
            for (int q = 0; q < n; q++) if (ch[q] < 3) { d->cp_ch[d->cp_n] = ch[q]; d->cp_v[d->cp_n] = motor_sample(p, d, ch[q], q, d->active_until, 10) & 0xFFF0; d->cp_n++; }
        d->active_until = -1; d->adf = 1; d->scans++;
        if (d->cr & 0x10) { intc_request(p, d->vec); dmac_periph_request(p, d->dctg, d->unit + 1); }
        if ((d->cr & 0x40) && (d->cr & 0x80)) adc_start(p, d, d->trig_kind);
    }
}
static u32 adc_read(pm_t *p, adc_t *d, u32 a, int n) {
    if (d->unit == 1) adc_ic_advance(p, d, now_(p));
    adc_advance(p, d, now_(p));
    u32 o = a - d->base;
    if (o == 0) return d->cr;
    if (o == 2) { d->csr_read = d->adf; return (d->active_until >= 0 ? 0x80 : 0) | ((d->unit == 1 && d->ic_until >= 0) ? 0x40 : 0) | d->adf; }
    if (d->unit == 1 && o == 0x0A) { d->ic_esr_read = d->ic_esr0; return d->ic_esr0; }
    u32 hi = d->unit == 0 ? 0x4C : 0xA0;
    if (o >= 0x40 && o < hi) {
        int ch = (o - 0x40) / 2; u32 v = d->data[ch];
        u32 r30 = store_get(p, d->base + 0x30, 0);
        if (r30 & 0x8000) v >>= (d->unit == 0 ? 4 : 6);
        if (d->unit == 0 && (r30 & 0x20)) d->data[ch] = 0;
        return v;
    }
    return store_rd(p, a);
}
static void adc_write(pm_t *p, adc_t *d, u32 a, int n, u32 v) {
    if (d->unit == 1) adc_ic_advance(p, d, now_(p));
    adc_advance(p, d, now_(p));
    u32 o = a - d->base;
    if (d->unit == 1 && o == 0x0A) { d->ic_esr0 &= (v | ~d->ic_esr_read) & 0xFF; return; }      /* clear: write 0 after reading 1 */
    if (o == 0) {
        u32 old = d->cr; d->cr = v & 0xD3;
        if ((v & 0x80) && !(old & 0x80)) adc_start(p, d, 0);
        if (!(v & 0x80) && (old & 0x80) && (d->cr & 0x40)) d->active_until = -1;
        return;
    }
    if (o == 2) { if (!(v & 1) && d->csr_read) d->adf = 0; return; }
    store_set(p, a, v);
}

/* ================================================================= SBI */
static void sbi_update_irq(pm_t *p, sbi_t *s, int i) {
    int tx = (s->cr0 & 0x20) && s->sptef, rx = (s->cr0 & 0x80) && s->sprf;
    if (tx && !s->tx_cond) { intc_request(p, 407 + i); dmac_periph_request(p, 166 + i, 0); }
    if (rx && !s->rx_cond) { intc_request(p, 403 + i); dmac_periph_request(p, 162 + i, 0); }
    s->tx_cond = tx; s->rx_cond = rx;
}
static void sbi_load_shift(sbi_t *s) {
    if (s->has_txbuf && !s->has_shift && (s->cr0 & 0x40)) {
        s->shift = s->txbuf; s->has_shift = 1; s->has_txbuf = 0; s->sptef = 1; s->tx_words++; s->tx_cond = 0;
    }
}
static i64 master_next(sbi_t *s) {
    master_t *m = &s->ms;
    if (!m->present) return NONE_T;
    if (m->phase == 0) return m->frame_start;
    if (m->phase == 2) return m->last + m->trail;
    return imax(m->frame_start + m->lead, m->last + m->word);
}
static int master_request(pm_t *p, master_t *m, int level) {       /* the slave's request line: an output latch bit */
    for (int k = 0; k < p->nport; k++) if (p->port[k].addr_r == m->req_port) return (int)((p->port[k].pr >> m->req_bit) & 1) == level;
    return 1;
}
static void sbi_advance(pm_t *p, int i, i64 now) {
    sbi_t *s = &p->sbi[i]; master_t *m = &s->ms;
    if (!m->present) return;
    for (;;) {
        i64 t = master_next(s);
        if (t == NONE_T || t > now) return;
        if (m->phase == 0) {
            /* request-driven peer: ready stays low until the slave releases its request line, which the Mazda
               image does in its DMA-end interrupt after it has seen ready low (0x5CEAA..0x5CF20). */
            if (m->wait_slave && m->frames > 0 && !master_request(p, m, 1)) { m->frame_start = t + m->word; continue; }
            m->phase = 1; m->k = 0; continue;
        }
        if (m->phase == 2) {
            m->phase = 0; m->frames++;
            if (m->on_frame && p->pycb) p->pycb(PYCB_FRAME, i, 0, 0);
            m->frame_start = imax(m->frame_start + m->period, t); continue;
        }
        if (m->wait_slave && m->k == 0 && !((s->cr0 & 0x40) && s->has_shift && master_request(p, m, 0))) {
            /* request-driven peer: ready is high, the first clock waits for the request line. The slave pulls it
               low last (0x5CE14), after loading its first word and marking itself busy. Clocking on the unit
               enable alone can finish the frame, and run the slave's completion interrupt, before that mark. */
            m->frame_start = t; m->last = t - m->word;
            continue;
        }
        u32 miso = m->data[m->k];
        if (m->k == 0) m->frame_rx = 0;
        if (s->cr0 & 0x40) {
            m->frame_rx += 1;
            if (!s->has_shift) m->underruns++;
            s->has_shift = 0;
            if (s->sprf) s->err |= 0x01;
            else if (!(s->err & 0x01)) { s->rxbuf = miso; s->sprf = 1; }
        } else m->ignored++;
        m->last = t; m->k++; m->words++;
        if (m->k >= m->n) m->phase = 2;
        sbi_load_shift(s); sbi_update_irq(p, s, i);
        if (p->err) return;
    }
}
static int sbi_pg01(pm_t *p, int i) { sbi_advance(p, i, now_(p)); return p->sbi[i].ms.present && p->sbi[i].ms.phase == 1; }
static u32 sbi_sr(sbi_t *s) {
    int idl = ((s->cr0 & 0x40) && !(s->cr0 & 0x08)) ? 1 : 0;
    return (s->sprf << 7) | (s->sptef << 5) | s->err | (idl << 1);
}
static u32 sbi_read(pm_t *p, int i, u32 a, int n) {
    sbi_t *s = &p->sbi[i]; u32 o = a - s->base;
    if (o == 0) return s->cr0;
    if (o == 3) { s->sr_read = sbi_sr(s); return s->sr_read; }
    if (o == 4) {
        if (store_get(p, s->base + 0xB, 0) & 0x10) return !s->sptef ? 0 : (s->has_txbuf ? s->txbuf : 0);
        u32 v = s->rxbuf; s->sprf = 0; sbi_update_irq(p, s, i); return n == 4 ? v : (v & 0xFFFF);
    }
    if (o == 9) return 0;
    return store_rd(p, a);
}
static void sbi_write(pm_t *p, int i, u32 a, int n, u32 v) {
    sbi_t *s = &p->sbi[i]; u32 o = a - s->base;
    if (o == 0) {
        if (v & 0x08) { strict(p, "SBI%d master mode (MSTR=1) not modeled", i); return; }
        s->cr0 = v & 0xFF;
        if (!(v & 0x40)) { s->sptef = 1; s->has_txbuf = 0; s->has_shift = 0; }
        sbi_update_irq(p, s, i); return;
    }
    if (o == 3) {
        u32 rd_ = s->sr_read;
        if (!(v & 0x80) && (rd_ & 0x80)) s->sprf = 0;
        if (!(v & 0x20) && (rd_ & 0x20)) s->sptef = 0;
        s->err &= ~((~v) & rd_ & 0x0D);
        sbi_load_shift(s); sbi_update_irq(p, s, i); return;
    }
    if (o == 4) {
        if (s->sptef) { s->txbuf = v & (n == 4 ? 0xFFFFFFFFu : 0xFFFF); s->has_txbuf = 1; s->sptef = 0; sbi_load_shift(s); }
        sbi_update_irq(p, s, i); return;
    }
    store_set(p, a, v);
}

/* ================================================================= CAN */
static int can_m32(pm_t *p, can_t *cn, int ci, u32 o, int required, u32 *out, int raise) {
    u32 v = 0;
    for (int k = 0; k < 4; k++) {
        if (o + k >= 0x440 || (k < required && !cn->memw[o + k])) {
            if (raise) strict(p, "CAN%d: reception needs never-written byte %#x", ci, cn->base + o + k);
            return 0;
        }
        v = (v << 8) | cn->mem[o + k];
    }
    *out = v; return 1;
}
static int can_bit32(pm_t *p, can_t *cn, int ci, u32 olo, u32 ohi, int j, int *out, int raise) {
    u32 v; if (!can_m32(p, cn, ci, j < 32 ? olo : ohi, 4, &v, raise)) return 0;
    *out = (v >> (j & 31)) & 1; return 1;
}
static int can_mier(pm_t *p, can_t *cn, int ci, int j) { int b; if (!can_bit32(p, cn, ci, 0x43C, 0x42C, j, &b, 0)) return 0; return b; }
static u32 can_mkr_off(int j) { if (j < 16) return 0x430; if (j < 32) return 0x434; return 0x400 + 4 * ((j - 32) / 4); }
static i64 can_bit_time(pm_t *p, can_t *cn) {
    u32 v = 0; for (int k = 0; k < 4; k++) v = (v << 8) | (cn->regsw[0x544 + k] ? cn->regs[0x544 + k] : 0);
    i64 tseg1 = ((v >> 28) & 0xF) + 1, brp = (v >> 16) & 0x3FF, tseg2 = ((v >> 8) & 7) + 1;
    if (tseg1 < 4 || tseg2 < 2) return -1;
    return (1 + tseg1 + tseg2) * (brp + 1) * p->pbb_div;
}
static u32 can_tsr(pm_t *p, can_t *cn, i64 now) {
    i64 bt = can_bit_time(p, cn);
    if (bt < 0 || cn->mode != 0) return 0;
    return (u32)(fdiv(now - cn->ts_origin, bt << ((cn->ctlr >> 6) & 3)) & 0xFFFF);
}
static void can_regset(can_t *cn, u32 o, uint8_t v) { cn->regs[o] = v; cn->regsw[o] = 1; }
static void can_reset_regs(pm_t *p, can_t *cn) {
    memset(cn->mctl, 0, 64); cn->oneshot = 0; cn->ts_origin = now_(p);
    uint8_t v550 = (cn->regsw[0x550] ? cn->regs[0x550] : 0) & 0x80;
    can_regset(cn, 0x548, 0x80); can_regset(cn, 0x54A, 0x80); can_regset(cn, 0x54D, 0); can_regset(cn, 0x54E, 0); can_regset(cn, 0x54F, 0);
    can_regset(cn, 0x550, v550); can_regset(cn, 0x552, 0x80); can_regset(cn, 0x553, 0); can_regset(cn, 0x554, 0); can_regset(cn, 0x558, 0);
}
static void can_rlog(can_t *cn, u32 ident, int ext, int outcome) {
    if (cn->rlog_n >= cn->rlog_cap) { cn->rlog_cap = cn->rlog_cap ? 2 * cn->rlog_cap : 4096; cn->rlog = realloc(cn->rlog, sizeof(canrx_t) * cn->rlog_cap); }
    canrx_t *r = &cn->rlog[cn->rlog_n++]; r->ident = ident; r->ext = ext; r->outcome = outcome;
}
/* outcome: 1 dropped, 2 unmatched, 3 stored, 4 lost (overrun, kept old), 5 lost + stored (overwrite) */
static void can_store(pm_t *p, can_t *cn, int ci, int j, canfr_t *f, u32 fid, u32 mb) {
    uint8_t ctl = cn->mctl[j]; int oneshot = (ctl & 0x10) != 0; int lost = 0;
    if ((ctl & 0x01) && !oneshot) {
        if (cn->ctlr & 0x08) { cn->mctl[j] = ctl | 0x04; can_rlog(cn, f->ident, f->ext, 4); return; }
        ctl |= 0x04; lost = 1;
    }
    u32 o = 16 * j;
    u32 newid = (mb & 0xC0000000u) | (f->ext ? fid : ((fid & 0x1FFC0000u) | (mb & 0x3FFFF)));
    for (int k = 0; k < 4; k++) { cn->mem[o + k] = (newid >> (24 - 8 * k)) & 0xFF; cn->memw[o + k] = 1; }
    if (!cn->memw[o + 4]) { cn->mem[o + 4] = 0; cn->memw[o + 4] = 1; }
    cn->mem[o + 5] = f->dlc; cn->memw[o + 5] = 1;
    if (!f->rtr) for (int k = 0; k < f->dlc; k++) { cn->mem[o + 6 + k] = f->data[k]; cn->memw[o + 6 + k] = 1; }
    u32 ts = can_tsr(p, cn, f->t);
    cn->mem[o + 14] = ts >> 8; cn->mem[o + 15] = ts & 0xFF; cn->memw[o + 14] = cn->memw[o + 15] = 1;
    cn->mctl[j] = (ctl | 0x01) & ~0x02;
    if (oneshot) cn->oneshot |= 1ull << j;
    can_rlog(cn, f->ident, f->ext, lost ? 5 : 3);
    if (can_mier(p, cn, ci, j)) intc_request(p, 328 + 6 * ci);
}
static void can_receive(pm_t *p, can_t *cn, int ci, canfr_t *f) {
    if (cn->mode != 0 || cn->slp) { can_rlog(cn, f->ident, f->ext, 1); return; }
    int fifo_mode = cn->ctlr & 1;
    if (fifo_mode && (cn->regs[0x548] & 1)) { strict(p, "CAN%d receive FIFO not modeled", ci); return; }
    int idfm = (cn->ctlr >> 1) & 3;
    if (idfm == 3) { strict(p, "CAN%d IDFM=11 (do not use)", ci); return; }
    if ((idfm == 0 && f->ext) || (idfm == 1 && !f->ext)) { can_rlog(cn, f->ident, f->ext, 2); return; }
    u32 fid = f->ext ? (f->ident & 0x1FFFFFFF) : ((f->ident & 0x7FF) << 18);
    u32 base_mask = f->ext ? 0x1FFFFFFF : 0x1FFC0000;
    int mailbox_count = fifo_mode ? 56 : 64;
    for (int j = 0; j < mailbox_count; j++) {
        uint8_t ctl = cn->mctl[j];
        if (j < 32) { if (!(ctl & 0x40)) continue; }
        else if ((ctl & 0xC0) != 0x40) continue;
        if ((cn->oneshot >> j) & 1) continue;
        /* IDE, RTR and SID fit in the high halfword; standard firmware can leave the rest undefined. */
        u32 mb; if (!can_m32(p, cn, ci, 16 * j, 2, &mb, 1)) return;
        if (idfm == 2 && (int)((mb >> 31) & 1) != (int)f->ext) continue;
        if ((int)((mb >> 30) & 1) != (int)f->rtr) continue;
        if (f->ext && !can_m32(p, cn, ci, 16 * j, 4, &mb, 1)) return;
        u32 cm = base_mask; int b;
        if (!can_bit32(p, cn, ci, 0x438, 0x428, j, &b, 1)) return;
        if (!b) { u32 mk; if (!can_m32(p, cn, ci, can_mkr_off(j), 4, &mk, 1)) return; cm &= mk; }
        if ((fid ^ mb) & cm) continue;
        can_store(p, cn, ci, j, f, fid, mb); return;
    }
    can_rlog(cn, f->ident, f->ext, 2);
}
static void can_advance(pm_t *p, int ci, i64 now) {
    can_t *cn = &p->can[ci];
    for (int j = 0; cn->txp_n && j < 64; j++) {
        if (cn->txp[j] >= 0 && now >= cn->txp[j]) {
            cn->txp[j] = -1; cn->txp_n--;
            cn->mctl[j] = (cn->mctl[j] & ~0x02) | 0x01;
            if (can_mier(p, cn, ci, j)) intc_request(p, 329 + 6 * ci);
        }
    }
    while (cn->rx_pos < cn->rx_n && cn->rx[cn->rx_pos].t <= now) {
        canfr_t *f = &cn->rx[cn->rx_pos++];
        can_receive(p, cn, ci, f);
        if (p->err) return;
    }
}
static i64 can_next_event(pm_t *p, int ci) {
    can_t *cn = &p->can[ci]; i64 best = NONE_T;
    if (cn->txp_n) for (int j = 0; j < 64; j++) if (cn->txp[j] >= 0) best = imin(best, cn->txp[j]);
    if (cn->rx_pos < cn->rx_n) best = imin(best, cn->rx[cn->rx_pos].t);
    return best;
}
static u32 can_str(can_t *cn) {
    u32 v = 0;
    if (cn->slp) v |= 0x400;
    if (cn->mode == 2) v |= 0x200;
    if (cn->mode == 1) v |= 0x100;
    for (int j = 0; j < 64; j++) if ((cn->mctl[j] & 0x01) && !(cn->mctl[j] & 0x80)) { v |= 0x01; break; }
    for (int j = 32; j < 64; j++) if ((cn->mctl[j] & 0x01) && (cn->mctl[j] & 0x80)) { v |= 0x02; break; }
    return v;
}
static u32 can_read(pm_t *p, int ci, u32 a, int n) {
    can_t *cn = &p->can[ci]; u32 o = a - cn->base;
    /* byte access to CiCTLR/CiSTR (THR/TJB firmware: BSET.B on the high byte of CiCTLR). Word access unchanged. */
    if (n == 1 && o == 0x540) return (cn->ctlr >> 8) & 0xFF;
    if (n == 1 && o == 0x541) return cn->ctlr & 0xFF;
    if (n == 1 && o == 0x542) return (can_str(cn) >> 8) & 0xFF;
    if (n == 1 && o == 0x543) return can_str(cn) & 0xFF;
    if (o == 0x540) return cn->ctlr;
    if (o == 0x542) return can_str(cn);
    if (o == 0x554 && n == 2) return can_tsr(p, cn, now_(p));
    if (o >= 0x500 && o < 0x540) { u32 v = 0; for (int k = 0; k < n && o - 0x500 + k < 64; k++) v = (v << 8) | cn->mctl[o - 0x500 + k]; return v; }
    if (o < 0x440) {
        u32 v = 0;
        for (int k = 0; k < n; k++) {
            if (o + k >= 0x440 || !cn->memw[o + k]) { strict(p, "CAN%d read of never-written mailbox/mask byte %#x (reset value undefined)", ci, a + k); return 0; }
            v = (v << 8) | cn->mem[o + k];
        }
        return v;
    }
    if (cn->regsw[o] && n == 1) return cn->regs[o];
    int i = h_get(p->rh, a);
    if (i >= 0) return cn->regsw[o] ? cn->regs[o] : p->reg[i].reset;
    strict(p, "CAN%d read %#x size %d not modeled", ci, a, n); return 0;
}
static void can_tx_log(can_t *cn, i64 t, int j) {
    if (cn->tx_n >= cn->tx_cap) { cn->tx_cap = cn->tx_cap ? 2 * cn->tx_cap : 1024; cn->tx = realloc(cn->tx, sizeof(cantx_t) * cn->tx_cap); }
    cantx_t *x = &cn->tx[cn->tx_n++]; x->t = t; x->j = j;
    for (int q = 0; q < 16; q++) x->mb[q] = cn->memw[16 * j + q] ? cn->mem[16 * j + q] : 0;
}
static void can_write(pm_t *p, int ci, u32 a, int n, u32 v) {
    can_t *cn = &p->can[ci]; u32 o = a - cn->base;
    if (n == 1 && o == 0x540) { v = ((v & 0xFF) << 8) | (cn->ctlr & 0xFF); o = 0x540; }      /* byte write: merge into CiCTLR */
    else if (n == 1 && o == 0x541) { v = (cn->ctlr & 0xFF00) | (v & 0xFF); o = 0x540; }
    if (o == 0x540) {
        int canm = (v >> 8) & 3, slpm = (v >> 10) & 1;
        cn->ctlr = v & 0x3FFF & ~0x2020u;
        if (slpm) cn->slp = 1;
        else {
            cn->slp = 0;
            int nw = canm == 0 ? 0 : canm == 2 ? 2 : 1;
            if (nw == 1 && cn->mode != 1) can_reset_regs(p, cn);
            if (nw == 0 && cn->mode == 1) cn->ts_origin = now_(p);
            cn->mode = nw;
        }
        if (v & 0x20) cn->ts_origin = now_(p);
        note(p, 2, ci, v, cn->mode * 2 + cn->slp);
        return;
    }
    if (o == 0x542) return;
    if (o >= 0x500 && o < 0x540) {
        for (int k = 0; k < n; k++) {
            uint8_t b = (v >> (8 * (n - 1 - k))) & 0xFF; int j = o - 0x500 + k;
            if (j >= 64) { strict(p, "CAN%d MCTL index %d", ci, j); return; }
            uint8_t old = cn->mctl[j];
            uint8_t nw = (b & 0xD0) | (old & 0x02) | (old & 0x05 & b);
            if (j < 32) nw &= 0x47;
            cn->mctl[j] = nw;
            if (!(nw & 0x40)) cn->oneshot &= ~(1ull << j);
            if ((nw & 0x80) && !(old & 0x80)) {
                if (cn->mode != 0) continue;
                can_tx_log(cn, now_(p), j);
                cn->mctl[j] |= 0x02;
                if (cn->txp[j] < 0) cn->txp_n++;
                cn->txp[j] = now_(p) + p->can_frame_ticks;
            }
        }
        return;
    }
    if (o < 0x440) { for (int k = 0; k < n; k++) { cn->mem[o + k] = (v >> (8 * (n - 1 - k))) & 0xFF; cn->memw[o + k] = 1; } return; }
    for (int k = 0; k < n; k++) if (o + k < 0x800) can_regset(cn, o + k, (v >> (8 * (n - 1 - k))) & 0xFF);
}

/* ================================================================= ports / latch */
static u32 latch_read(pm_t *p, u32 a) { return store_rd(p, a); }
static int port_of(pm_t *p, u32 a, int *isdr) {
    for (int k = 0; k < p->nport; k++) { if (a == p->port[k].addr_r) { *isdr = 0; return k; } if (a == p->port[k].addr_r + 0x20) { *isdr = 1; return k; } }
    return -1;
}
static u32 port_pin_fn(pm_t *p, port_t *pt, int bit) {
    int i = pt->fn_idx[bit];                          /* index of register fnbase+bit, -1 if absent (pm_port_def) */
    if (i < 0) return 0;
    return p->reg[i].written ? p->reg[i].val : p->reg[i].reset;
}
static u32 ports_read(pm_t *p, u32 a, int n) {
    int isdr; int k = port_of(p, a, &isdr); port_t *pt = &p->port[k];
    if (isdr) return pt->dr;
    if (p->pfs0_idx == -2) p->pfs0_idx = h_get(p->rh, 0xFF464140u);
    u32 prfs = ((p->pfs0_idx < 0 ? 0 : (p->reg[p->pfs0_idx].written ? p->reg[p->pfs0_idx].val : p->reg[p->pfs0_idx].reset)) >> 15) & 1;
    u32 v = 0;
    for (int bit = 0; bit < 16; bit++) {
        if (!((pt->mask >> bit) & 1)) continue;
        u32 out = (pt->dr >> bit) & 1; u32 fn = port_pin_fn(p, pt, bit); u32 lvl;
        if (out && (!prfs || fn == 0)) lvl = (pt->pr >> bit) & 1;
        else if (pt->addr_r == 0xFF46400Cu && bit == 10 && out && fn == 0x12) lvl = mtu_tioc0a(p);
        else if (pt->pin_kind[bit] == 1) lvl = (u32)pt->pin_val[bit];
        else if (pt->pin_kind[bit] == 3) lvl = sbi_pg01(p, 0);
        else if (pt->pin_kind[bit] == 2) lvl = p->pycb ? (u32)p->pycb(PYCB_PIN, k, bit, 0) : 0;
        else if (pt->pin_in[bit]) lvl = (u32)pt->pin_in_val[bit];
        else { p->ports_unknown++; lvl = (pt->pr >> bit) & 1; }
        v |= (lvl & 1) << bit;
    }
    return v;
}
static void ports_write(pm_t *p, u32 a, int n, u32 v) {
    int isdr; int k = port_of(p, a, &isdr);
    if (isdr) p->port[k].dr = v & 0xFFFF; else p->port[k].pr = v & 0xFFFF;
}

/* ================================================================= SCI */
/* The original stand-in echoes each transmitted byte. An offline replay can supply a captured reply. */
static i64 sci_char_time(pm_t *p, sci_t *s) {
    if (s->md & 0x80) {                                   /* clocked synchronous: 8 bits, B = Pphi / (8 * 2^(2n-1) * (N+1)) */
        int n = s->md & 3; return (i64)8 * ((i64)4 << (2 * n)) * ((i64)s->br + 1) * p->pba_div;
    }
    int bits = 1 + ((s->md & 0x40) ? 7 : 8) + ((s->md & 0x20) ? 1 : 0) + ((s->md & 0x08) ? 2 : 1);
    int n = s->md & 3; i64 div = n == 0 ? 32 : (i64)32 << (2 * n);          /* 64 * 2^(2n-1) */
    return (i64)bits * div * ((i64)s->br + 1) * p->pba_div;
}
static void sci_update(pm_t *p, sci_t *s, i64 now) {
    if (s->tx_busy && now >= s->tx_done) {
        s->tx_busy = 0; s->sr |= 0x84; s->bytes++;
        if (s->cr & 0x10) {
            u32 data = s->tb;
            if (s->reply_len) {
                data = s->reply[s->reply_pos];
                s->reply_pos = (s->reply_pos + 1) % s->reply_len;
            }
            if (s->sr & 0x40) s->sr |= 0x20;
            else { s->rb = data; s->sr |= 0x40; }
        }
    }
}
static u32 sci_read(pm_t *p, int i, u32 a, int n) {
    sci_t *s = &p->sci[i]; u32 o = a - s->base; sci_update(p, s, now_(p));
    switch (o) { case 0: return s->md; case 1: return s->br; case 2: return s->cr; case 3: return s->tb;
                 case 4: s->sr_read = s->sr; return s->sr;
                 case 5: s->sr &= ~0x40u; return s->rb;  /* reading RB clears RBFF (§17.2.6) */
                 case 8: return s->emd; }
    return 0;
}
static void sci_write(pm_t *p, int i, u32 a, int n, u32 v) {
    sci_t *s = &p->sci[i]; u32 o = a - s->base; sci_update(p, s, now_(p)); v &= 0xFF;
    switch (o) {
    case 0: s->md = v; return; case 1: s->br = v; return;
    case 2:
        if (!(s->cr & 0x20) && (v & 0x20)) s->reply_pos = 0;
        s->cr = v;
        if (v & 0xC4) strict(p, "SCI%d interrupts (TIE/RIE/TEIE) not modeled", i);
        return;
    case 3: s->tb = v; if (s->cr & 0x20) { s->sr &= ~0x84u; s->tx_busy = 1; s->tx_done = now_(p) + sci_char_time(p, s); } return;
    case 4: s->sr = (s->sr & (v | ~s->sr_read | 0x07u)) & 0xFF; return;                 /* clear: write 0 after reading 1 */
    case 8: s->emd = v; if (v) strict(p, "SCI%d SCnEMD=%#x not modeled", i, v); return;
    }
}

/* ================================================================= machine */
static u32 dev_read(pm_t *p, int ow, u32 a, int n) {
    switch (ow) {
    case OW_LATCH: return latch_read(p, a);
    case OW_INTC: return intc_read(p, a, n);
    case OW_MTU: return mtu_read(p, a, n);
    case OW_DMAC: return dmac_read(p, a, n);
    case OW_CMT: return cmt_read(p, a, n);
    case OW_PORTS: return ports_read(p, a, n);
    case OW_ADC0: case OW_ADC1: return adc_read(p, &p->adc[ow - OW_ADC0], a, n);
    }
    if (ow >= OW_SBI0 && ow < OW_SBI0 + 4) return sbi_read(p, ow - OW_SBI0, a, n);
    if (ow >= OW_CAN0 && ow < OW_CAN0 + 6) return can_read(p, ow - OW_CAN0, a, n);
    if (ow >= OW_SCI0 && ow < OW_SCI0 + 4) return sci_read(p, ow - OW_SCI0, a, n);
    strict(p, "dev_read owner %d", ow); return 0;
}
static void dev_write(pm_t *p, int ow, u32 a, int n, u32 v) {
    switch (ow) {
    case OW_LATCH: store_set(p, a, v); return;
    case OW_INTC: intc_write(p, a, n, v); return;
    case OW_MTU: mtu_write(p, a, n, v); return;
    case OW_DMAC: dmac_write(p, a, n, v); return;
    case OW_CMT: cmt_write(p, a, n, v); return;
    case OW_PORTS: ports_write(p, a, n, v); return;
    case OW_ADC0: case OW_ADC1: adc_write(p, &p->adc[ow - OW_ADC0], a, n, v); return;
    }
    if (ow >= OW_SBI0 && ow < OW_SBI0 + 4) { sbi_write(p, ow - OW_SBI0, a, n, v); return; }
    if (ow >= OW_CAN0 && ow < OW_CAN0 + 6) { can_write(p, ow - OW_CAN0, a, n, v); return; }
    if (ow >= OW_SCI0 && ow < OW_SCI0 + 4) { sci_write(p, ow - OW_SCI0, a, n, v); return; }
    strict(p, "dev_write owner %d", ow);
}
static i64 pm_next_event(pm_t *p) {
    i64 best = NONE_T;
    best = imin(best, mtu_next_event(p));
    best = imin(best, dmac_next_event(p));
    best = imin(best, cmt_next_event(p));
    if (p->wdt_valid) best = imin(best, p->wdt_deadline);
    for (int i = 0; i < 4; i++) best = imin(best, master_next(&p->sbi[i]));
    for (int u = 0; u < 2; u++) if (p->adc[u].active_until >= 0) best = imin(best, p->adc[u].active_until);
    for (int i = 0; i < 6; i++) best = imin(best, can_next_event(p, i));
    return best;
}
static void pm_reschedule(pm_t *p) {
    p->n_resched++;
    i64 nxt = pm_next_event(p);
    if (p->has_max) nxt = nxt == NONE_T ? p->max_sys : imin(nxt, p->max_sys);
    cpu_t *c = p->c;
    if (nxt == NONE_T) { c->cycle_limit = 0; return; }
    i64 d = nxt - p->base_sys, cyc;
    if (d <= 0) cyc = (i64)c->cycles; else cyc = p->base_cyc + (-fdiv(-d, p->cpu_div));
    c->cycle_limit = (u64)imax(cyc, (i64)c->cycles + 1);
}
/* Machine.advance_all order: clock, intc, mtu, dmac, fcu, cmt, wdt, sbi0-3, adc0-1, can0-5 (fcu is lazy-equivalent:
   its only state change, FRDY, is applied by its own accesses). wdt_check: stop before the SBI step like the Python
   WDT StrictStop would. */
static int pm_advance_all(pm_t *p, i64 t, int wdt_check) {
    mtu_advance(p, t); if (p->err) return 0;
    dmac_advance(p, t); if (p->err) return 0;
    cmt_advance(p, t); if (p->err) return 0;
    if (wdt_check && p->wdt_valid && t >= p->wdt_deadline) { p->wdt_hit = 1; return 0; }
    for (int i = 0; i < 4; i++) { sbi_advance(p, i, t); if (p->err) return 0; }
    adc_advance(p, &p->adc[0], t); adc_advance(p, &p->adc[1], t); if (p->err) return 0;
    for (int i = 0; i < 6; i++) { can_advance(p, i, t); if (p->err) return 0; }
    return 1;
}
static int pm_claims(pm_t *p, u32 a, int n) {
    if (a >= 0xFFFD999Au && a <= 0xFFFD9C88u && n == 2 && !(a & 1)) return OW_INTC;
    if (a >= 0xFFFD9800u && a < 0xFFFD9978u && n == 1) return OW_INTC;
    for (int i = 0; i < 6; i++) if (a >= p->can[i].base && a < p->can[i].base + 0x800) return OW_CAN0 + i;
    for (int i = 0; i < 4; i++) if (a == p->sbi[i].base + 4 && n == 2) {
        if (store_get(p, p->sbi[i].base + 0xB, 0) & 0x20) { strict(p, "SBiDR word access with SPLW=1 (longword frames)"); return -2; }
        return OW_SBI0 + i;
    }
    return -1;
}
/* Machine.__call__ + _access for addresses whose registers are all C-owned. Returns 0 = not handled (Python). */
static int pm_access(cpu_t *c, u32 a, int n, int w, u32 v, u32 *out) {
    pm_t *p = (pm_t *)c->pm;
    if (a < 0xFF000000u) return 0;
    p->n_access++;
    u32 r = 0;
    int idx = h_get(p->rh, a);
    p->acc_a = a; p->acc_n = n; p->acc_w = w;
    int sci = (a >> 8) & 3;
    if ((p->sci_mask & (1u << sci)) && a >= 0xFFFF6000u && a < 0xFFFF6400u && (a & 0xF0) == 0 && n == 1) {
        if (w) sci_write(p, sci, a, n, v); else r = sci_read(p, sci, a, n);
    } else if (idx >= 0 && p->reg[idx].width == n) {
        int ow = p->reg[idx].owner; if (ow == OW_PY) return 0;
        if (w) dev_write(p, ow, a, n, v); else r = dev_read(p, ow, a, n);
    } else {
        int ow = pm_claims(p, a, n);
        if (ow >= 0) { if (w) dev_write(p, ow, a, n, v); else r = dev_read(p, ow, a, n); }
        else if (ow == -1) {
            int sra[4], srw[4], slo[4], stake[4], ns = 0, k = 0;
            while (k < n) {
                u32 b = a + k; int bi = h_get(p->bh, b);
                if (bi < 0) return 0;
                preg_t *rg = &p->reg[bi]; if (rg->owner == OW_PY) return 0;
                int lo = b - rg->addr, take = rg->width - lo < n - k ? rg->width - lo : n - k;
                sra[ns] = bi; srw[ns] = rg->width; slo[ns] = lo; stake[ns] = take; ns++; k += take;
            }
            if (!w) {
                for (int s = 0; s < ns; s++) {
                    preg_t *rg = &p->reg[sra[s]];
                    u64 full = dev_read(p, rg->owner, rg->addr, srw[s]) & ((srw[s] == 4) ? 0xFFFFFFFFull : ((1ull << (8 * srw[s])) - 1));
                    u64 part = (full >> (8 * (srw[s] - slo[s] - stake[s]))) & ((1ull << (8 * stake[s])) - 1);
                    r = (u32)(((u64)r << (8 * stake[s])) | part);
                }
            } else {
                int sh = 8 * n;
                for (int s = 0; s < ns; s++) {
                    preg_t *rg = &p->reg[sra[s]]; int rw = srw[s];
                    sh -= 8 * stake[s];
                    u64 part = ((u64)v >> sh) & ((1ull << (8 * stake[s])) - 1);
                    if (stake[s] == rw) dev_write(p, rg->owner, rg->addr, rw, (u32)part);
                    else {
                        u64 full = dev_read(p, rg->owner, rg->addr, rw) & ((rw == 4) ? 0xFFFFFFFFull : ((1ull << (8 * rw)) - 1));
                        int pos = 8 * (rw - slo[s] - stake[s]); u64 mask = ((1ull << (8 * stake[s])) - 1) << pos;
                        dev_write(p, rg->owner, rg->addr, rw, (u32)((full & ~mask) | (part << pos)));
                    }
                }
            }
        }
    }
    if (p->err) { p->err_kind = 2; c->status = ST_HOSTSTOP; *out = 0; return 1; }
    if (w) { intc_update(p); pm_reschedule(p); if (p->err) { p->err_kind = 2; c->status = ST_HOSTSTOP; } }
    else p->c_reads++;
    *out = r; return 1;
}

/* Boot.run inner loop (sync, reschedule, run, cycle-limit / irq-accept handling) without returning to Python. */
u32 pm_run(cpu_t *c, u64 end_steps) {
    pm_t *p = (pm_t *)c->pm;
    for (;;) {
        p->n_loops++;
        pm_advance_all(p, now_(p), 1);
        if (p->err) { p->err_kind = 1; return PM_ST_STRICT; }
        if (p->wdt_hit) { p->wdt_hit = 0; return PM_ST_WDT; }
        intc_update(p);
        pm_reschedule(p);
        if (p->err) { p->err_kind = 1; return PM_ST_STRICT; }
        u64 nsteps = end_steps > c->steps ? end_steps - c->steps : 1;
        u32 st = run_inner(c, nsteps); c->nfast = 0;
        if (st == ST_CYCLES) { if (p->has_max && now_(p) >= p->max_sys) return st; continue; }
        if (st == ST_IRQ) { intc_on_accept(p, c->last_irq_vec); intc_update(p); continue; }
        return st;
    }
}

/* ---------------------------------------------------------------- API for periph.py */
void *pm_new(cpu_t *c) {
    pm_t *p = calloc(1, sizeof(pm_t)); p->c = c; c->pm = p;
    for (int v = 0; v < 512; v++) { p->lvl_ch[v] = -1; p->lvl_bit[v] = 0; }
    p->cpu_div = 4; p->ccdr = 0x22; p->pbcdr = 0x33330002; p->mtu_div = 4; p->pba_div = 8; p->pbb_div = 8;
    p->cg_last = 0; p->cg_origin = 0;
    for (int i = 0; i < 8; i++) { p->ch[i].sr = 0xC0; for (int g = 0; g < 6; g++) p->ch[i].gr[g] = 0xFFFF; }
    for (int i = 0; i < 8; i++) { p->dch[i].busy_until = -1; p->dch[i].pending = -1; }
    for (int i = 0; i < 6; i++) p->cmt_cmse[i] = 0xFFFF;
    for (int u = 0; u < 2; u++) { adc_t *d = &p->adc[u]; d->unit = u; d->base = u == 0 ? 0xFFFE7800u : 0xFFFE8000u; d->active_until = -1; d->ic_until = -1;
        d->vec = u == 0 ? 214 : 148; d->dctg = u == 0 ? 73 : 7; for (int k = 0; k < 48; k++) d->live[k] = -1; }
    for (int i = 0; i < 4; i++) { p->sbi[i].base = 0xFF620000u + 0x100 * i; p->sbi[i].sptef = 1; }
    for (int i = 0; i < 4; i++) { p->sci[i].base = 0xFFFF6000u + 0x100 * i; p->sci[i].br = 0xFF; p->sci[i].sr = 0x84; }
    for (int i = 0; i < 6; i++) { can_t *cn = &p->can[i]; cn->base = 0xFF600000u + 0x800 * i; cn->ctlr = 0x0500; cn->slp = 1; cn->mode = 1;
        for (int j = 0; j < 64; j++) cn->txp[j] = -1; can_reset_regs(p, cn); }
    p->dma_bcyc = 3; p->pfs0_idx = -2;
    p->buf_pend = -1; p->mDtMax = 2000; p->sup_ramp = 1.0; p->sup_tau[0] = p->sup_tau[1] = p->sup_tau[2] = 1.0;
    return p;
}
void pm_free(cpu_t *c) {
    pm_t *p = (pm_t *)c->pm; if (!p) return;
    for (int i = 0; i < 6; i++) { free(p->can[i].rx); free(p->can[i].rlog); free(p->can[i].tx); }
    free(p->ang_t); free(p->ang_v); free(p->tq_t); free(p->tq_v);
    free(p->mz_tt); free(p->mz_tv); free(p->mz_at); free(p->mz_av); free(p); c->pm = NULL;
}
static pm_t *P_(cpu_t *c) { return (pm_t *)c->pm; }
int pm_reg_add(cpu_t *c, u32 addr, int width, u32 reset, int owner) {
    pm_t *p = P_(c); if (p->nreg >= 4096) return -1;
    preg_t *r = &p->reg[p->nreg]; r->addr = addr; r->width = width; r->reset = reset; r->owner = owner;
    h_put(p->rh, addr, p->nreg); return p->nreg++;
}
void pm_byte_add(cpu_t *c, u32 b, u32 ra) { pm_t *p = P_(c); int i = h_get(p->rh, ra); if (i >= 0 && h_get(p->bh, b) < 0) h_put(p->bh, b, i); }
void pm_mtu_map(cpu_t *c, u32 addr, int ch, int field) { h_put(P_(c)->mh, addr, ch * 16 + field); }
void pm_mtu_ch(cpu_t *c, int ch, int grmask) { P_(c)->ch[ch].valid = 1; P_(c)->ch[ch].grmask = grmask; }
void pm_mtu_vec(cpu_t *c, int ch, int bit, int vec) { pm_t *p = P_(c); p->ch[ch].vec[bit] = vec; p->lvl_ch[vec] = ch; p->lvl_bit[vec] = bit; }
void pm_level_type(cpu_t *c, int vec) { P_(c)->level_type[vec] = 1; }
void pm_sci_enable(cpu_t *c) { P_(c)->sci_mask = 0xF; }   /* THR/TJB echo peer */
int pm_sci_reply(cpu_t *c, int i, const uint8_t *data, int n) {
    pm_t *p = P_(c);
    if (i < 0 || i >= 4 || n < 1 || n > (int)sizeof(p->sci[i].reply)) return -1;
    sci_t *s = &p->sci[i];
    memcpy(s->reply, data, n);
    s->reply_len = n; s->reply_pos = 0;
    p->sci_mask |= 1u << i;
    return 0;
}
void pm_adc_live(cpu_t *c, int unit, int ch, int v) { P_(c)->adc[unit].live[ch] = v; }
void pm_adc_vmode(cpu_t *c, int unit, int mode) { P_(c)->adc[unit].vmode = mode; }
void pm_set_clock(cpu_t *c, i64 base_sys, i64 base_cyc, u32 ccdr, u32 pbcdr) {
    pm_t *p = P_(c); p->base_sys = base_sys; p->base_cyc = base_cyc; p->ccdr = ccdr; p->pbcdr = pbcdr;
    p->cpu_div = 1 << (ccdr & 3); p->mtu_div = 1 << (pbcdr & 3); p->pba_div = 1 << ((pbcdr >> 24) & 3); p->pbb_div = 1 << ((pbcdr >> 28) & 3);
    mtu_invalidate(p);
}
void pm_set_consts(cpu_t *c, i64 can_frame_ticks, i64 dma_bcyc) { P_(c)->can_frame_ticks = can_frame_ticks; P_(c)->dma_bcyc = dma_bcyc; }
void pm_set_pycb(cpu_t *c, pm_pycb_t cb) { P_(c)->pycb = cb; }
void pm_port_def(cpu_t *c, u32 addr_r, u32 mask, u32 fnbase, int has_fn) {
    pm_t *p = P_(c); port_t *pt = &p->port[p->nport++]; pt->addr_r = addr_r; pt->mask = mask; pt->fnbase = fnbase; pt->has_fn = has_fn;
    for (int b = 0; b < 16; b++) pt->fn_idx[b] = has_fn ? h_get(p->rh, fnbase + b) : -1;
}
void pm_pin(cpu_t *c, int port, int bit, int kind, i64 val) { P_(c)->port[port].pin_kind[bit] = kind; P_(c)->port[port].pin_val[bit] = val; }
void pm_pin_input(cpu_t *c, int port, int bit, i64 val) { P_(c)->port[port].pin_in[bit] = 1; P_(c)->port[port].pin_in_val[bit] = val; }
void pm_set_wdt(cpu_t *c, int valid, i64 deadline) { P_(c)->wdt_valid = valid; P_(c)->wdt_deadline = deadline; }
void pm_set_max(cpu_t *c, int has, i64 max_sys) { P_(c)->has_max = has; P_(c)->max_sys = max_sys; }
void pm_master_setup(cpu_t *c, int i, i64 period, i64 word, i64 lead, i64 trail, i64 frame_start) {
    master_t *m = &P_(c)->sbi[i].ms; m->present = 1; m->period = period; m->word = word; m->lead = lead; m->trail = trail; m->frame_start = frame_start;
}
void pm_master_data(cpu_t *c, int i, const u32 *d, int n, int on_frame) {
    master_t *m = &P_(c)->sbi[i].ms; if (n > 64) n = 64; memcpy(m->data, d, 4 * n); m->n = n; m->on_frame = on_frame;
}
void pm_master_wait(cpu_t *c, int i, int on, u32 req_port, int req_bit) {   /* request-driven peer, see sbi_advance */
    master_t *m = &P_(c)->sbi[i].ms; m->wait_slave = on; m->req_port = req_port; m->req_bit = req_bit;
}
/* out: phase k frames words frame_start last underruns ignored frame_rx data[0..n) */
int pm_master_get(cpu_t *c, int i, i64 *out) {
    master_t *m = &P_(c)->sbi[i].ms;
    out[0] = m->phase; out[1] = m->k; out[2] = m->frames; out[3] = m->words; out[4] = m->frame_start; out[5] = m->last;
    out[6] = m->underruns; out[7] = m->ignored; out[8] = m->frame_rx;
    for (int k = 0; k < m->n; k++) out[9 + k] = m->data[k];
    return m->n;
}
void pm_sens_setup(cpu_t *c, const double *at, const double *av, int an, const double *tt, const double *tv, int tn) {
    pm_t *p = P_(c);
    free(p->ang_t); free(p->ang_v); free(p->tq_t); free(p->tq_v);
    p->ang_t = malloc(8 * (an ? an : 1)); p->ang_v = malloc(8 * (an ? an : 1)); p->tq_t = malloc(8 * (tn ? tn : 1)); p->tq_v = malloc(8 * (tn ? tn : 1));
    memcpy(p->ang_t, at, 8 * an); memcpy(p->ang_v, av, 8 * an); memcpy(p->tq_t, tt, 8 * tn); memcpy(p->tq_v, tv, 8 * tn);
    p->ang_n = an; p->tq_n = tn; p->sens_on = 1;
}
void pm_sens_params(cpu_t *c, double ke, double phase, double a_res, double F, int has_tmap, double start, double V0, double K, double boot,
                    int use_torque, int use_resolver) {
    pm_t *p = P_(c); p->ke = ke; p->phase = phase; p->a_res = a_res; p->F = F; p->has_tmap = has_tmap; p->start = start; p->V0 = V0; p->K = K;
    p->boot = boot; p->use_torque = use_torque; p->use_resolver = use_resolver;
    if (!p->mot_push) { p->mot_ke = ke; p->mot_phase = phase; }     /* CURRENT: motor angle follows the resolver model */
}
void pm_motor_params(cpu_t *c, int on, double R, double L, double lam, double G, double thoff, i64 dtmax, u32 mask) {
    pm_t *p = P_(c); p->mot_on = on; p->mR = R; p->mL = L; p->mLam = lam; p->mG = G; p->mThOff = thoff; p->mDtMax = dtmax; p->mMask = mask;
}
void pm_motor_push(cpu_t *c, i64 t0, double th0, double w, double ke, double phase) {
    pm_t *p = P_(c); p->mot_push = 1; p->push_t0 = t0; p->push_th = th0; p->push_w = w; p->mot_ke = ke; p->mot_phase = phase;
}
void pm_motor_enaddr(cpu_t *c, u32 addr) { P_(c)->mEnAddr = addr; }   /* FAMILY_CURRENT */
void pm_motor_ext(cpu_t *c, int mode, double vbus) { pm_t *p = P_(c); p->mot_ext = mode; p->mot_vext = vbus; }   /* TJB_POWER */
u32 pm_port_latch(cpu_t *c, u32 addr_r, int which) {   /* TJB_POWER: side-effect-free PiR / PiDR latch read (no pin evaluation) */
    pm_t *p = P_(c); for (int k = 0; k < p->nport; k++) if (p->port[k].addr_r == addr_r) return which ? p->port[k].dr : p->port[k].pr;
    return 0xFFFFFFFFu;
}
void pm_motor_get(cpu_t *c, double *out) { pm_t *p = P_(c); out[0] = p->mot_id; out[1] = p->mot_iq; out[2] = (double)p->mot_nint; out[3] = (double)p->mot_t; }
void pm_supply_params(cpu_t *c, int on, double ramp, double vmain, double pre, double t0, double t1, double t2) {
    pm_t *p = P_(c); p->sup_on = on; p->sup_ramp = ramp; p->sup_vmain = vmain; p->sup_pre = pre; p->sup_tau[0] = t0; p->sup_tau[1] = t1; p->sup_tau[2] = t2;
}
double pm_supply_v(cpu_t *c) { return P_(c)->sup_v; }
static double *dup_dbl(double *old, const double *src, int n) { free(old); if (!n) return NULL; old = malloc(8 * n); memcpy(old, src, 8 * n); return old; }
void pm_mazda_sensors(cpu_t *c, const double *tt, const double *tv, int tn, const double *at, const double *av, int an,
                      double start, double V0, double K, double clock, double ke, double angle_start, double tq_k, int res_amp) {
    pm_t *p = P_(c);
    p->mz_tt = dup_dbl(p->mz_tt, tt, tn); p->mz_tv = dup_dbl(p->mz_tv, tv, tn); p->mz_tn = tn;
    p->mz_at = dup_dbl(p->mz_at, at, an); p->mz_av = dup_dbl(p->mz_av, av, an); p->mz_an = an;
    p->mz_start = start; p->mz_V0 = V0; p->mz_K = K; p->mz_clock = clock; p->mz_ke = ke; p->mz_angle_start = angle_start;
    p->mz_tq_k = tq_k; p->mz_res_amp = res_amp;
}
i64 pm_mazda_ad(cpu_t *c, int unit, int ch, i64 now) { i64 v; return mz_ad(P_(c), unit, ch, now, &v) ? v : -1; }   /* tests */
u64 pm_sens_nres(cpu_t *c) { return P_(c)->n_res; }
void pm_sens_set_nres(cpu_t *c, u64 n) { P_(c)->n_res = n; }
int pm_err(cpu_t *c, char *buf, int cap, u32 *acc) {
    pm_t *p = P_(c); if (!p->err) return 0;
    snprintf(buf, cap, "%s", p->msg); acc[0] = p->acc_a; acc[1] = p->acc_n; acc[2] = p->acc_w; return p->err_kind ? p->err_kind : 1;
}
void pm_clear_err(cpu_t *c) { P_(c)->err = 0; P_(c)->err_kind = 0; P_(c)->msg[0] = 0; }
void pm_strict(cpu_t *c, const char *msg) { strict(P_(c), "%s", msg); }
void pm_sync(cpu_t *c) { pm_t *p = P_(c); pm_advance_all(p, now_(p), 0); intc_update(p); }
void pm_advance_all_ext(cpu_t *c) { pm_t *p = P_(c); pm_advance_all(p, now_(p), 0); }
void pm_resched(cpu_t *c) { pm_reschedule(P_(c)); }
i64 pm_next(cpu_t *c) { i64 t = pm_next_event(P_(c)); return t == NONE_T ? -1 : t; }
void pm_intc_update(cpu_t *c) { intc_update(P_(c)); }
void pm_on_accept(cpu_t *c, int vec) { intc_on_accept(P_(c), vec); intc_update(P_(c)); }
int pm_accepted(cpu_t *c, int *vecs, u64 *cnts) {
    pm_t *p = P_(c); for (int k = 0; k < p->nacc_order; k++) { vecs[k] = p->acc_order[k]; cnts[k] = p->accepted[p->acc_order[k]]; } return p->nacc_order;
}
u32 pm_reg_read(cpu_t *c, u32 a, int n) {
    pm_t *p = P_(c); int i = h_get(p->rh, a); if (i < 0) { strict(p, "pm_reg_read %#x not a register", a); return 0; }
    return dev_read(p, p->reg[i].owner, a, n);
}
void pm_reg_write(cpu_t *c, u32 a, int n, u32 v) {
    pm_t *p = P_(c); int i = h_get(p->rh, a); if (i < 0) { strict(p, "pm_reg_write %#x not a register", a); return; }
    dev_write(p, p->reg[i].owner, a, n, v);
}
void pm_mtu_invalidate(cpu_t *c) { mtu_invalidate(P_(c)); }
int pm_tioc0a(cpu_t *c) { return mtu_tioc0a(P_(c)); }
void pm_tjb_adcsync(cpu_t *c, int on) { pm_t *p = P_(c); p->adcsync = on; p->tioc_eval_t = -1; }   /* TJB ADC sync opt-in */
int pm_pg01(cpu_t *c, int i) { return sbi_pg01(P_(c), i); }
void pm_can_inject(cpu_t *c, int ci, int n, const i64 *t, const u32 *ident, const uint8_t *ext, const uint8_t *rtr, const uint8_t *dlc, const uint8_t *data) {
    can_t *cn = &P_(c)->can[ci];
    int pend = cn->rx_n - cn->rx_pos, tot = pend + n;
    canfr_t *nf = malloc(sizeof(canfr_t) * (tot ? tot : 1));
    if (pend) memcpy(nf, cn->rx + cn->rx_pos, sizeof(canfr_t) * pend);
    for (int k = 0; k < n; k++) { canfr_t *f = &nf[pend + k]; f->t = t[k]; f->ident = ident[k]; f->ext = ext[k]; f->rtr = rtr[k]; f->dlc = dlc[k];
        memcpy(f->data, data + 8 * k, 8); }
    for (int i = 1; i < tot; i++) {                       /* stable sort by t (Python list.sort key=t) */
        canfr_t x = nf[i]; int j = i - 1;
        if (nf[j].t <= x.t) continue;
        int lo = 0, hi = i; while (lo < hi) { int mid = (lo + hi) / 2; if (nf[mid].t <= x.t) lo = mid + 1; else hi = mid; }
        memmove(&nf[lo + 1], &nf[lo], sizeof(canfr_t) * (i - lo)); nf[lo] = x; (void)j;
    }
    free(cn->rx); cn->rx = nf; cn->rx_n = tot; cn->rx_cap = tot; cn->rx_pos = 0;
}
int pm_can_rlog(cpu_t *c, int ci, int start, int cap, u32 *ident, uint8_t *ext, uint8_t *outcome) {
    can_t *cn = &P_(c)->can[ci]; int n = 0;
    for (int k = start; k < cn->rlog_n && n < cap; k++, n++) { ident[n] = cn->rlog[k].ident; ext[n] = cn->rlog[k].ext; outcome[n] = cn->rlog[k].outcome; }
    return n;
}
int pm_can_tx(cpu_t *c, int ci, int start, int cap, i64 *t, int *j, uint8_t *mb) {
    can_t *cn = &P_(c)->can[ci]; int n = 0;
    for (int k = start; k < cn->tx_n && n < cap; k++, n++) { t[n] = cn->tx[k].t; j[n] = cn->tx[k].j; memcpy(mb + 16 * n, cn->tx[k].mb, 16); }
    return n;
}
int pm_can_counts(cpu_t *c, int ci, int *out) { can_t *cn = &P_(c)->can[ci]; out[0] = cn->rlog_n; out[1] = cn->tx_n; out[2] = cn->rx_n - cn->rx_pos; return 0; }
int pm_notes(cpu_t *c, u64 *steps, u32 *pc, int *kind, u32 *abc) {
    pm_t *p = P_(c); int n = p->nnotes;
    for (int k = 0; k < n; k++) { steps[k] = p->notes[k].steps; pc[k] = p->notes[k].pc; kind[k] = p->notes[k].kind;
        abc[3 * k] = p->notes[k].a; abc[3 * k + 1] = p->notes[k].b; abc[3 * k + 2] = p->notes[k].c; }
    p->nnotes = 0; return n;
}
/* statistics: what = 0 mtu_events[i], 1 dma_completions[i], 2 dma_requests[i], 3 cmt_fired[i], 4 adc scans[i],
   5 adc0 unknown[i], 6 adc1 unknown[i], 7 ports_unknown, 8 c_reads, 9 sbi tx_words[i] */
u64 pm_stat(cpu_t *c, int what, int i) {
    pm_t *p = P_(c);
    switch (what) {
    case 0: return p->mtu_events[i & 3]; case 1: return p->dma_completions[i & 7]; case 2: return p->dma_requests[i & 255];
    case 3: return p->cmt_fired[i % 6]; case 4: return p->adc[i & 1].scans; case 5: return p->adc[0].unknown[i % 48];
    case 6: return p->adc[1].unknown[i % 48]; case 7: return p->ports_unknown; case 8: return p->c_reads; case 9: return p->sbi[i & 3].tx_words;
    case 10: return p->n_loops; case 11: return p->n_resched; case 12: return p->n_access;
    }
    return 0;
}
