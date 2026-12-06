"""SH72A0 peripheral models for the Clarity EPS firmware-in-the-loop emulator (milestone M2).

Every behaviour cites the Renesas "SH72A2 Group, SH72A0 Group User's Manual: Hardware" R01UH0164EJ0100 (Rev.1.00)
by section / register / bit name.  Rule: model only what the boot touches; anything the models cannot justify is a
strict stop (the access callback returns None -> the C core faults "unmapped").

Interface (kept small so the models can move to C later):
    m = Machine(cpu, image_bytes)       # cpu: sh2a.CPU; registers m as the peripheral callback
    m(addr, size, is_write, value)      # the callback (returns value / 0, or None = strict fault)
    m.now()                             # virtual time in system-clock ticks (f(SYS))
    m.next_event()                      # earliest system-clock tick at which some model changes interrupt state
    m.sync()                            # bring all models up to now(), recompute the INTC request into the core
    m.on_irq_accepted(vec)              # core accepted vec (edge-type IR cleared, §8.3.9)
Time base: the C core counts CPU cycles (manual cycle counts).  f(SYS) ticks = cycles * CPUD divisor, re-based on every
CCDR write (§5.2.6).  All peripheral time is derived from f(SYS) ticks.
"""
import os, re, json, collections, math

H = os.path.dirname(os.path.abspath(__file__))
MANUAL = os.environ.get("SH2A_MANUAL", "")        # optional: text extract of the SH72A0 manual (only to regenerate the register DB)
REGDB_CACHE = os.path.join(H, "sh72a0_regdb.json")

# ------------------------------------------------------------------------------------------------ placeholders
# Values the manual cannot give (external circuitry / analog). Each is listed in M2_RESULTS.md.
PLACEHOLDERS = {
    "XIN_HZ": (10_000_000, "Main clock f(XIN): manual Table 5.1 allows 8 or 10 MHz; 10 MHz chosen so f(SYS)=8*XIN=80 MHz "
                           "(SH72A0 PLL x8, §5.3.3) matches the 80 MHz CPU clock noted for the app (CCDR=0x00)."),
}
XIN_HZ = PLACEHOLDERS["XIN_HZ"][0]
# FAMILY (2026-11-19, additive, opt-in): the CR-V/Insight images (TLA-A040/A220, TXM-A040) program every timer for a
# 100 MHz f(SYS) (MTU0 GRD 4999 vs 3999 on Clarity/Civic/THR family; logged 0x18F 100 Hz / 0x1AB 50 Hz), so they run
# with SH2A_XIN_HZ=12500000. Unset = 10 MHz (Clarity default, unchanged). NOTE: periph_core.c MOT_F (motor/supply
# model seconds) stays 80 MHz. See lab/sh2a_family_emulation_20261119/REPORT.md.
if os.environ.get("SH2A_XIN_HZ"): XIN_HZ = int(os.environ["SH2A_XIN_HZ"])

# Addresses the firmware WRITES that are absent from the manual's register tables. Writes are accepted and logged;
# any READ of them is a strict stop.
WRITE_SINKS = {
    0xFF46E262: "loader writes H'F1 (unlock key) here right before SLCR1/PDWSSLx (SPR2-protected, §5.2.2) and later "
                "relocks; the manual lists SPR2 at H'FF46E263. Undocumented address -> write sink.",
}
F_SYS = 8 * XIN_HZ          # §5.3.3: f(PLL) = 8 x f(XIN) on SH72A0; §5.4: f(SYS) = f(PLL)


# ------------------------------------------------------------------------------------------------ register DB
def load_regdb():
    """Parse every register-summary row of the manual: name, symbol, after-reset value, address, access sizes."""
    if os.path.exists(REGDB_CACHE) and (not os.path.exists(MANUAL) or os.path.getmtime(REGDB_CACHE) > os.path.getmtime(MANUAL)):
        try:
            d = json.load(open(REGDB_CACHE)); return {int(k): tuple(v) for k, v in d.items()}
        except Exception:
            pass
    pat = re.compile(r"^\s*(.+?)\s{2,}([A-Z][A-Z0-9_]*[A-Z0-9])\s+(?:(?:R/W|R|W)\S*\s+)?"
                     r"(H'[0-9A-Fx ]+?|Undefined|\*\d|—)(?:\s*\*\d)?\s+H'(F[F]\w\w \w\w\w\w)\s+([0-9/,* ]+)")
    regs = {}
    for i, l in enumerate(open(MANUAL, errors="replace")):
        if "H'F" not in l: continue
        m = pat.match(l)
        if not m: continue
        name, sym, rst, addr, sz = m.groups()
        a = int(addr.replace(" ", ""), 16)
        rst = rst.replace(" ", "")
        if rst.startswith("H'"): rst = rst[2:]
        sizes = sorted({int(x) for x in re.findall(r"\d+", sz)} & {8, 16, 32})
        if not sizes: continue
        if rst in ("—", "*1", "*2"):               # write-only / footnoted reset: width = smallest access size
            width = min(sizes); rst = "Undefined" if rst != "—" else "0" * (width // 4)
        else:
            width = {2: 8, 4: 16, 8: 32}.get(len(rst), max(sizes)) if rst != "Undefined" else max(sizes)
        if a not in regs: regs[a] = [sym, rst, width // 8, name.strip(), i + 1, max(sizes) // 8]
    # Some rows print an 8-bit-looking reset value for a register whose bit figure is wider (e.g. PBAN H'FFFFA938 is
    # b15-b0, access 8,16). If the maximum access size is wider and no other register occupies the extra bytes, use it.
    for a, r in regs.items():
        if r[5] > r[2] and a % r[5] == 0 and not any((a + k) in regs for k in range(r[2], r[5])):
            r[2] = r[5]
    for a, r in regs.items():                     # §13.2.2/§13.2.3 bit figures: PiR / PiDR are 16-bit registers
        if 0xFF464000 <= a < 0xFF464040: r[2] = 2
    addrs = sorted(regs)
    for k, a in enumerate(addrs[:-1]):             # never let a register overlap the next listed one
        gap = addrs[k + 1] - a
        if regs[a][2] > gap and gap in (1, 2): regs[a][2] = gap
    regs = {a: tuple(r[:5]) for a, r in regs.items()}
    json.dump({str(k): v for k, v in regs.items()}, open(REGDB_CACHE, "w"))
    return regs


def reset_value(rst):
    """After-reset value; 'x' (undefined) bits read as 0 and are reported by the caller."""
    if rst == "Undefined": return 0
    return int(rst.replace("x", "0").replace("X", "0"), 16)


# ------------------------------------------------------------------------------------------------ base classes
FAST_READS = True      # M4: let the C core serve polled MTU counters / ADnCSR / PGR between events (perf only)
C_PERIPH = True        # SPEED: run INTC/MTU/DMAC/CMT/ports/latch/SBI/ADC/CAN and the event loop in periph_core.c (perf only;
                       # False = the pure-Python models below, the behaviour reference)


class StrictStop(Exception):
    pass


class Device:
    """A peripheral owning a set of registers. read/write take the register start address and its full width."""
    name = "dev"
    def __init__(self, m): self.m = m
    def read(self, a, n): raise NotImplementedError
    def write(self, a, n, v): raise NotImplementedError
    def advance(self, now): pass          # bring state up to system tick `now`
    def next_event(self): return None     # system tick of next state change that matters for interrupts/DMA


class Latch(Device):
    """Plain read/write register file: reads return the last written value, else the manual's after-reset value.
    Used only for configuration registers whose read-back is ordinary R/W storage per the manual's bit tables
    (port function/direction, protect registers, mode registers of idle peripherals)."""
    name = "latch"
    def __init__(self, m):
        super().__init__(m); self.v = {}
    def read(self, a, n):
        if a in self.v: return self.v[a]
        return reset_value(self.m.regdb[a][1]) if a in self.m.regdb else 0
    def write(self, a, n, v): self.v[a] = v


# ------------------------------------------------------------------------------------------------ clock (§5)
class Clock(Device):
    """§5.2.6 CCDR (H'FF46E804): CPUD[1:0] b1-b0, BUSD[1:0] b5-b4: divide f(SYS) by 1/2/4/8. After reset H'22 (/4).
    §5.2.7 PBCDR (H'FF46E808): PBBD b29-28, PBAD b25-24, PBCD b21-20 (/2,/4,/8), MTUD b1-b0 (/1,/2,/4,/8).
            After reset H'33330002. b17-16 read as 1.
    §5.2.8 PBCCR (H'FF46E81C): STPADC b14, STPCMT b13, STPLIN b11 (1 = bus clock stopped).
    §5.2.x CPR (H'FF46E860): protect register for the above (write-only key sequence; modeled as storage, see notes).
    Each divider change re-bases the cycles->f(SYS) conversion so earlier time keeps its old ratio."""
    name = "clock"
    CCDR, PBCDR, PBCCR, CPR, CMTCCR = 0xFF46E804, 0xFF46E808, 0xFF46E81C, 0xFF46E860, 0xFF46E812
    def __init__(self, m):
        super().__init__(m)
        self.ccdr, self.pbcdr, self.pbccr = 0x22, 0x33330002, 0x0000
        self.other = {}
        self.base_sys = 0; self.base_cyc = 0
    @property
    def cpu_div(self): return 1 << (self.ccdr & 3)
    @property
    def mtu_div(self): return 1 << (self.pbcdr & 3)
    @property
    def pba_div(self): return 1 << ((self.pbcdr >> 24) & 3)
    @property
    def pbb_div(self): return 1 << ((self.pbcdr >> 28) & 3)
    def f_cpu(self): return F_SYS / self.cpu_div
    def now(self):
        return self.base_sys + (self.m.cpu.s.cycles - self.base_cyc) * self.cpu_div
    def sys_to_cycles(self, t):
        """CPU cycle count at which f(SYS) tick t is reached (ceil)."""
        d = t - self.base_sys
        if d <= 0: return self.m.cpu.s.cycles
        return self.base_cyc + -(-d // self.cpu_div)
    def _rebase(self):
        self.base_sys = self.now(); self.base_cyc = self.m.cpu.s.cycles
    def read(self, a, n):
        if a == self.CCDR: return self.ccdr
        if a == self.PBCDR: return self.pbcdr
        if a == self.PBCCR: return self.pbccr
        return self.other.get(a, reset_value(self.m.regdb[a][1]))
    def write(self, a, n, v):
        if a == self.CCDR:
            cpud, busd = v & 3, (v >> 4) & 3
            self.m.advance_all()            # peripherals catch up at the old ratio
            self._rebase(); self.ccdr = v & 0x33
            self.m._push_clock()
            self.m.note(f"CCDR={v:#04x}: f(CPU)=f(SYS)/{1 << cpud} = {F_SYS / (1 << cpud) / 1e6:g} MHz, f(BUS)=/{1 << busd}")
        elif a == self.PBCDR:
            self.m.advance_all(); self.m.mtu.invalidate()
            self.pbcdr = (v & 0x33330003) | 0x00030000   # b17-16 read as 1
            self.m._push_clock()
            self.m.note(f"PBCDR={v:#010x}: f(MTU)=f(SYS)/{self.mtu_div}={F_SYS / self.mtu_div / 1e6:g} MHz, "
                        f"f(PBA)=/{self.pba_div}, f(PBB)=/{self.pbb_div}")
        elif a == self.PBCCR:
            self.pbccr = v & 0x6800
        else:
            self.other[a] = v


# ------------------------------------------------------------------------------------------------ INTC (§8)
class INTC(Device):
    """§8.3.9 IRi (H'FFFD9800 + (i-102)): b0 IR. Edge type: set by request, cleared by writing 0 or on acceptance.
                                         Level type: follows the source flag, writes invalid.
    §8.3.10 ICRi (H'FFFD999A + 2*(i-102)): b15 INTEN (reset 1), IPR[3:0] b3-b0 (reset 0; level 0 = masked, §8.4).
    §8.3.6 BCR (H'FFFD940E), §8.3.7 BNR (H'FFFD9410: BE[1:0] b15-14, BOVE b13, BN[3:0] b3-0 read-only).
    §8.3.1 IPR1-4 (INT pins), §8.3.8 SINTi (software interrupt counters, vectors 94..101, fixed level 8..1).
    Selection (§8.4.11): highest IPR among (IR & INTEN & IPR>0); ties -> lower vector number (Default Priority column
    runs High->Low in vector order within Tables 8.11-8.16). The winner (level, vector) is presented to the core,
    which compares it with SR.IMASK itself."""
    name = "intc"
    BCR, BNR = 0xFFFD940E, 0xFFFD9410
    LEVEL_TYPE = set(range(427, 465)) | {312, 315, 316, 319, 320, 323, 324, 327, 366, 367, 411, 412, 413, 414}
    def __init__(self, m):
        super().__init__(m)
        self.ir = collections.defaultdict(int)       # vec -> IR bit (edge-type latch)
        self.level_src = {}                          # vec -> callable returning current level-type request
        self.icr = {}                                # vec -> ICR value
        self.bcr = 0; self.bnr = 0
        self.sint = [0] * 9
        self.other = {}
        self.accepted = collections.Counter()
        self.reserved_touch = set()
        self._en = None
    def claims(self, a, n):
        """Reserved-vector slots inside the IR/ICR arrays (e.g. ICR110-133) are absent from Table 8.3; the loader
        clears the whole ICR array. Accept 16-bit ICR / 8-bit IR accesses there (no interrupt source exists)."""
        if 0xFFFD999A <= a <= 0xFFFD9C88 and n == 2 and not (a & 1): self.reserved_touch.add(a); return True
        if 0xFFFD9800 <= a < 0xFFFD9978 and n == 1: self.reserved_touch.add(a); return True
        return False
    @staticmethod
    def ir_vec(a): return a - 0xFFFD9800 + 102
    @staticmethod
    def icr_vec(a): return (a - 0xFFFD999A) // 2 + 102
    def icr_of(self, vec): return self.icr.get(vec, 0x8000)
    def request(self, vec):
        """Edge-type request from a peripheral (§8.3.9 'Condition to become 1')."""
        if vec in self.LEVEL_TYPE: raise StrictStop(f"edge request on level-type vector {vec}")
        self.ir[vec] = 1
    def is_pending(self, vec):
        if vec in self.level_src: return 1 if self.level_src[vec]() else 0
        return self.ir[vec]
    def read(self, a, n):
        if 0xFFFD9800 <= a < 0xFFFD9978: return self.is_pending(self.ir_vec(a))
        if 0xFFFD999A <= a <= 0xFFFD9C88: return self.icr_of(self.icr_vec(a))
        if a == self.BCR: return self.bcr
        if a == self.BNR: return (self.bnr & 0xE000) | (self.m.cpu.bn() & 0xF)
        if 0xFFFD9412 <= a <= 0xFFFD9419: return self.sint[a - 0xFFFD9412 + 1]
        return self.other.get(a, reset_value(self.m.regdb[a][1]))
    def write(self, a, n, v):
        if 0xFFFD9800 <= a < 0xFFFD9978:
            vec = self.ir_vec(a)
            if vec not in self.level_src and vec not in self.LEVEL_TYPE and not (v & 1): self.ir[vec] = 0
        elif 0xFFFD999A <= a <= 0xFFFD9C88:
            self.icr[self.icr_vec(a)] = v & 0x800F; self._en = None
        elif a == self.BCR:
            self.bcr = v & 0xFFFE; self._bank()
        elif a == self.BNR:
            self.bnr = v & 0xE000; self._bank()
        elif 0xFFFD9412 <= a <= 0xFFFD9419:
            i = a - 0xFFFD9412 + 1
            if v == 1: self.sint[i] = min(0xFF, self.sint[i] + 1)
            elif v == 0: self.sint[i] = max(0, self.sint[i] - 1)
            else: raise StrictStop(f"SINT{i} write {v:#x} (only 0/1 allowed, §8.3.8)")
        else:
            self.other[a] = v
    def _bank(self):
        be = (self.bnr >> 14) & 3
        self.m.cpu.set_bankctl(be, self.bcr, (self.bnr >> 13) & 1)
    def _enabled(self):
        """(vec, level) for every vector with INTEN=1 and IPR>0, ascending vector order (cached; rebuilt on ICR writes).
        Only these can win the selection below, so restricting the scan to them gives the same result (M4 perf)."""
        if self._en is None:
            self._en = [(v, i & 0xF) for v, i in sorted(self.icr.items()) if (i & 0x8000) and (i & 0xF)]
        return self._en
    def select(self):
        best = (0, 0)
        for i in range(8, 0, -1):          # SINTi: vector 102-i, fixed level i (Table 8.11/8.12)
            if self.sint[i]:
                best = (i, 102 - i); break
        ir, ls = self.ir, self.level_src
        for vec, lvl in self._enabled():   # ascending vector: the first vector at the highest level wins (ties -> lower)
            if lvl > best[0] and (ir.get(vec, 0) or (vec in ls and ls[vec]())): best = (lvl, vec)
        return best
    def update(self):
        lvl, vec = self.select()
        self.m.cpu.set_irq(lvl, vec)
    def on_accept(self, vec):
        self.accepted[vec] += 1
        if 102 <= vec and vec not in self.LEVEL_TYPE and vec not in self.level_src:
            self.ir[vec] = 0                 # edge type: cleared when the interrupt is accepted (§8.3.9)
        elif 94 <= vec <= 101:
            pass                             # SINT: counter is decremented by software (§8.3.8)


# ------------------------------------------------------------------------------------------------ MTU-III (§16)
class MTUChannel:
    """One MTU-III channel (normal mode). Counter MTiCNT counts f(MTU)/prescale while CSTi=1 (§16.2.13).
    TPSC tables 16.10-16.13; CCLR tables 16.8/16.9; flags §16.2.7 (TGFx set on MTCNT=MTGRx, TCFV on H'FFFF->H'0000);
    interrupt requests TGIx/TCIV gated by MTiIEN0 (§16.2.6); vectors Table 8.15/8.16 (level type)."""
    PSC = {0: {0: 1, 1: 4, 2: 16, 3: 64},
           1: {0: 1, 1: 4, 2: 16, 3: 64, 6: 256},
           2: {0: 1, 1: 4, 2: 16, 3: 64, 7: 1024},
           3: {1: 4, 2: 16, 3: 64, 4: 256, 5: 1024}}
    def __init__(self, mtu, ch, base, grs, vecs):
        self.mtu, self.ch = mtu, ch
        self.cr = self.md = self.ien = 0
        self.sr = 0xC0
        self.cnt = 0
        self.gr = {g: 0xFFFF for g in grs}
        self.vecs = vecs                     # flag bit -> vector
        self.running = False
        self.t0 = 0                          # sys tick of last counter sync
        self.frac = 0                        # sys ticks accumulated toward next count
    def psc(self):
        tbl = self.PSC[self.ch if self.ch in (0, 1, 2) else 3]
        tp = self.cr & 7
        if tp not in tbl: raise StrictStop(f"MT{self.ch}CR TPSC={tp} (external clock / cascade) not modeled")
        return tbl[tp]
    def tick_len(self):
        ck = self.mtu.m.clock
        if self.ch not in (0, 1, 2) and (self.cr & 7) == 0:
            return ck.pbb_div                # Table 16.13: TPSC=000 counts peripheral clock B
        return ck.mtu_div * self.psc()
    def period(self):
        cclr = (self.cr >> 5) & 7
        if self.ch in (1, 2): cclr &= 3
        g = {1: "A", 2: "B", 5: "C", 6: "D"}.get(cclr)
        if cclr in (3, 7): return self._sync_period(), None
        if g is None: return 0x10000, None
        return self.gr[g] + 1, g
    SYNC_BIT = {0: 0, 1: 1, 2: 2, 3: 6, 4: 7}
    def _sync_period(self):
        """CCLR=011/111 synchronous clearing (§16.2.14 MTSYR): this counter clears whenever another channel of the
        MT0-4 sync group clears on its own TGR compare.  APPROXIMATION: modeled as the master's period converted to
        this channel's ticks (exact when both counters start together via MTCSYSTR/MTSTR and the ratio is integral);
        the phase of the master clear is not tracked.  No master in the group -> free-run 0x10000."""
        mtu = self.mtu; sy = mtu.sy01234
        b = self.SYNC_BIT.get(self.ch)
        if b is None or not (sy >> b) & 1:
            return 0x10000
        for j, bj in self.SYNC_BIT.items():
            if j == self.ch or not (sy >> bj) & 1: continue
            c = mtu.ch[j]; cc = (c.cr >> 5) & 7
            if j in (1, 2): cc &= 3
            if cc in (1, 2, 5, 6):
                Pm, _ = c.period(); num = Pm * c.tick_len(); tl = self.tick_len()
                if num % tl: raise StrictStop(f"MT{self.ch} sync-clear by MT{j}: period ratio not integral")
                return min(num // tl, 0x10000)
        return 0x10000
    def advance(self, now):
        if not self.running:
            self.t0 = now; return
        dt = now - self.t0
        if dt <= 0: return
        tl = self.tick_len()
        total = self.frac + dt
        k = total // tl
        self.frac = total % tl; self.t0 = now
        if k == 0: return
        if self.md & 0xF: raise StrictStop(f"MT{self.ch}MD0 MD={self.md & 0xF} (non-normal mode) not modeled")
        P, clr = self.period()
        c0 = self.cnt
        for g, bit in (("A", 0), ("B", 1), ("C", 2), ("D", 3)):
            if g not in self.gr: continue
            v = self.gr[g]
            if v >= P: continue
            d = (v - c0) % P
            if d == 0: d = P
            if k >= d: self.sr |= 1 << bit          # MTCNT = MTGRx (compare match)
        if clr is None:
            if c0 + k > 0xFFFF: self.sr |= 0x10     # TCFV: H'FFFF -> H'0000
        self.cnt = (c0 + k) % P
    def next_event(self, now):
        """sys tick of the next flag set that would raise an enabled interrupt (or None)."""
        if not self.running: return None
        en = self.ien & 0x1F
        if not en: return None
        tl = self.tick_len(); P, clr = self.period()
        best = None
        for g, bit in (("A", 0), ("B", 1), ("C", 2), ("D", 3)):
            if g not in self.gr or not (en >> bit) & 1 or (self.sr >> bit) & 1: continue
            v = self.gr[g]
            if v >= P: continue
            d = (v - self.cnt) % P or P
            t = now + d * tl - self.frac
            best = t if best is None else min(best, t)
        if (en & 0x10) and clr is None and not (self.sr & 0x10):
            t = now + (0x10000 - self.cnt) * tl - self.frac
            best = t if best is None else min(best, t)
        return best
    def irq_lines(self):
        lines = {}
        for bit, vec in self.vecs.items():
            lines[vec] = bool((self.sr >> bit) & 1 and (self.ien >> bit) & 1)
        return lines


class MTU(Device):
    """§16 MTU-III. Register map Table 16.4-16.7; start registers MT01234STR (CST4,CST3,CST2..0), MT67STR (CST7,CST6),
    MT5STR (§16.2.13). Status flags are 'write 0 to clear after reading 1' (§16.2.7 note *)."""
    name = "mtu"
    SYNC_CHANNELS = (2, 3, 4, 6)
    def __init__(self, m):
        super().__init__(m)
        A, B, C, D = 0, 1, 2, 3
        self.ch = {
            0: MTUChannel(self, 0, 0xFFFF8300, "ABCDEF", {A: 427, B: 428, C: 429, D: 430, 4: 431}),
            1: MTUChannel(self, 1, 0xFFFF8380, "AB", {A: 434, B: 435, 4: 436}),
            2: MTUChannel(self, 2, 0xFFFF8400, "AB", {A: 438, B: 439, 4: 440}),
            3: MTUChannel(self, 3, 0xFFFF8200, "ABCDE", {A: 442, B: 443, C: 444, D: 445, 4: 446}),
            4: MTUChannel(self, 4, 0xFFFF8200, "ABCDEF", {A: 447, B: 448, C: 449, D: 450, 4: 451}),
            6: MTUChannel(self, 6, 0xFFFF9200, "ABCDE", {A: 455, B: 456, C: 457, D: 458, 4: 459}),
            7: MTUChannel(self, 7, 0xFFFF9200, "ABCDEF", {A: 460, B: 461, C: 462, D: 463, 4: 464}),
        }
        self.str01234 = 0; self.str67 = 0; self.sy01234 = 0
        self.other = {}
        self.events = collections.Counter(); self.cg_last = 0; self.cg_origin = 0
        self._cev = None; self._syc = None
        self.tioc0a_level = 0; self.tioc_t0 = 0
        self.buf_pend = None           # CURRENT: sys tick of the first buffer write not yet transferred (None = none)
        self.motor = None              # CURRENT: Motor model advanced to each transfer instant (set by Machine)
        # register address -> (channel, field)
        self.map = {}
        def reg(ch, field, a): self.map[a] = (ch, field)
        for ch, crA, mdA, ienA, srA, cntA, grs in (
                (0, 0xFFFF8300, 0xFFFF8301, 0xFFFF8304, 0xFFFF8305, 0xFFFF8306,
                 {"A": 0xFFFF8308, "B": 0xFFFF830A, "C": 0xFFFF830C, "D": 0xFFFF830E, "E": 0xFFFF8320, "F": 0xFFFF8322}),
                (1, 0xFFFF8380, 0xFFFF8381, 0xFFFF8384, 0xFFFF8385, 0xFFFF8386, {"A": 0xFFFF8388, "B": 0xFFFF838A}),
                (2, 0xFFFF8400, 0xFFFF8401, 0xFFFF8404, 0xFFFF8405, 0xFFFF8406, {"A": 0xFFFF8408, "B": 0xFFFF840A}),
                (3, 0xFFFF8200, 0xFFFF8202, 0xFFFF8208, 0xFFFF822C, 0xFFFF8210,
                 {"A": 0xFFFF8218, "B": 0xFFFF821A, "C": 0xFFFF8224, "D": 0xFFFF8226, "E": 0xFFFF8272}),
                (4, 0xFFFF8201, 0xFFFF8203, 0xFFFF8209, 0xFFFF822D, 0xFFFF8212,
                 {"A": 0xFFFF821C, "B": 0xFFFF821E, "C": 0xFFFF8228, "D": 0xFFFF822A, "E": 0xFFFF8274, "F": 0xFFFF8276}),
                (6, 0xFFFF9200, 0xFFFF9202, 0xFFFF9208, 0xFFFF922C, 0xFFFF9210,
                 {"A": 0xFFFF9218, "B": 0xFFFF921A, "C": 0xFFFF9224, "D": 0xFFFF9226, "E": 0xFFFF9272}),
                (7, 0xFFFF9201, 0xFFFF9203, 0xFFFF9209, 0xFFFF922D, 0xFFFF9212,
                 {"A": 0xFFFF921C, "B": 0xFFFF921E, "C": 0xFFFF9228, "D": 0xFFFF922A, "E": 0xFFFF9274, "F": 0xFFFF9276})):
            reg(ch, "cr", crA); reg(ch, "md", mdA); reg(ch, "ien", ienA); reg(ch, "sr", srA); reg(ch, "cnt", cntA)
            for g, a in grs.items(): reg(ch, "gr" + g, a)
        for ch in self.ch.values():
            vecs = ch.vecs
            for bit, vec in vecs.items():
                m.intc.level_src[vec] = (lambda c=ch, b=bit: bool((c.sr >> b) & 1 and (c.ien >> b) & 1))
    # ---- synchronous carrier group (§16.2.14 MTSY/SYNC, CCLR=011 synchronous clearing; §16.2.10 MT6SYC;
    #      §16.3.8 complementary PWM; §16.2.29 MT4ADSRCR A/D start requests; §16.2.15 MTCSYSTR)
    # While MT0 runs with CCLR=110 (cleared by MT0GRD compare), every channel that is synchronously cleared by it
    # (MT2/MT3/MT4 with CCLR=011 and the corresponding SYNC bit set together with SYNC0; MT6 with MT6SYC.CE0D=1)
    # restarts at each MT0 clear. Complementary-PWM MT3 starts from MT34DTD. The other counters start from zero.
    def _synced(self, i):
        if self._syc is None:
            self._syc = {j: self._synced_compute(j) for j in (0, 1, 2, 3, 4, 6, 7)}
        return self._syc[i]
    def _synced_compute(self, i):
        c = self.ch[i]
        if not self.ch[0].running or ((self.ch[0].cr >> 5) & 7) != 6: return False
        if i == 2:
            return ((c.cr >> 5) & 3) == 3 and (self.sy01234 & 0x05) == 0x05
        if i in (3, 4):
            # CURRENT: the app's AD1 ISR (FUN_44DEA, 0x44E1C/0x44E24) writes MT3CR = MT4CR = 0 (CCLR=000) whenever a
            # compare register is < 0x3D and 0x60 otherwise; with real duties reaching the compare registers (buffer
            # transfer) this now happens. APPROXIMATION: in complementary PWM, CCLR=000 keeps the synchronous carrier law
            # (the emulated carrier is the M2 restart-at-MT0-clear approximation either way; see CURRENT_RESULTS.md).
            cclr = (c.cr >> 5) & 7
            return (cclr == 3 or (cclr == 0 and self._cpwm())) and (self.sy01234 >> (6 if i == 3 else 7)) & 1 and self.sy01234 & 1
        if i == 6:
            return ((c.cr >> 5) & 7) == 3 and (self.other.get(0xFFFF9250, 0) & 0x10) != 0
        return False
    def _period0(self):
        c0 = self.ch[0]; return (c0.gr["D"] + 1) * c0.tick_len()
    def _last_clear(self, t):
        """sys tick of the most recent MT0 clear at or before t (MT0 is periodic: anchor + k*P)."""
        c0 = self.ch[0]
        anchor = c0.t0 - (c0.cnt * c0.tick_len() + c0.frac)
        P = self._period0()
        return anchor + ((t - anchor) // P) * P
    def _cpwm(self):
        return 0xD <= (self.ch[3].md & 0xF) <= 0xF
    def _cnt_synced(self, i, now):
        ph = now - self._last_clear(now)
        c = self.ch[i]; tl = c.tick_len(); k = ph // tl
        if i in (3, 4) and self._cpwm():
            tcdr = self.other.get(0xFFFF8214, 0xFFFF)
            u = k if k <= tcdr else max(0, 2 * tcdr - k)
            return (u + (self.other.get(0xFFFF8216, 0) if i == 3 else 0)) & 0xFFFF
        if i in (3, 4) and (self.ch[i].md & 0xF):
            raise StrictStop(f"MT{i} synchronous clearing in MD={self.ch[i].md & 0xF:#x} not modeled")
        return k & 0xFFFF
    def _carrier_events(self):
        """(offset_ticks_after_MT0_clear, action) for every consumer-relevant event in one MT0 period (cached;
        invalidated by any MTU or clock register write and by ADC trigger-configuration writes)."""
        if self._cev is not None: return self._cev
        self._cev = self._carrier_events_compute(); return self._cev
    def _carrier_events_compute(self):
        ev = []
        P = self._period0()
        if self._synced(4) and self._synced(3) and self._cpwm():
            tl = self.ch[4].tick_len(); tcdr = self.other.get(0xFFFF8214, 0xFFFF)
            adsr = self.other.get(0xFFFF8240, 0)
            sea = self.other.get(0xFFFF8244, 0xFFFF); seb = self.other.get(0xFFFF8246, 0xFFFF)
            if adsr & 0x0F: raise StrictStop("MT4ADSRCR interrupt-skipping link bits not modeled")
            cand = []
            if adsr & 0x80 and sea <= tcdr: cand.append((sea, "TRG4AN"))
            if adsr & 0x40 and sea <= tcdr: cand.append((2 * tcdr - sea, "TRG4AN"))
            if adsr & 0x20 and seb <= tcdr: cand.append((seb, "TRG4BN"))
            if adsr & 0x10 and seb <= tcdr: cand.append((2 * tcdr - seb, "TRG4BN"))
            for k, name in cand:
                off = k * tl
                if off < P: ev.append((off, ("ad", name)))
            if self.ch[3].ien & 1 or self.ch[4].ien & 0x10:
                raise StrictStop("complementary-PWM TGIA3/TCIV4 interrupts enabled: not modeled")
        for i in (2, 6):
            c = self.ch[i]
            if not self._synced(i) or c.md & 0xF: continue
            off = (c.gr["A"] + 1) * c.tick_len()     # count after MTCNT=MTGRA (§16.2.7)
            if c.ien & 0x80 and off < P: ev.append((off, ("ad", f"TRGA{i}N")))
            if c.ien & 0x1F: raise StrictStop(f"MT{i} TGI interrupts in synchronous mode not modeled")
        return sorted(ev)
    def advance(self, now):
        for i, c in self.ch.items():
            if self._synced(i): continue
            c.advance(now)
        if self.ch[0].running and any(self._synced(i) for i in self.SYNC_CHANNELS):
            evs = self._carrier_events()
            if evs:
                t = self.cg_last
                while True:
                    nxt = self._next_carrier(t, evs)
                    if nxt is None or nxt[0] > now: break
                    t = nxt[0]; self._fire(nxt[1])
                self.cg_last = now
    def _next_carrier(self, after, evs):
        P = self._period0(); base = self._last_clear(after) if after >= self.cg_origin else self.cg_origin
        best = None
        for k in (0, 1):
            b = base + k * P
            for off, act in evs:
                t = b + off
                if t > after and (best is None or t < best[0]): best = (t, act)
            if best: return best
        return best
    def _fire(self, act):
        kind, name = act
        self.events[name] += 1
        if kind == "ad":
            for adc in self.m.adcs: adc.mtu_trigger(name)
    def next_event(self):
        now = self.m.now()
        ts = [t for i, c in self.ch.items() if not self._synced(i) for t in [c.next_event(now)] if t is not None]
        if self.ch[0].running and any(self._synced(i) for i in self.SYNC_CHANNELS):
            evs = self._carrier_events()
            if evs:
                n = self._next_carrier(max(now, self.cg_last), evs)
                if n: ts.append(n[0])
        return min(ts) if ts else None
    def tioc0a(self):
        """TIOC0A pin level (Table 16.16, MT0IOCR0.IOA): initial level on the IOCR write, then 0/1/toggle at each
        MT0GRA compare match."""
        ioa = self.other.get(0xFFFF8302, 0) & 0xF
        if ioa in (0, 4) or ioa & 8: return self.tioc0a_level
        c0 = self.ch[0]
        if not c0.running: return self.tioc0a_level
        now = self.m.now(); c0.advance(now)
        tl = c0.tick_len(); P = (c0.gr["D"] + 1); g = c0.gr["A"]
        n = (now - self.tioc_t0) // (P * tl)          # completed periods since IOCR write (approx. start alignment)
        last = self._last_clear(now); within = (now - last) // tl
        matches = n + (1 if within > g else 0)
        init = 1 if ioa & 4 else 0
        if matches == 0: return init
        mode = ioa & 3
        return 0 if mode == 1 else 1 if mode == 2 else init ^ (matches & 1)
    # ---- CURRENT: complementary-PWM buffer transfer (§16.3.8; MT3MD0 MD=1101 "complementary PWM mode 1, transfer at
    # crest", the value the app writes: MT3MD0 = 0x3D). The CPU writes the duty buffers MT3GRD, MT4GRC, MT4GRD (app
    # FUN_3505E, 0x3505E); at each crest (MT4CNT = MT34CD, MT3CNT = MT34CD + MT34DTD) the hardware copies them to the
    # compare registers MT3GRB, MT4GRA, MT4GRB that drive the outputs (and that the AD1 ISR reads back at 0x44E78..8E).
    # Modeled lazily: a transfer is due at the first crest after the first buffer write since the last transfer and is
    # applied when the compare registers are next read, a buffer is written or the motor model needs the duties.
    BUF_PAIRS = ((3, "D", "B"), (4, "C", "A"), (4, "D", "B"))
    def _crest_after(self, t):
        tcdr = self.other.get(0xFFFF8214, 0xFFFF)
        c = self._last_clear(t) + tcdr * self.ch[4].tick_len()
        if c <= t: c += self._period0()
        return c
    def buf_sync(self, now):
        if self.buf_pend is None: return
        c = self._crest_after(self.buf_pend)
        if c > now: return
        if self.motor is not None: self.motor.integrate(c)
        for ch, src, dst in self.BUF_PAIRS: self.ch[ch].gr[dst] = self.ch[ch].gr[src]
        self.buf_pend = None
    def _buf_active(self):
        return self.ch[0].running and self._synced(3) and self._synced(4) and self._cpwm()
    def _set_run(self):
        now = self.m.now()
        # channels that follow the MT0 carrier are not advanced on their own: when this write stops or starts them
        # together with MT0, take their counter from the carrier law as it was before the write
        syn = {i: self._cnt_synced(i, now) for i in (2, 3, 4, 6) if self.ch[i].running and self._synced(i)}
        self.invalidate()
        if not self.ch[0].running and (self.str01234 & 1): self.cg_last = now; self.cg_origin = now
        for i, bit in ((0, 0), (1, 1), (2, 2), (3, 6), (4, 7)):
            c = self.ch[i]; r = bool((self.str01234 >> bit) & 1)
            if r != c.running:
                if i in syn: c.cnt = syn[i]
                else: c.advance(now)
                c.running = r; c.t0 = now; c.frac = 0
                if r and not self._synced(i): c.tick_len(); c.period()  # validate config at start (strict)
        for i, bit in ((6, 6), (7, 7)):
            c = self.ch[i]; r = bool((self.str67 >> bit) & 1)
            if r != c.running:
                if i in syn: c.cnt = syn[i]
                else: c.advance(now)
                c.running = r; c.t0 = now; c.frac = 0
                if r and not self._synced(i): c.tick_len(); c.period()
    def read(self, a, n):
        self.advance(self.m.now())
        if a == 0xFFFF8280: return self.str01234
        if a == 0xFFFF9280: return self.str67
        if a in self.map:
            ch, f = self.map[a]; c = self.ch[ch]
            if f == "cr": return c.cr
            if f == "md": return c.md
            if f == "ien": return c.ien
            if f == "sr":
                c._sr_read = c.sr; return c.sr
            if f == "cnt":
                if self._synced(ch): return self._cnt_synced(ch, self.m.now())
                return c.cnt
            if ch in (3, 4): self.buf_sync(self.m.now())
            return c.gr[f[2]]
        if a == 0xFFFF8281: return self.sy01234
        if a == 0xFFFF8282: return 0                      # MTCSYSTR auto-clears (§16.2.15 note)
        return self.other.get(a, reset_value(self.m.regdb[a][1]))
    def invalidate(self): self._cev = None; self._syc = None
    def fast_spec(self, a, n, r):
        """M4 fast-read cache: a free-running normal-mode counter is published to the C core in closed form
        (same law as MTUChannel.advance; flags are caught up by the next Python advance, which is cumulative)."""
        f = self.map.get(a)
        if not f or f[1] != "cnt" or n != 2: return None
        ch, c = f[0], self.ch[f[0]]
        if self._synced(ch): return None
        if not c.running: return ("const", r, 0)
        if c.md & 0xF: return None
        P, clr = c.period()
        return ("lin", c.cnt, c.t0, c.frac, c.tick_len(), P)
    def write(self, a, n, v):
        self.advance(self.m.now())
        self.invalidate()
        if a == 0xFFFF8280: self.str01234 = v & 0xC7; self._set_run(); return
        if a == 0xFFFF9280: self.str67 = v & 0xC0; self._set_run(); return
        if a == 0xFFFF8281: self.sy01234 = v & 0xC7; return
        if a == 0xFFFF8282:                               # MTCSYSTR: SCHi=1 sets CSTi (§16.2.13 note, §16.2.15)
            m01234 = {7: 0, 6: 1, 5: 2, 4: 6, 3: 7}; m67 = {1: 6, 0: 7}
            for b, cst in m01234.items():
                if (v >> b) & 1: self.str01234 |= 1 << cst
            for b, cst in m67.items():
                if (v >> b) & 1: self.str67 |= 1 << cst
            self.m.note(f"MTCSYSTR={v:#04x}: synchronous start -> MT01234STR={self.str01234:#04x} MT67STR={self.str67:#04x}")
            self._set_run(); self.invalidate(); return
        if a == 0xFFFF8302:
            self.other[a] = v; ioa = v & 0xF
            self.tioc0a_level = 1 if ioa & 4 else 0; self.tioc_t0 = self.m.now(); return
        if a in self.map:
            ch, f = self.map[a]; c = self.ch[ch]
            if f == "cr": c.cr = v & (0x7F if ch in (1, 2) else 0xFF)
            elif f == "md": c.md = v
            elif f == "ien": c.ien = v
            elif f == "sr":
                # §16.2.7 note *: only 0 can be written to clear a flag (after reading 1); b7/b6 read-only
                rd = getattr(c, "_sr_read", 0)
                clr = (~v) & rd & 0x3F
                c.sr &= ~clr
            elif f == "cnt": c.cnt = v & 0xFFFF; c.frac = 0
            else:
                if ch in (3, 4):
                    now = self.m.now(); self.buf_sync(now)
                    if (ch, f[2]) in ((3, "D"), (4, "C"), (4, "D")) and self.buf_pend is None and self._buf_active():
                        self.buf_pend = now
                c.gr[f[2]] = v & 0xFFFF
            return
        self.other[a] = v


# ------------------------------------------------------------------------------------------------ DMAC (§12)
PLACEHOLDERS["DMA_BCYC_PER_UNIT"] = (3, "DMA cost per data unit in f(BUS) cycles: one read + one write + the >=1 idle "
                                        "cycle of cycle-stealing mode (§12.3.1.1); pipelined mode (§12.3.1.2) uses 2. "
                                        "The manual gives no per-unit cycle table, so this is a timing placeholder.")
FCU_FW_AREA = (0x00402000, 0x00404000)    # §3: H'00402000-H'00403FFF FCU firmware area (not in the chip dumps)
FCU_RAM_AREA = (0x80FF8000, 0x80FFA000)   # §3: H'80FF8000-H'80FF9FFF FCU RAM area


class DMAChannel:
    def __init__(self, i):
        self.i = i
        self.md = self.cr0 = self.cr1 = 0
        self.sa = self.da = self.cnt = 0
        self.sar = self.dar = self.cntr = 0
        self.busy_until = None      # sys tick when the transfer in progress completes
        self.pending = None         # (src, dst, nbytes, unit) of the transfer in progress
        self.req_latched = False    # edge-type peripheral request latch (DREQ, §12.2.3 (2))
    @property
    def den(self): return bool(self.cr1 & 0x01000000)
    @property
    def dreq(self): return bool(self.cr1 & 0x00010000)
    @property
    def unit(self): return {0: 1, 1: 2, 2: 4}[(self.md >> 16) & 7]
    @property
    def dsel(self): return (self.cr0 >> 24) & 3
    @property
    def strg(self): return (self.cr0 >> 16) & 3
    @property
    def dctg(self): return self.cr0 & 0xFF


class DMAC(Device):
    """§12 DMAC. Registers §12.2.1-12.2.13. Request: software trigger (DREQ written 1, §12.3.7.1) or peripheral
    interrupt request selected by DCTG (Table 12.6; edge sense STRG=10, level sense STRG=11 for MTU sources).
    A transfer runs when DMST=1 and DEN=1 and a request is present (§12.3.4). Unit operand (DSEL=00): one operand per
    request; sequential operand (01) / non-stop (11): the whole DMiCNT per request (Table 12.7). Completion
    (§12.3.5): DEDETi=1, DMAi interrupt (vector 102+i, edge) if DINTMi, DEN=0 if ECLR, reload SA/DA/CNT if
    SRLOD/DRLOD/BRLOD. Data moves at the end of each request's transfer (the CPU does not observe partial operands
    in the firmware paths seen so far); DMSR.DASTSi is 1 while a transfer is in progress."""
    name = "dmac"
    BASE = 0xFF460000
    def __init__(self, m):
        super().__init__(m)
        self.ch = [DMAChannel(i) for i in range(8)]
        self.dmst = 0; self.dmicr = 0; self.dmcsr = 0
        self.other = {}
        self.fcu_fw_copied = 0
        self.periph_level = {}      # dctg -> callable() -> bool (level-type request sources)
        self.on_ack = {}            # dctg -> callable() invoked when a level request is accepted (flag clear)
        self.completions = collections.Counter(); self.requests = collections.Counter()
        self.complete_times = collections.defaultdict(list)
    def _ch_field(self, a):
        o = a - self.BASE
        if o < 0x80:
            i, f = o // 0x10, o % 0x10
            return i, {0: "sa", 4: "da", 8: "cnt", 0xC: "md"}.get(f)
        if 0x200 <= o < 0x280:
            i, f = (o - 0x200) // 0x10, (o - 0x200) % 0x10
            return i, {0: "sar", 4: "dar", 8: "cntr"}.get(f)
        if 0x400 <= o < 0x440:
            i, f = (o - 0x400) // 8, (o - 0x400) % 8
            return i, {0: "cr0", 4: "cr1"}.get(f)
        return None, None
    def read(self, a, n):
        self.advance(self.m.now())
        if a == 0xFF460501: return self.dmst
        if a == 0xFF460508: return self.dmicr
        if a == 0xFF460514: return self.dmcsr
        if a == 0xFF460518: return sum(1 << (15 - c.i) for c in self.ch if c.busy_until is not None)
        i, f = self._ch_field(a)
        if f is None: return self.other.get(a, reset_value(self.m.regdb[a][1]))
        c = self.ch[i]
        if f == "cr1":
            v = c.cr1 & 0x01000100
            if self._request_present(c): v |= 0x00010000
            return v
        return getattr(c, f)
    def write(self, a, n, v):
        self.advance(self.m.now())
        if a == 0xFF460501: self.dmst = v & 1
        elif a == 0xFF460508: self.dmicr = v & 0xFF00
        elif a == 0xFF460514: self.dmcsr &= ~(v & 0xFF00)       # DEDETi: write 1 clears (§12.2.13)
        elif a == 0xFF460518: pass                               # DASTSi: write 1 clears (flag is derived)
        else:
            i, f = self._ch_field(a)
            if f is None: self.other[a] = v; return
            c = self.ch[i]
            if f == "cr1":
                if v & 1:                                        # DSCLR: abort and reset internal state (§12.3.6)
                    c.busy_until = None; c.pending = None
                c.cr1 = v & 0x01010100
                if not (v & 0x00010000): c.req_latched = False
            elif f in ("sa", "da", "sar", "dar"): setattr(c, f, v)
            elif f in ("cnt", "cntr"): setattr(c, f, v & 0x03FFFFFF)
            else: setattr(c, f, v)
        self._schedule()
    def peripheral_request(self, dctg, ack=None):
        """Edge-type request from a peripheral interrupt source (§12.3.7.2). `ack` runs when a channel accepts it
        (e.g. AD0/AD1 ADF is cleared when the DMAC is started by ADI, §21.2.5)."""
        for c in self.ch:
            if c.strg == 2 and c.dctg == dctg:
                c.req_latched = True; c.cr1 |= 0x00010000; c.ack = ack
        self.requests[dctg] += 1
        self._schedule()
    def _request_present(self, c):
        if c.strg == 3:
            f = self.periph_level.get(c.dctg)
            return bool(f and f())
        return c.dreq
    def _schedule(self):
        if not self.dmst: return
        now = self.m.now()
        for c in self.ch:                                        # DMA0 > ... > DMA7 (§12.3.8)
            if c.busy_until is not None or not c.den: continue
            if not self._request_present(c): continue
            if c.strg in (0, 2): c.cr1 &= ~0x00010000            # DREQ -> 0 when the request is accepted
            if c.strg == 2 and getattr(c, "ack", None): c.pending_ack = c.ack; c.ack = None
            if c.strg == 3 and c.dctg in self.on_ack: self.on_ack[c.dctg]()
            cnt = c.cnt or (1 << 26)
            if c.dsel == 0:
                ops = 1 << ((c.md >> 24) & 0xF)
                nbytes = min(cnt, ops * c.unit)
            else:
                nbytes = cnt
            units = nbytes // c.unit
            bcyc = PLACEHOLDERS["DMA_BCYC_PER_UNIT"][0] if ((c.cr0 >> 28) & 3) == 0 else 2
            bus_div = 1 << ((self.m.clock.ccdr >> 4) & 3)
            c.pending = nbytes
            c.busy_until = now + max(1, units * bcyc * bus_div)
    def _step_addr(self, a, mode, unit):
        return {0: a, 1: a + unit, 2: a - unit, 3: a + unit}[mode]
    def _complete(self, c):
        nbytes = c.pending; unit = c.unit
        sad, dad = (c.md >> 12) & 7, (c.md >> 8) & 7
        src, dst = c.sa, c.da
        fcu = FCU_FW_AREA[0] <= src < FCU_FW_AREA[1] and FCU_RAM_AREA[0] <= dst < FCU_RAM_AREA[1]
        if fcu:
            self.fcu_fw_copied += nbytes            # FCU firmware -> FCU RAM: contents not in the dumps (see notes)
            src += nbytes if sad in (1, 3) else 0; dst += nbytes if dad in (1, 3) else 0
        else:
            cpu = self.m.cpu
            for k in range(nbytes // unit):
                v = cpu.read(src, unit)
                if v == 0xDEADBEEF and unit == 4:
                    raise StrictStop(f"DMA{c.i} read of unmapped {src:#x}")
                if cpu.write(dst, unit, v): raise StrictStop(f"DMA{c.i} write to unmapped/ROM {dst:#x}")
                src = self._step_addr(src, sad, unit); dst = self._step_addr(dst, dad, unit)
        if sad == 3: src = c.sa                     # rotation: back to start after the operand (§12.2.1)
        if dad == 3: dst = c.da
        c.sa, c.da = src, dst
        c.cnt = (c.cnt - nbytes) & 0x03FFFFFF
        c.busy_until = None; c.pending = None
        if getattr(c, "pending_ack", None): c.pending_ack(); c.pending_ack = None
        if c.cnt == 0:                              # transfer completed (§12.3.5)
            self.completions[c.i] += 1
            if len(self.complete_times[c.i]) < 100000: self.complete_times[c.i].append(self.m.now())
            self.dmcsr |= 1 << (15 - c.i)
            if self.dmicr & (1 << (15 - c.i)): self.m.intc.request(102 + c.i)
            if c.cr1 & 0x100: c.cr1 &= ~0x01000000
            if c.cr0 & 0x200: c.sa = c.sar
            if c.cr0 & 0x100: c.da = c.dar
            if c.cr0 & 0x400: c.cnt = c.cntr
    def advance(self, now):
        while True:
            due = [c for c in self.ch if c.busy_until is not None and c.busy_until <= now]
            if not due: break
            c = min(due, key=lambda c: (c.busy_until, c.i))
            self._complete(c)
            self._schedule()
    def next_event(self):
        ts = [c.busy_until for c in self.ch if c.busy_until is not None]
        return min(ts) if ts else None


# ------------------------------------------------------------------------------------------------ ROM/EEPROM FCU (§24, §25)
PLACEHOLDERS["EEPROM_CONTENT"] = (None, "EEPROM data MAT (32 KB at H'80100000, §25.1) is not in any dump. Placeholder: "
                                        "every block erased (blank check BCST=0). A CPU read of an erased location is a "
                                        "strict stop (manual: 'undefined values are read').")
PLACEHOLDERS["FCU_CMD_TIME"] = (None, "FCU busy time (FRDY=0) per command: program 8 B tP8_E typ 0.4 ms, 128 B tP128_E typ "
                                      "1.0 ms, block erase tE2K_E typ 70 ms, blank check tBC8_E/tBC2K_E max 30 us/0.7 ms "
                                      "(Table 30.26); peripheral-clock notification and mode commands: no figure in the "
                                      "manual, placeholder 1 us.")
EEP_BASE, EEP_END = 0x80100000, 0x80108000
EEPROM_ERASED_READ = None     # None = strict stop on reading an erased EEPROM byte; boot.py --eeprom-ff sets H'FF (experimental)
EEPROM_IMAGE = None           # bytes(0x8000): real data-MAT dump (boot.py --eeprom FILE). Bytes == H'FF are treated as erased;
                              # their CPU read value is H'FF because that is what silicon returned when the dump was read.


class FCU(Device):
    """FCU + EEPROM registers (§24.3, §25.3) and FCU command decoding for EEPROM P/E mode (Table 25.8/25.9,
    Table 24.13). FENTRYR (§24.3.8): word write with FEKEY=H'AA sets FENTRYD (b7) / FENTRY0 (b0); key not stored.
    FSTATR0 (§24.3.6): FRDY b7 (0 while a command is processed), ILGLERR b6, ERSERR b5, PRGERR b4.
    FASTAT (§25.3.2): CMDLK b4 = OR of the error bits; EEPAE b3 etc. are write-0-to-clear.
    EEPROM area reads: read mode -> data MAT; P/E status-read mode -> FSTATR0 value (§25.6.2 (3));
    P/E normal mode -> EEPROM access error (EEPAE, ILGLERR, command lock).
    FLASH (2026-12-05): ROM P/E mode (FENTRY0=1, §24.6) is modeled only when a flash_model.RomFlash is attached
    (attach_rom); without one FENTRY0=1 stays a strict stop as before. See _rom_* below and FLASH_EMU.md."""
    name = "fcu"
    FSTATR0, FSTATR1, FENTRYR, FASTAT = 0xFFFFA900, 0xFFFFA901, 0xFFFFA902, 0xFFFFA810
    EEPBCCNT, EEPBCSTAT, EEPMAT, FRESETR, FCMDR = 0xFFFFA91A, 0xFFFFA91E, 0xFFFFAB00, 0xFFFFA906, 0xFFFFA90A
    FPROTR, PBAN, FCURAME, FMODR, FPESTAT = 0xFFFFA904, 0xFFFFA938, 0xFFFFA854, 0xFFFFA802, 0xFFFFA91C
    def __init__(self, m):
        super().__init__(m)
        self.fentry = 0; self.err = 0; self.fastat_err = 0
        self.mode = "read"; self.busy_until = None; self.on_done = None
        self.seq = []; self.fcmdr = 0xFFFF; self.bcstat = 0; self.bccnt = 0; self.eepsel = 0
        self.other = {}
        self.eep = None                  # None = all erased (placeholder)
        if EEPROM_IMAGE is not None:
            assert len(EEPROM_IMAGE) == 0x8000
            self.eep = bytearray(EEPROM_IMAGE); self.written = bytearray(1 if b != 0xFF else 0 for b in EEPROM_IMAGE)
        self.cmd_log = []; self.erased_reads = collections.Counter()
        self.cmd_t = []                  # FLASH: m.now() of each cmd_log entry (parallel list)
        # FLASH: ROM P/E state (§24.3.8-24.3.15, §24.6). Volatile across an MCU reset (a new Machine), FRESET resets the
        # registers marked *1 in Table 24.3 but not the arrays or the FCU RAM.
        self.rom = None                  # flash_model.RomFlash or None
        self.fprotcn = 0; self.notified = None; self.fcrme = 0; self.freset = 0; self.freset_t = None
        self.rom_mode = "normal"; self.rom_op = None; self.fpestat = 0
        self.fw_ram = {}                 # FCU RAM bytes written by the CPU: offset -> value
        self.fw_ram_ok = 0               # of those, bytes equal to the firmware-area byte at the same offset
        self.notes = []                  # (t_s, text) FLASH diagnostics (warnings that are not errors)
    def attach_rom(self, rom):
        """FLASH: enable the ROM P/E model with a flash_model.RomFlash (its data is mirrored into the CPU ROM region)."""
        self.rom = rom
        rom.clock = lambda: self.m.now() / F_SYS
    def _t(self, sec): return self.m.now() + max(1, int(sec * F_SYS))
    def _fstatr0(self):
        return (0x80 if self.busy_until is None else 0) | self.err
    def claims_mem(self, a):
        if self.rom is not None and (FCU_FW_AREA[0] <= a < FCU_FW_AREA[1] or FCU_RAM_AREA[0] <= a < FCU_RAM_AREA[1]):
            return True
        return EEP_BASE <= a < EEP_END or 0x80800000 <= a < 0x80880000
    def read(self, a, n):
        self.advance(self.m.now())
        if a == self.FSTATR0 and n == 2: return (self._fstatr0() << 8)
        if a == self.FSTATR0: return self._fstatr0()
        if a == self.FSTATR1: return 0
        if a == self.FENTRYR: return self.fentry
        if a == self.FASTAT: return self.fastat_err | (0x10 if self.err else 0)
        if a == self.EEPBCSTAT: return self.bcstat
        if a == self.EEPBCCNT: return self.bccnt
        if a == self.EEPMAT: return self.eepsel
        if a == self.FCMDR: return self.fcmdr
        if self.rom is not None:
            if a == self.FPROTR: return self.fprotcn
            if a == self.FPESTAT: return self.fpestat
            if a == self.FCURAME: return self.fcrme
        return self.other.get(a, reset_value(self.m.regdb[a][1]))
    def write(self, a, n, v):
        self.advance(self.m.now())
        if a == self.FENTRYR:
            if self.rom is not None and (self.fentry & 1 or self.rom_op is not None or
                                         (n == 2 and (v >> 8) == 0xAA and v & 1)):
                return self._rom_fentryr(n, v)
            if n == 2 and (v >> 8) == 0xAA and self.busy_until is None:
                new = v & 0x81
                if new and self.fentry: new = 0          # written while not H'0000 -> becomes 0 (§24.3.8)
                self.fentry = new
            else:
                self.fentry = 0
            self.mode = "normal" if self.fentry else "read"
            if self.fentry & 1: raise StrictStop("FENTRY0=1 (ROM P/E mode) not modeled (no RomFlash attached)")
            return
        if a == self.FASTAT:
            self.fastat_err &= ~((~v) & 0x8F); return               # R/(W)*: write 0 after reading 1 clears
        if a == self.EEPBCCNT: self.bccnt = v & 0x3FF9; return
        if a == self.EEPMAT:
            if n == 2 and (v >> 8) == 0xB3: self.eepsel = v & 1
            return
        if a == self.FRESETR:
            if self.rom is not None: return self._rom_freset(n, v)
            if n == 2 and (v >> 8) == 0xCC and (v & 1): self.__init__(self.m)   # FRKEY H'CC per §24.3.10 figure
            return
        if self.rom is not None:
            if a == self.FPROTR:                          # §24.3.9: H'55 key, word access, only while FENTRYR != 0
                self.fprotcn = 1 if (n == 2 and (v >> 8) == 0x55 and v & 1 and self.fentry) else 0
                return
            if a == self.FCURAME:                         # §24.3.5: H'C4 key, word access; key not retained
                if n == 2 and (v >> 8) == 0xC4: self.fcrme = v & 1
                return
            if a == self.PBAN:
                if self.busy_until is not None: self._rom_fail("PBAN written while FRDY=0 (§24.3.15: do not change during P/E)", 0x40)
                self.other[a] = v & 0xFF; return
        self.other[a] = v
    # ---- EEPROM / FCU command area
    def mem_read(self, a, n):
        self.advance(self.m.now())
        if self.rom is not None and not (EEP_BASE <= a < EEP_END):
            return self._rom_mem_read(a, n)
        if not (EEP_BASE <= a < EEP_END): raise StrictStop(f"read of ROM P/E area {a:#x}")
        if self.rom is not None and self.fentry & 1:
            raise StrictStop(f"EEPROM read {a:#x} in ROM P/E mode (§25.6.2 (1): the EEPROM cannot be read)")
        if self.rom is not None and self.freset:
            raise StrictStop(f"EEPROM read {a:#x} while FRESETR.FRESET=1 (§24.3.10)")
        if self.fentry & 0x80:
            if self.mode == "status": return self._fstatr0() if n == 1 else (self._fstatr0() << 8)
            self.fastat_err |= 0x08; self.err |= 0x40              # EEPAE + ILGLERR -> command lock (§25.3.2)
            raise StrictStop(f"EEPROM read {a:#x} in P/E normal mode (access error)")
        if self.eepsel and a < EEP_BASE + 0x80: raise StrictStop("product information MAT read (contents unknown)")
        o = a - EEP_BASE
        if self.eep is None or not all(self.written[o:o + n]):
            self.erased_reads[a] += 1
            if EEPROM_ERASED_READ is None:
                raise StrictStop(f"EEPROM data read {a:#x}: location erased/unknown (placeholder: data MAT erased at power-on)")
            if self.eep is None: return int.from_bytes(bytes([EEPROM_ERASED_READ]) * n, "big")
            return int.from_bytes(bytes(self.eep[o + k] if self.written[o + k] else EEPROM_ERASED_READ for k in range(n)), "big")
        return int.from_bytes(self.eep[o:o + n], "big")
    def mem_write(self, a, n, v):
        self.advance(self.m.now())
        if self.rom is not None and not (EEP_BASE <= a < EEP_END):
            return self._rom_mem_write(a, n, v)
        if not (EEP_BASE <= a < EEP_END): raise StrictStop(f"write {v:#x} to ROM P/E area {a:#x} (ROM programming)")
        if self.rom is not None and self.freset:
            raise StrictStop(f"EEPROM command write {a:#x} while FRESETR.FRESET=1 (§24.3.10)")
        if not (self.fentry & 0x80):
            self.fastat_err |= 0x08; self.err |= 0x40
            raise StrictStop(f"EEPROM write {a:#x} with FENTRYD=0 (access error)")
        if self.busy_until is not None: raise StrictStop(f"FCU command write {v:#x} while FRDY=0")
        self.seq.append((a, n, v)); self.cmd_log.append((self.m.cpu.s.steps, self.m.cpu.s.pc, a, n, v))
        self.cmd_t.append(self.m.now())
        s = self.seq; c0 = s[0][2] & 0xFF if s[0][1] == 1 else None
        def done(mode="status"): self.seq = []; self.mode = mode
        if c0 == 0xFF: self.fcmdr = (0xFF << 8) | (self.fcmdr >> 8); done("normal"); return
        if c0 == 0x70: self.fcmdr = (0x70 << 8) | (self.fcmdr >> 8); done(); return
        if c0 == 0x50:
            self.err = 0; self.fastat_err = 0; self.fcmdr = (0x50 << 8) | (self.fcmdr >> 8); done(); return
        if c0 == 0xE9:                                   # peripheral clock A notification: E9,03,0F0F x3,D0
            if len(s) < 6: return
            ok = s[1][2] == 0x03 and all(x[2] == 0x0F0F and x[1] == 2 for x in s[2:5]) and s[5][2] == 0xD0
            if not ok: raise StrictStop(f"malformed peripheral clock notification sequence {s}")
            self.fcmdr = 0xE900 | (self.fcmdr >> 8)
            if self.rom is not None: self._record_notify()
            self.busy_until = self._t(1e-6); done(); return
        if c0 == 0x71:                                   # blank check (FRDMD=1): 71, BA <- D0 (Table 25.9)
            if len(s) < 2: return
            if s[1][2] != 0xD0: raise StrictStop(f"blank check second cycle {s[1]}")
            size = 2048 if self.bccnt & 1 else 8
            blk = (s[1][0] - EEP_BASE) & ~0x7FF
            start = blk + (0 if size == 2048 else (self.bccnt & 0x3FF8))
            if self.eep is None: self.bcstat = 0
            else: self.bcstat = 1 if any(self.written[start:start + size]) else 0
            self.fcmdr = 0xD071
            self.busy_until = self._t(0.7e-3 if size == 2048 else 30e-6); done(); return
        if c0 == 0xE8:                                   # program: E8, N(04/40), WA<-WD1, EA<-WD2..N, EA<-D0 (Table 25.9)
            if len(s) < 2: return
            nw = s[1][2]
            if nw not in (0x04, 0x40): raise StrictStop(f"program word count {nw:#x}")
            if len(s) < 3 + nw: return
            wa = s[2][0]
            if wa & (2 * nw - 1) or s[2 + nw - 1][1] != 2: raise StrictStop(f"program alignment/size {s[:4]}")
            if s[2 + nw][2] != 0xD0 or len(s) != 3 + nw: raise StrictStop("program final cycle != D0")
            o = wa - EEP_BASE
            self._ensure()
            for k in range(nw):
                w = s[2 + k][2] & 0xFFFF
                if any(self.written[o + 2 * k + j] for j in (0, 1)):
                    raise StrictStop(f"EEPROM program over non-erased bytes at {wa + 2 * k:#x}")
                self.eep[o + 2 * k:o + 2 * k + 2] = w.to_bytes(2, "big")
                self.written[o + 2 * k] = self.written[o + 2 * k + 1] = 1
            self.fcmdr = 0xD0E8
            self.busy_until = self._t(0.4e-3 if nw == 4 else 1.0e-3); done(); return
        if c0 == 0x20:                                   # block erase: 20, BA <- D0
            if len(s) < 2: return
            if s[1][2] != 0xD0: raise StrictStop(f"block erase second cycle {s[1]}")
            blk = (s[1][0] - EEP_BASE) & ~0x7FF
            self._ensure()
            for k in range(blk, blk + 2048): self.eep[k] = 0xFF; self.written[k] = 0
            self.fcmdr = 0xD020
            self.busy_until = self._t(70e-3); done(); return
        raise StrictStop(f"FCU command sequence not modeled: {[(hex(x[0]), x[1], hex(x[2])) for x in s]}")
    def _ensure(self):
        if self.eep is None:
            self.eep = bytearray(b"\xff" * 0x8000); self.written = bytearray(0x8000)
    def advance(self, now):
        if self.busy_until is not None and now >= self.busy_until:
            self.busy_until = None
            if self.on_done is not None:
                f = self.on_done; self.on_done = None; f()
    def next_event(self): return None              # completion only changes FRDY (polled); no interrupt modeled

    # ================================================================ FLASH: ROM P/E mode (§24.6), RomFlash attached
    def f_pba(self): return F_SYS / self.m.clock.pba_div
    def _note(self, s): self.notes.append((round(self.m.now() / F_SYS, 6), s))
    def _rom_fail(self, msg, ilgl=0x40, fastat=0, fpestat=None):
        """An error the FCU latches (§24.8.2). Strict RomFlash: raise; otherwise set the bits (command-locked state)."""
        pc = self.m.cpu.s.pc
        try:
            self.rom.fail(f"{msg} (pc={pc:#x})")
        except Exception as e:
            raise StrictStop(f"FLASH: {e}")
        self.err |= ilgl; self.fastat_err |= fastat
        if fpestat is not None: self.fpestat = fpestat
        self.seq = []; self.rom_mode = "status"
    def _block_rom(self, why):
        self.m.cpu.set_block(0, 0x80000, why)
    def _unblock_rom(self):
        self.m.cpu.set_block(0, 0)
    def fw_loaded(self):
        """FCU firmware present in FCU RAM (§24.6.3 (1)): a full DMAC copy (C or Python DMAC) or a CPU copy of all
        H'2000 bytes since this MCU reset. FCU RAM is not cleared by FRESET."""
        n = getattr(self.m.dmac, "fcu_fw_copied", None)
        if n is None: n = _L.pm_stat(self.m._p, 13, 0)
        return n >= FCU_FW_AREA[1] - FCU_FW_AREA[0] or self.fw_ram_ok >= FCU_FW_AREA[1] - FCU_FW_AREA[0]
    @staticmethod
    def _fw_byte(o):
        """PLACEHOLDER content of the FCU firmware area (not in any dump): a fixed pseudo-random byte per offset, so a
        CPU copy to FCU RAM can be checked byte for byte."""
        x = (o * 2654435761 + 0x9E3779B9) & 0xFFFFFFFF
        return (x >> 13) & 0xFF
    def _record_notify(self):
        """Peripheral clock A notification accepted (EEPROM or ROM P/E mode): remember what the FCU was told."""
        pban = self.other.get(self.PBAN, 0) & 0xFF
        self.notified = (pban, self.f_pba())
        if abs(pban * 1e6 - self.f_pba()) > 0.5e6:
            self._note(f"clock notification PBAN={pban} MHz but f(PBA)={self.f_pba() / 1e6:g} MHz")
    def _rom_fentryr(self, n, v):
        """§24.3.8 FENTRYR with the ROM model active."""
        if self.busy_until is not None:
            raise StrictStop(f"FLASH: FENTRYR write {v:#06x} while FRDY=0 (write not enabled, §24.3.8); P/E in progress")
        if self.freset:
            raise StrictStop(f"FLASH: FENTRYR write {v:#06x} while FRESETR.FRESET=1 (§24.3.10)")
        if n != 2 or (v >> 8) != 0xAA:
            raise StrictStop(f"FLASH: FENTRYR {'byte' if n != 2 else 'key'} write {v:#x}: register initialised to H'0000 "
                             "(§24.3.8); not a deliberate exit, refused")
        new = v & 0x81
        if new == 0x81:
            return self._rom_fail("FENTRYR = H'0081 (FENTRYR setting error, Table 24.15)")
        if self.fentry and new:
            raise StrictStop(f"FLASH: FENTRYR = {v:#06x} while FENTRYR = {self.fentry:#06x}: becomes H'0000 (§24.3.8); "
                             "write H'AA00 first")
        if new & 1:
            if not self.fw_loaded():
                raise StrictStop("FLASH: entering ROM P/E mode without the FCU firmware in FCU RAM (§24.6.3 (1))")
            self.fentry = 1; self.mode = "read"; self.rom_mode = "normal"; self.seq = []
            self._block_rom("ROM access while FENTRY0=1 (ROM P/E mode, Table 24.16 ROM access error)")
            self.rom.event("enter_pe", "FENTRYR=H'AA01")
            return
        if new & 0x80:                                     # EEPROM P/E from read mode, ROM model attached
            self.fentry = 0x80; self.mode = "normal"; return
        # exit to read mode (§24.6.3 (3) Figure 24.16: only with no error latched)
        if self.fentry & 1 and (self.err or self.fastat_err):
            raise StrictStop(f"FLASH: leaving ROM P/E mode with error bits latched (FSTATR0={self._fstatr0():#04x}, "
                             f"FASTAT={self.fastat_err:#04x}); Figure 24.16 requires a status clear first")
        was = self.fentry
        self.fentry = 0; self.mode = "read"; self.fprotcn = 0; self.seq = []
        if was & 1:
            self._unblock_rom(); self.rom.event("exit_pe", "FENTRYR=H'AA00")
    def _rom_freset(self, n, v):
        """§24.3.10 FRESETR with the ROM model active: FRESET=1 aborts P/E and initialises the *1 registers of Table 24.3
        (FSTATR0/1, FENTRYR, FPROTR, FCMDR, FRAMECCR, FCPSR, FPESTAT, PBAN). Arrays and FCU RAM are kept."""
        if n != 2 or (v >> 8) != 0xCC: return
        if v & 1:
            if self.freset: return
            if self.busy_until is not None:
                if self.rom_op is None:
                    raise StrictStop("FLASH: FRESET while an EEPROM (data flash) command is in progress: the data-flash "
                                     "target becomes indeterminate, which this model does not represent")
                self.rom.abort(f"FRESET during {self.rom_op}: target left indeterminate")
                self._note(f"FRESET aborted {self.rom_op}")
            self.busy_until = None; self.on_done = None; self.rom_op = None
            self.err = 0; self.fpestat = 0; self.fcmdr = 0xFFFF; self.fprotcn = 0; self.notified = None
            self.other[self.PBAN] = 0; self.seq = []; self.rom_mode = "normal"
            self.fentry = 0; self.mode = "read"
            self.freset = 1; self.freset_t = self.m.now()
            self._block_rom("ROM read while FRESETR.FRESET=1 (§24.3.10: do not read the ROM/EEPROM)")
        else:
            if not self.freset: return
            held = (self.m.now() - self.freset_t) / F_SYS
            self.freset = 0; self._unblock_rom()
            self.rom.event("freset", f"held {held * 1e6:.1f} us")
    def _rom_check_addr(self, a, what):
        if not (0x80800000 <= a < 0x80800000 + 0x60000):
            raise StrictStop(f"FLASH: {what} at {a:#x}: outside H'80800000-H'8085FFFF, the 384 KB user MAT "
                             "of the R5F72A07 (512 KB parts are not modeled)")
    def _rom_mem_read(self, a, n):
        if FCU_FW_AREA[0] <= a < FCU_FW_AREA[1]:
            o = a - FCU_FW_AREA[0]
            return int.from_bytes(bytes(self._fw_byte(o + k) for k in range(n)), "big")
        if FCU_RAM_AREA[0] <= a < FCU_RAM_AREA[1]:
            if not self.fcrme: raise StrictStop(f"FLASH: FCU RAM read {a:#x} with FCURAME.FCRME=0 (§24.3.5)")
            o = a - FCU_RAM_AREA[0]
            if any(o + k not in self.fw_ram for k in range(n)):
                raise StrictStop(f"FLASH: FCU RAM read {a:#x} of a byte never written (contents undefined)")
            return int.from_bytes(bytes(self.fw_ram[o + k] for k in range(n)), "big")
        self._rom_check_addr(a, "read")
        if not (self.fentry & 1):
            self._rom_fail(f"read of ROM P/E address {a:#x} with FENTRY0=0 (ROM access error, Table 24.16)", 0x40, 0x80)
            return 0
        if self.rom_mode == "status":
            return self._fstatr0() if n == 1 else (self._fstatr0() << 8)
        if self.rom_mode == "lockbit":
            raise StrictStop(f"FLASH: lock bit read at {a:#x} (ROM lock bit read mode): this unit's lock bits are unknown")
        self._rom_fail(f"read of ROM P/E address {a:#x} in ROM P/E normal mode (ROM access error, Table 24.16)", 0x40, 0x80)
        return 0
    def _rom_mem_write(self, a, n, v):
        if FCU_RAM_AREA[0] <= a < FCU_RAM_AREA[1]:
            if not self.fcrme: raise StrictStop(f"FLASH: FCU RAM write {a:#x} with FCURAME.FCRME=0 (§24.3.5)")
            if self.fentry: raise StrictStop(f"FLASH: FCU RAM write {a:#x} with FENTRYR != 0 (§24.3.5: stop the FCU first)")
            o = a - FCU_RAM_AREA[0]
            for k in range(n):
                b = (v >> (8 * (n - 1 - k))) & 0xFF
                old_ok = self.fw_ram.get(o + k) == self._fw_byte(o + k)
                self.fw_ram[o + k] = b
                self.fw_ram_ok += (b == self._fw_byte(o + k)) - old_ok
            return
        if FCU_FW_AREA[0] <= a < FCU_FW_AREA[1]:
            raise StrictStop(f"FLASH: write to the FCU firmware area {a:#x}")
        self._rom_check_addr(a, f"FCU command write {v:#x}")
        if not (self.fentry & 1):
            return self._rom_fail(f"FCU command write {v:#x} to {a:#x} with FENTRY0=0 (ROM access error, Table 24.16)", 0x40, 0x80)
        if self.freset:
            raise StrictStop(f"FLASH: FCU command write while FRESETR.FRESET=1 (§24.3.10)")
        if self.busy_until is not None:
            return self._rom_fail(f"FCU command write {v:#x} while FRDY=0 ({self.rom_op} in progress): only P/E suspend "
                                  "is accepted (Table 24.14); ILGLERR, the operation continues")
        self.cmd_log.append((self.m.cpu.s.steps, self.m.cpu.s.pc, a, n, v)); self.cmd_t.append(self.m.now())
        if (self.err or self.fastat_err) and not self.seq:
            if n == 1 and (v & 0xFF) == 0x50:
                if self.fastat_err == 0: self.err = 0              # §24.6.3 (10): ILGLERR stays while FASTAT bits set
                else: self.err &= 0x40
                self.fcmdr = (0x50 << 8) | (self.fcmdr >> 8); self.rom_mode = "status"
                self.rom.event("status_clear", f"FSTATR0 now {self._fstatr0():#04x}")
                return
            return self._rom_fail(f"command {v:#x} in command-locked state (Table 24.15)")
        self.seq.append((a, n, v))
        s = self.seq
        if s[0][1] != 1:
            return self._rom_fail(f"first command cycle written as a {s[0][1]}-byte access ({v:#x}): Table 24.13 needs "
                                  "a byte write (not modeled otherwise)")
        c0 = s[0][2] & 0xFF
        def accept(cmdr, mode="status"):
            self.fcmdr = ((cmdr & 0xFF) << 8) | (self.fcmdr >> 8); self.seq = []; self.rom_mode = mode
        if c0 == 0xFF: return accept(0xFF, "normal")
        if c0 == 0x70: return accept(0x70, "status")
        if c0 == 0x71:
            if self.other.get(self.FMODR, 0) & 0x10:
                raise StrictStop("FLASH: lock bit read 2 command: this unit's lock bits are unknown")
            return accept(0x71, "lockbit")
        if c0 in (0xB0, 0xD0):
            raise StrictStop(f"FLASH: P/E {'suspend' if c0 == 0xB0 else 'resume'} command not modeled")
        if c0 == 0x77:
            raise StrictStop("FLASH: lock bit program command refused (writes this unit's lock bits; not modeled)")
        if c0 == 0x50:                                             # status clear with no error latched
            self.err = 0; return accept(0x50, "status")
        if c0 == 0xE9: return self._rom_notify(s)
        if c0 == 0xE8: return self._rom_program(s)
        if c0 == 0x20: return self._rom_erase(s)
        self.seq = []
        return self._rom_fail(f"undefined FCU command code {c0:#04x} (illegal command error, Table 24.15)")
    def _rom_ready_for_pe(self, what):
        if not self.fw_loaded():
            raise StrictStop(f"FLASH: {what} without the FCU firmware in FCU RAM (§24.6.3 (1))")
        if self.notified is None:
            raise StrictStop(f"FLASH: {what} without a peripheral clock A notification since the last FCU/MCU reset "
                             "(§24.6.3 (5))")
        pban, f_then = self.notified
        f_now = self.f_pba()
        if abs(pban * 1e6 - f_now) > 0.5e6 or f_then != f_now:
            raise StrictStop(f"FLASH: {what} with the FCU notified of PBAN={pban} MHz but f(PBA)={f_now / 1e6:g} MHz "
                             f"(notified at f(PBA)={f_then / 1e6:g} MHz). §24.3.15: a wrong value may corrupt the ROM")
        if not (8e6 <= f_now <= 40e6):
            raise StrictStop(f"FLASH: {what} with f(PBA)={f_now / 1e6:g} MHz outside 8-40 MHz (Table 30.25, SH72A0)")
    def _rom_notify(self, s):
        if len(s) < 6:
            if len(s) == 2 and not (s[1][1] == 1 and s[1][2] & 0xFF == 0x03):
                return self._rom_fail(f"clock notification second cycle {s[1]} != byte H'03")
            if 3 <= len(s) <= 5 and not (s[-1][1] == 2 and s[-1][2] == 0x0F0F):
                return self._rom_fail(f"clock notification cycle {len(s)} {s[-1]} != word H'0F0F")
            return
        if not (s[5][1] == 1 and s[5][2] & 0xFF == 0xD0):
            return self._rom_fail(f"clock notification last cycle {s[5]} != byte H'D0")
        pban = self.other.get(self.PBAN, 0) & 0xFF
        f = self.f_pba()
        if not (8 <= pban <= 40):
            raise StrictStop(f"FLASH: clock notification with PBAN={pban}: SH72A0 allows 8-40 MHz (§24.6.3 (5), Table 30.25)")
        if abs(pban * 1e6 - f) > 0.5e6:
            raise StrictStop(f"FLASH: clock notification PBAN={pban} MHz but f(PBA)={f / 1e6:g} MHz (§24.3.15: the value "
                             "must be the actual peripheral clock A frequency; a wrong value may corrupt ROM data)")
        self.fcmdr = 0xE900 | (self.fcmdr >> 8); self.seq = []; self.rom_mode = "status"
        self.rom_op = "clock notification"
        d = self.rom.duration("notify", f_pba=f)
        def done():
            self.notified = (pban, f); self.rom_op = None
            self.rom.event("notify_done", f"PBAN={pban}")
        self.busy_until = self._t(d); self.on_done = done
    def _rom_program(self, s):
        if len(s) < 2: return
        if len(s) == 2:
            if not (s[1][1] == 1 and s[1][2] & 0xFF == 0x80):
                return self._rom_fail(f"program second cycle {s[1]} != byte H'80 (Table 24.15)")
            return
        k = len(s) - 3                                             # data word index 0..127, or 128 = final cycle
        wa = s[2][0]
        if k == 0 and (wa & 0xFF):
            raise StrictStop(f"FLASH: program start address {wa:#x} not on a 256-byte boundary (§24.6.3 (6)) - result not modeled")
        if k < 128:
            a, n, v = s[-1]
            if n != 2:
                return self._rom_fail(f"program data cycle {k + 3} written as a {n}-byte access (word required, §24.6.3 (6))")
            if a != wa + 2 * k:
                raise StrictStop(f"FLASH: program data word {k} written to {a:#x}, expected {wa + 2 * k:#x} (the pattern "
                                 "Mazda's kernel uses at 0x9A54; other address patterns are not modeled)")
            return
        a, n, v = s[-1]
        if not (n == 1 and v & 0xFF == 0xD0):
            return self._rom_fail(f"program final cycle {s[-1]} != byte H'D0 (Table 24.15)")
        addr = wa - 0x80800000
        data = b"".join((x[2] & 0xFFFF).to_bytes(2, "big") for x in s[2:130])
        self.seq = []
        self._rom_ready_for_pe(f"program of {addr:#07x}")
        blk = self.rom.block_of(addr)[0]
        try:
            ok = self.rom.lock_check(blk, self.fprotcn, "program")
        except Exception as e:
            raise StrictStop(f"FLASH: {e}")
        if not ok:
            return self._rom_fail(f"program of {addr:#07x} in a lock-bit protected block", 0x10, 0, 0x01)
        try:
            self.rom.begin("program", addr)
        except Exception as e:
            raise StrictStop(f"FLASH: {e}")
        self.fcmdr = 0xE800 | (self.fcmdr >> 8); self.rom_mode = "status"; self.rom_op = f"program {addr:#07x}"
        def done():
            self.rom_op = None; self.rom.finish_program(addr, data)
        self.busy_until = self._t(self.rom.duration("program")); self.on_done = done
    def _rom_erase(self, s):
        if len(s) < 2: return
        a, n, v = s[1]
        if not (n == 1 and v & 0xFF == 0xD0):
            return self._rom_fail(f"block erase second cycle {s[1]} != byte H'D0 (Table 24.15)")
        self._rom_check_addr(a, "block erase")
        addr = a - 0x80800000
        blk, size = self.rom.block_of(addr)
        self.seq = []
        self._rom_ready_for_pe(f"erase of block {blk:#07x}")
        try:
            ok = self.rom.lock_check(blk, self.fprotcn, "erase")
        except Exception as e:
            raise StrictStop(f"FLASH: {e}")
        if not ok:
            return self._rom_fail(f"erase of lock-bit protected block {blk:#07x}", 0x20, 0, 0x11)
        try:
            self.rom.begin("erase", addr)
        except Exception as e:
            raise StrictStop(f"FLASH: {e}")
        self.fcmdr = 0xD020; self.rom_mode = "status"; self.rom_op = f"erase {blk:#07x}"
        def done():
            self.rom_op = None; self.rom.finish_erase(addr)
        self.busy_until = self._t(self.rom.duration("erase", size)); self.on_done = done


# ------------------------------------------------------------------------------------------------ CMT (§14)
class CMT(Device):
    """§14 CMT, 6 channels. CMiCNT counts f(PBA)/8,/32,/128,/512 (CKS, §14.2.4) while STRi=1 (§14.2.1-3).
    On CMiCNT = CMiCMSE the counter clears to 0 at the next count and CMIi is generated (§14.2.5, §14.4.2), so the
    interval is CMSE+1 counts. CMIi -> IR142+i (edge) when CMIE=1, and DMA request DCTG=1+i (Table 12.6).
    LOCO count source (CMT0 LOCO bit) is not modeled (strict)."""
    name = "cmt"
    BASE = 0xFFFEC000
    def __init__(self, m):
        super().__init__(m)
        self.str = [0, 0, 0]; self.cr = [0] * 6; self.cnt = [0] * 6; self.cmse = [0xFFFF] * 6
        self.t0 = [0] * 6; self.frac = [0] * 6
        self.fired = collections.Counter()
    def running(self, i): return bool((self.str[i // 2] >> (i % 2)) & 1)
    def tick_len(self, i):
        if self.cr[i] & 4: raise StrictStop(f"CMT{i} LOCO count source not modeled")
        return self.m.clock.pba_div * (8, 32, 128, 512)[self.cr[i] & 3]
    def _adv(self, i, now):
        if not self.running(i): self.t0[i] = now; return
        dt = now - self.t0[i]
        if dt <= 0: return
        tl = self.tick_len(i); tot = self.frac[i] + dt; k = tot // tl
        self.frac[i] = tot % tl; self.t0[i] = now
        if k == 0: return
        P = self.cmse[i] + 1
        c = self.cnt[i]
        d = (P - c) if c <= self.cmse[i] else (0x10000 - c + P)     # counts until the clearing count
        n = 0
        if k >= d: n = 1 + (k - d) // P
        if n:
            self.cnt[i] = (k - d) % P
            self.fired[i] += n
            if self.cr[i] & 0x40: self.m.intc.request(142 + i)
            self.m.dmac.peripheral_request(1 + i)
        else:
            self.cnt[i] = (c + k) & 0xFFFF
    def advance(self, now):
        for i in range(6): self._adv(i, now)
    def next_event(self):
        now = self.m.now(); best = None
        for i in range(6):
            if not self.running(i): continue
            P = self.cmse[i] + 1; c = self.cnt[i]
            d = (P - c) if c <= self.cmse[i] else (0x10000 - c + P)
            t = now + d * self.tick_len(i) - self.frac[i]
            best = t if best is None else min(best, t)
        return best
    def _decode(self, a):
        o = a - self.BASE; u, r = o // 0x10, o % 0x10
        if r == 0: return "str", u
        ch = 2 * u + (0 if r < 8 else 1); f = {2: "cr", 4: "cnt", 6: "cmse", 8: "cr", 0xA: "cnt", 0xC: "cmse"}[r]
        return f, ch
    def read(self, a, n):
        self.advance(self.m.now())
        f, i = self._decode(a)
        if f == "str": return self.str[i]
        return getattr(self, f)[i]
    def write(self, a, n, v):
        self.advance(self.m.now())
        f, i = self._decode(a)
        if f == "str":
            for ch in (2 * i, 2 * i + 1): self.t0[ch] = self.m.now(); self.frac[ch] = 0
            self.str[i] = v & 3
        elif f == "cr": self.cr[i] = v & 0x47
        elif f == "cnt": self.cnt[i] = v & 0xFFFF; self.frac[i] = 0
        else: self.cmse[i] = v & 0xFFFF


# ------------------------------------------------------------------------------------------------ CAN (§20)
PLACEHOLDERS["CAN_BUS"] = (None, "CAN bus: mode transitions (§20.4) complete immediately; the 11-recessive-bit bus-idle "
                                 "detection after entering operation mode is treated as already satisfied. Transmit "
                                 "requests complete successfully (as if acknowledged) one CAN_FRAME_TIME after the request; "
                                 "the frames are logged. Received frames (M4) are injected by the host with their bus "
                                 "completion time (inject_rx). No arbitration/error/bus-load model.")
CAN_FRAME_TIME = 108 * 2e-6    # placeholder: ~108-bit frame at an assumed 500 kbit/s


class CANChannel(Device):
    """§20 CAN module channel i at H'FF600000 + i*H'800. CiCTLR (§20.3.1): SLPM b10, CANM[1:0] b9-8, TSPS b7-6, MLM b3,
    IDFM b2-1, MBM b0. CiSTR (§20.3.13): SLPST b10, HLTST b9, RSTST b8, SDST b1, NDST b0 (+ others not modeled).
    Entering reset mode re-initializes CiMCTLj, CiSTR (except SLPST/TFST), CiEIFR, CiRECR, CiTECR, CiTSR, CiMSSR, CiMSMR,
    CiRFCR, CiTFCR, CiTCR, CiECSR (§20.4.1). Mailboxes CiMBj (H'000-H'3FF), masks CiMKR0-9 (H'400-41F, 430/434),
    CiFIDCR0/1 (420/424), CiMKIVLR0/1 (438/428), CiMIER0/1 (43C/42C) are storage. After reset: sleep + reset (H'0500).

    M4 reception (normal mailboxes, §20.7 / §20.8.1 / Table 20.17):
      * a frame is offered at its end-of-frame time (host inject_rx) in CAN operation mode (not sleep);
      * receive mailboxes: j<32 with RECREQ=1; j>=32 with TRMREQ=0, RECREQ=1; one-shot mailboxes receive once;
      * IDFM: standard-only / extended-only / mixed (mailbox IDE must equal the frame's); RTR must match;
      * acceptance: compare SID (standard frames) or SID+EID (extended) with the mailbox ID, through CiMKRk
        (k by Figure 20.16) unless the mailbox's CiMKIVLR bit is 1 (exact compare); the first (lowest-numbered)
        matching mailbox stores the frame (§20.8 note 2);
      * store: received SID (and EID for extended frames) into the mailbox ID field (IDE/RTR kept), DLC, DATA0..DLC-1
        (bytes beyond the DLC keep their old value: 'undefined' per the manual), TSH/TSL = CiTSR;
        NEWDATA=1 (INVALDATA is never observed set: the store is atomic in the model);
      * MLM=0 overwrite mode: if NEWDATA was 1, MSGLOST=1 and the new frame overwrites; MLM=1 overrun mode: MSGLOST=1 and
        the frame is discarded (error interrupt not modeled -> counted);
      * reception complete interrupt (CAN0: vector 328, edge) if the mailbox's CiMIER bit is 1.
    Transmission complete interrupt (vector 329+6i) only if the mailbox's CiMIER bit is 1 (§20.8.2 (3))."""
    name = "can"
    def __init__(self, m, i):
        super().__init__(m); self.i = i; self.base = 0xFF600000 + 0x800 * i
        self.ctlr = 0x0500; self.slp = True; self.mode = "reset"
        self.mctl = bytearray(64); self.mem = {}
        self.regs = {}
        self.tx_log = []; self.tx_pending = {}
        self.rx_frames = []; self.rx_pos = 0           # host-injected frames: (t_sys, ident, ext, rtr, data, tag)
        self.rx_log = collections.Counter(); self.rx_stored = collections.Counter(); self.rx_lost = collections.Counter()
        self.rx_dropped = collections.Counter(); self.rx_unmatched = collections.Counter()
        self.oneshot_done = set(); self.ts_origin = 0
        self.on_tx = None                                # optional host hook(t_sys, mailbox, ident, ext, data)
        self._reset_regs()
    def _reset_regs(self):
        self.mctl = bytearray(64); self.oneshot_done = set(); self.ts_origin = self.m.now() if hasattr(self.m, "clock") else 0
        for off, v in ((0x548, 0x80), (0x54A, 0x80), (0x54D, 0), (0x54E, 0), (0x54F, 0), (0x550, self.regs.get(0x550, 0) & 0x80),
                       (0x552, 0x80), (0x553, 0), (0x554, 0), (0x558, 0)):
            self.regs[off] = v
    def claims(self, a, n):
        return self.base <= a < self.base + 0x800
    # ---- helpers
    def _m32(self, o, required=4):
        v = 0
        for k in range(4):
            if k < required and (o + k) not in self.mem:
                raise StrictStop(f"CAN{self.i}: reception needs never-written byte {self.base + o + k:#x}")
            v = (v << 8) | self.mem.get(o + k, 0)
        return v
    def _bit32(self, o_lo, o_hi, j):
        return (self._m32(o_lo if j < 32 else o_hi) >> (j & 31)) & 1
    def _mkr_off(self, j):
        if j < 16: return 0x430
        if j < 32: return 0x434
        return 0x400 + 4 * ((j - 32) // 4)
    def bit_time_sys(self):
        """One CAN bit in f(SYS) ticks from CiBCR (§20.3.2, §20.5): (1 + TSEG1 + TSEG2) Tq, Tq = (BRP+1)/fCAN,
        fCAN = peripheral bus clock B (Figure 20.11)."""
        v = int.from_bytes(bytes(self.regs.get(0x544 + k, 0) for k in range(4)), "big")
        tseg1 = ((v >> 28) & 0xF) + 1; brp = (v >> 16) & 0x3FF; tseg2 = ((v >> 8) & 7) + 1
        if tseg1 < 4 or tseg2 < 2: return None
        return (1 + tseg1 + tseg2) * (brp + 1) * self.m.clock.pbb_div
    def tsr(self, now):
        bt = self.bit_time_sys()
        if bt is None or self.mode != "operation": return 0
        return ((now - self.ts_origin) // (bt << ((self.ctlr >> 6) & 3))) & 0xFFFF
    # ---- host interface
    def inject_rx(self, frames):
        """frames: iterable of (t_sys, ident, ext, rtr, data_bytes, tag), any order; merged into the pending list."""
        pend = self.rx_frames[self.rx_pos:] + list(frames)
        pend.sort(key=lambda f: f[0])
        self.rx_frames = pend; self.rx_pos = 0
    def advance(self, now):
        for j, t in list(self.tx_pending.items()):
            if now >= t:
                del self.tx_pending[j]
                self.mctl[j] = (self.mctl[j] & ~0x02) | 0x01                   # TRMACTIVE=0, SENTDATA=1
                if self._mier(j): self.m.intc.request(329 + 6 * self.i)      # CANi transmission interrupt (Table 8.14)
        fr = self.rx_frames
        while self.rx_pos < len(fr) and fr[self.rx_pos][0] <= now:
            t, ident, ext, rtr, data, tag = fr[self.rx_pos]; self.rx_pos += 1
            self.receive(t, ident, ext, rtr, data, tag)
        if self.rx_pos > 4096:
            del fr[:self.rx_pos]; self.rx_pos = 0
    def _mier(self, j):
        try: return self._bit32(0x43C, 0x42C, j)
        except StrictStop: return 0
    def next_event(self):
        ts = list(self.tx_pending.values())
        if self.rx_pos < len(self.rx_frames): ts.append(self.rx_frames[self.rx_pos][0])
        return min(ts) if ts else None
    def receive(self, t, ident, ext, rtr, data, tag=None):
        key = (ident, ext)
        self.rx_log[key] += 1
        if self.mode != "operation" or self.slp: self.rx_dropped[key] += 1; return None
        fifo_mode = self.ctlr & 1
        if fifo_mode and self.regs[0x548] & 1:
            raise StrictStop(f"CAN{self.i} receive FIFO not modeled")
        idfm = (self.ctlr >> 1) & 3
        if idfm == 3: raise StrictStop(f"CAN{self.i} IDFM=11 (do not use)")
        if (idfm == 0 and ext) or (idfm == 1 and not ext): self.rx_unmatched[key] += 1; return None
        fid = (ident & 0x1FFFFFFF) if ext else ((ident & 0x7FF) << 18)
        base_mask = 0x1FFFFFFF if ext else 0x1FFC0000
        # FIFO mode reserves MB56–63. Normal mailboxes still receive with RFCR.RFE cleared.
        for j in range(56 if fifo_mode else 64):
            ctl = self.mctl[j]
            if j < 32:
                if not (ctl & 0x40): continue
            elif (ctl & 0xC0) != 0x40: continue
            if j in self.oneshot_done: continue
            mb = self._m32(16 * j, required=2)  # IDE, RTR and SID are all in the high halfword
            if idfm == 2 and ((mb >> 31) & 1) != int(ext): continue
            if ((mb >> 30) & 1) != int(rtr): continue
            if ext: mb = self._m32(16 * j)
            cm = base_mask
            if not self._bit32(0x438, 0x428, j): cm &= self._m32(self._mkr_off(j))
            if (fid ^ mb) & cm: continue
            return self._store(j, t, ident, ext, rtr, data, fid, mb)
        self.rx_unmatched[key] += 1
        return None
    def _store(self, j, t, ident, ext, rtr, data, fid, mb):
        ctl = self.mctl[j]; key = (ident, ext)
        oneshot = bool(ctl & 0x10)
        if ctl & 0x01 and not oneshot:
            if self.ctlr & 0x08:                                     # overrun mode: keep the old message
                self.mctl[j] = ctl | 0x04; self.rx_lost[key] += 1; return j
            ctl |= 0x04; self.rx_lost[key] += 1                      # overwrite mode: MSGLOST=1, store the new one
        o = 16 * j
        newid = (mb & 0xC0000000) | (fid if ext else ((fid & 0x1FFC0000) | (mb & 0x3FFFF)))
        for k in range(4): self.mem[o + k] = (newid >> (24 - 8 * k)) & 0xFF
        dlc = min(len(data), 8)
        self.mem[o + 4] = self.mem.get(o + 4, 0)
        self.mem[o + 5] = dlc
        if not rtr:
            for k in range(dlc): self.mem[o + 6 + k] = data[k]
        ts = self.tsr(t)
        self.mem[o + 14] = ts >> 8; self.mem[o + 15] = ts & 0xFF
        self.mctl[j] = (ctl | 0x01) & ~0x02
        if oneshot: self.oneshot_done.add(j)
        self.rx_stored[key] += 1
        if self._mier(j): self.m.intc.request(328 + 6 * self.i)       # CANi reception complete interrupt (Table 8.14)
        return j
    def _str(self):
        v = 0
        if self.slp: v |= 0x400
        if self.mode == "halt": v |= 0x200
        if self.mode == "reset": v |= 0x100
        if any(b & 0x01 for j, b in enumerate(self.mctl) if not (b & 0x80)): v |= 0x01   # NDST (§20.3.13)
        if any(b & 0x01 for j, b in enumerate(self.mctl) if j >= 32 and b & 0x80): v |= 0x02   # SDST
        return v
    def read(self, a, n):
        o = a - self.base
        if 0x540 <= o <= 0x543:
            value = self.ctlr if o < 0x542 else self._str()
            if n == 1:
                return (value >> (0 if o & 1 else 8)) & 0xFF
            return value
        if o == 0x554 and n == 2: return self.tsr(self.m.now())
        if 0x500 <= o < 0x540:
            return int.from_bytes(self.mctl[o - 0x500:o - 0x500 + n], "big")
        if o < 0x400 or 0x400 <= o < 0x440:
            v = 0
            for k in range(n):
                if (o + k) not in self.mem:
                    raise StrictStop(f"CAN{self.i} read of never-written mailbox/mask byte {a + k:#x} (reset value undefined)")
                v = (v << 8) | self.mem[o + k]
            return v
        if o in self.regs and n == 1: return self.regs[o]
        if a in self.m.regdb: return self.regs.get(o, reset_value(self.m.regdb[a][1]))
        raise StrictStop(f"CAN{self.i} read {a:#x} size {n} not modeled")
    def write(self, a, n, v):
        o = a - self.base
        # Byte accesses bypass the generic register splitter because CAN claims the whole channel range.
        if n == 1 and o == 0x540:
            v = ((v & 0xFF) << 8) | (self.ctlr & 0xFF)
        elif n == 1 and o == 0x541:
            v = (self.ctlr & 0xFF00) | (v & 0xFF)
            o = 0x540
        if o == 0x540:
            canm, slpm = (v >> 8) & 3, (v >> 10) & 1
            self.ctlr = v & 0x3FFF & ~0x2020                 # RBOC/TSRC read as 0
            if slpm:
                self.slp = True
            else:
                self.slp = False
                new = {0: "operation", 1: "reset", 2: "halt", 3: "reset"}[canm]
                if new == "reset" and self.mode != "reset": self._reset_regs()
                if new == "operation" and self.mode == "reset": self.ts_origin = self.m.now()   # TSR initialized in reset
                self.mode = new
            if v & 0x20: self.ts_origin = self.m.now()       # TSRC: time stamp counter reset (§20.3.1)
            self.m.note(f"CAN{self.i} CTLR={v:#06x} -> mode {self.mode}{' (sleep)' if self.slp else ''}")
            return
        if o in (0x542, 0x543): return
        if 0x500 <= o < 0x540:
            # §20.3.8: TRMREQ b7 / RECREQ b6 / ONESHOT b4 are R/W; TRMABT|MSGLOST b2 and SENTDATA|NEWDATA b0 are
            # write-0-to-clear (writing 1 has no effect); TRMACTIVE|INVALDATA b1 is read-only.
            for k in range(n):
                b = (v >> (8 * (n - 1 - k))) & 0xFF; j = o - 0x500 + k
                old = self.mctl[j]
                new = (b & 0xD0) | (old & 0x02) | (old & 0x05 & b)
                if j < 32: new &= 0x47
                self.mctl[j] = new
                if not (new & 0x40): self.oneshot_done.discard(j)
                if (new & 0x80) and not (old & 0x80):
                    if self.mode != "operation": continue
                    mb = bytes(self.mem.get(16 * j + q, 0) for q in range(16))
                    self.tx_log.append((self.m.now(), j, mb.hex()))
                    if self.on_tx: self.on_tx(self.m.now(), j, mb)
                    self.mctl[j] |= 0x02                                   # TRMACTIVE
                    self.tx_pending[j] = self.m.now() + int(CAN_FRAME_TIME * F_SYS)
            return
        if o < 0x440:
            for k in range(n): self.mem[o + k] = (v >> (8 * (n - 1 - k))) & 0xFF
            return
        for k in range(n): self.regs[o + k] = (v >> (8 * (n - 1 - k))) & 0xFF


# ------------------------------------------------------------------------------------------------ I/O ports (§13)
PORTS = {  # letter: (PiR address, implemented-bit mask on SH72A0 from the §13.2.2 notes)
    "A": (0xFF464000, 0x003B), "B": (0xFF464002, 0x0000), "C": (0xFF464004, 0x0300), "D": (0xFF464006, 0x00FF),
    "E": (0xFF464008, 0x00FF), "F": (0xFF46400A, 0x0000), "G": (0xFF46400C, 0x1C0F), "J": (0xFF464012, 0x0330),
    "K": (0xFF464014, 0xD103), "L": (0xFF464016, 0x0000), "N": (0xFF46401A, 0x003F)}
# External pin levels the manual cannot give. Each is a documented placeholder (see M2_RESULTS.md).
PIN_INPUTS = {
    ("G", 1): (1, "PG01 (GPIO input, PG01S=0, PGDR b1=0): the app spins at 0x4D9BE until 3 consecutive reads of 1. "
                  "External signal of unknown origin; placeholder = high."),
}
PLACEHOLDERS["PIN_INPUTS"] = (None, "port input pin levels: see PIN_INPUTS in periph.py")
PORT_FN_BASE = {"A": 0xFF464060, "C": 0xFF464080 - 8, "D": 0xFF464088, "E": 0xFF464098, "G": 0xFF4640B0,
                "J": 0xFF4640C8, "K": 0xFF4640D8 - 0, "N": 0xFF464108}     # PiS pin-function register of bit 0


def const_pin(level):
    """A modeled external pin with a constant level (Ports.dynamic value); periph_core.c serves it without Python."""
    f = lambda: level
    f._const = level
    return f


class Ports(Device):
    """§13.2.2 PiR: output bits drive the pin; reading returns the register value (PFS0.PRFS=0) or the pin state
    (PRFS=1) for outputs, and always the pin state for inputs. §13.2.3 PiDR: 1 = output. §13.2.10 PFS0.PRFS b15.
    Pin state of a GPIO output = the output value. Pin state of an input or of a pin assigned to a peripheral function
    (PiS != 0, PFEN0 enabled) is external / peripheral-driven: inputs come from PIN_INPUTS, anything else is a strict stop.
    PPR / PiS / PVSR / PUR / PFEN0 / POE registers are R/W storage (latch)."""
    name = "ports"
    def __init__(self, m):
        super().__init__(m)
        self.pr = {k: 0 for k in PORTS}; self.dr = {k: 0 for k in PORTS}
        self.unknown = collections.Counter()
        self.dynamic = {}            # (port, bit) -> callable() giving a modeled external pin level
        self.by_addr = {}
        for k, (a, mask) in PORTS.items(): self.by_addr[a] = (k, "r"); self.by_addr[a + 0x20] = (k, "dr")
    def _pin_fn(self, k, bit):
        a = PORT_FN_BASE.get(k)
        if a is None: return 0
        reg = a + bit
        if reg not in self.m.regdb: return 0
        return self.m.latch.read(reg, 1)
    def read(self, a, n):
        k, f = self.by_addr[a]
        if f == "dr": return self.dr[k]
        prfs = (self.m.latch.read(0xFF464140, 2) >> 15) & 1
        mask = PORTS[k][1]; v = 0
        for bit in range(16):
            if not (mask >> bit) & 1: continue
            out = (self.dr[k] >> bit) & 1
            fn = self._pin_fn(k, bit)
            if out and (not prfs or fn == 0):
                lvl = (self.pr[k] >> bit) & 1
            elif (k, bit) == ("G", 10) and out and fn == 0x12:
                lvl = self.m.mtu.tioc0a()                    # PG10S=10010: TIOC0A output (§13.2.20)
            elif (k, bit) in self.dynamic:
                lvl = self.dynamic[(k, bit)]()
            elif (k, bit) in PIN_INPUTS:
                lvl = PIN_INPUTS[(k, bit)][0]
            else:
                # pin level unknown (peripheral-driven output or external input without a placeholder): return the
                # PiR latch bit and record it; a loop that waits on such a bit shows up as a STALL and gets a
                # documented placeholder in PIN_INPUTS instead.
                self.unknown[(k, bit, "periph" if out else "input")] += 1
                lvl = (self.pr[k] >> bit) & 1
            v |= lvl << bit
        return v
    def fast_spec(self, a, n, r):
        """M4: PGR is constant until the SBI0 master's next frame-line event or the next possible TIOC0A level
        change (PG10), or a write."""
        k, f = self.by_addr[a]
        if f != "r" or k != "G": return None
        now = self.m.now(); exp = []
        t = self.m.sbi[0]._master_next()
        if t is not None: exp.append(t)
        mtu = self.m.mtu; c0 = mtu.ch[0]
        if c0.running and (self.dr["G"] >> 10) & 1 and self._pin_fn("G", 10) == 0x12:
            tl = c0.tick_len(); P = c0.gr["D"] + 1; g = c0.gr["A"]; last = mtu._last_clear(now)
            n_t = mtu.tioc_t0 + ((now - mtu.tioc_t0) // (P * tl) + 1) * (P * tl)
            for t in (last + (g + 1) * tl, last + P * tl, n_t):
                if t > now: exp.append(t)
        return ("const", r, min(exp) if exp else 0)
    def write(self, a, n, v):
        k, f = self.by_addr[a]
        if f == "dr": self.dr[k] = v & 0xFFFF
        else: self.pr[k] = v & 0xFFFF


# ------------------------------------------------------------------------------------------------ SBI (§18)
PLACEHOLDERS["SBI_MASTER"] = (None, "SBI0 runs as SPI SLAVE (SB0CR0.MSTR=0); serial transfers are clocked by an external "
                                    "master (unknown device/protocol). The placeholder clocks a frame every SPI_FRAME_PERIOD, "
                                    "one word per SPI_WORD_TIME. The default frame has 28 words from the SRAM dump at H'FFF88880 "
                                    "and signals ready on PG01. Boot profiles can supply their own frame and ready pin. "
                                    "With spi_master=False no slave transfer ever completes.")
SPI_FRAME_PERIOD = 1e-3      # placeholder (s)
SPI_WORD_TIME = 2e-6         # placeholder (s)
SPI_LEAD = 50e-6             # placeholder (s): frame line rise -> first clocked word
SPI_TRAIL = 5e-6             # placeholder (s): last word -> frame completion callback


def live_spi_frame():
    p = os.environ.get("SH2A_SRAM_DUMP")
    if not p or not os.path.exists(os.path.expanduser(p)):
        import sys; print("note: SH2A_SRAM_DUMP not set -> SPI partner frame is all zeros (placeholder)", file=sys.stderr); d = bytes(56)
    else:
        d = open(os.path.expanduser(p), "rb").read()[0x8880:0x8880 + 56]
    return [int.from_bytes(d[k:k + 2], "big") for k in range(0, 56, 2)]


def _spi_master_state(frame):
    data = live_spi_frame() if frame is None else list(frame)
    if not 1 <= len(data) <= 64:
        raise ValueError("SBI0 peer frame must contain 1 to 64 words")
    return {"data": data, "k": 0, "frames": 0, "words": 0, "frame_start": 0, "last": 0,
            "phase": "idle", "underruns": 0, "ignored": 0, "period": int(SPI_FRAME_PERIOD * F_SYS),
            "word": int(SPI_WORD_TIME * F_SYS), "lead": int(SPI_LEAD * F_SYS), "trail": int(SPI_TRAIL * F_SYS)}


class SBI(Device):
    """§18 SBI channel i (H'FF620000 + i*H'100). SBiCR0 (§18.2.1): SPRIE b7, SPE b6, SPTIE b5, SPEIE b4, MSTR b3.
    SBiSR (§18.2.4): SPRF b7, SPTEF b5, PERF b3, MODF b2, IDLNF b1, OVRF b0. Flag rules from §18.3.7:
    (1) DR write with SPTEF=1 -> SPTEF=0, data to transmit buffer; (2) if the shift register is empty the buffer is copied
    to it and SPTEF=1. With SPE=0, SPTEF is initialized to 1. Interrupt/DMA sources (Table 18.15): receive = SPRIE&SPRF
    (vector 403+i, DCTG 162+i), transmit = SPTIE&SPTEF (vector 407+i, DCTG 166+i); INTC lists both as edge type, so
    a request is issued when the condition becomes true. Slave-mode transfers need an external master (placeholder)."""
    name = "sbi"
    def __init__(self, m, i):
        super().__init__(m); self.i = i; self.base = 0xFF620000 + 0x100 * i
        self.cr0 = 0; self.sptef = 1; self.sprf = 0; self.err = 0
        self.txbuf = None; self.shift = None; self.rxbuf = 0
        self.regs = {}
        self.tx_cond = False; self.rx_cond = False
        self.tx_words = []
    def claims(self, a, n): return self.base <= a < self.base + 0x20
    def _update_irq(self):
        tx = bool(self.cr0 & 0x20 and self.sptef)
        rx = bool(self.cr0 & 0x80 and self.sprf)
        if tx and not self.tx_cond:
            self.m.intc.request(407 + self.i); self.m.dmac.peripheral_request(166 + self.i)
        if rx and not self.rx_cond:
            self.m.intc.request(403 + self.i); self.m.dmac.peripheral_request(162 + self.i)
        self.tx_cond, self.rx_cond = tx, rx
    def _load_shift(self):
        if self.txbuf is not None and self.shift is None and self.cr0 & 0x40:
            self.shift = self.txbuf; self.txbuf = None; self.sptef = 1
            self.tx_words.append(self.shift)
            self.tx_cond = False                    # SPTEF 0 -> 1: a new transmit-buffer-empty request (§18.3.7 (2))
    # ---- optional placeholder external master (slave-mode clocking) and frame line
    # The line rises at frame_start, stays high through the lead-in and falls as the last word is clocked.
    # The timing constants are placeholders. Clarity uses PG01 (high wait at 0x4D9BE, low wait at 0x4DAB2).
    master = None
    def _master_next(self):
        ms = self.master
        if ms is None: return None
        if ms["phase"] == "idle": return ms["frame_start"]
        if ms["phase"] == "tail": return ms["last"] + ms["trail"]
        return max(ms["frame_start"] + ms["lead"], ms["last"] + ms["word"])
    def pg01(self):
        self.advance(self.m.now())
        ms = self.master
        return 1 if ms and ms["phase"] in ("active",) else 0
    def advance(self, now):
        ms = self.master
        while ms is not None:
            t = self._master_next()
            if t is None or t > now: return
            if ms["phase"] == "idle":
                ms["phase"] = "active"; ms["k"] = 0; continue
            if ms["phase"] == "tail":
                ms["phase"] = "idle"; ms["frames"] += 1
                if ms.get("on_frame"): ms["on_frame"](ms)
                ms["frame_start"] = max(ms["frame_start"] + ms["period"], t); continue
            miso = ms["data"][ms["k"]]
            if ms["k"] == 0: ms["frame_rx"] = 0
            if self.cr0 & 0x40:                                  # slave enabled: a word is shifted in/out
                ms["frame_rx"] = ms.get("frame_rx", 0) + 1
                if self.shift is None: ms["underruns"] += 1      # nothing loaded: slave output undefined (not modeled)
                self.shift = None
                if self.sprf: self.err |= 0x01                   # OVRF (§18.3.8)
                elif not (self.err & 0x01): self.rxbuf = miso; self.sprf = 1
            else:
                ms["ignored"] += 1
            ms["last"] = t; ms["k"] += 1; ms["words"] += 1
            if ms["k"] >= len(ms["data"]): ms["phase"] = "tail"
            self._load_shift(); self._update_irq()
    def next_event(self): return self._master_next()
    def read(self, a, n):
        o = a - self.base
        if o == 0: return self.cr0
        if o == 3:
            self._sr_read = self.sr()
            return self._sr_read
        if o == 4:
            if self.regs.get(0xB, 0) & 0x10: return 0 if not self.sptef else (self.txbuf or 0)
            v = self.rxbuf; self.sprf = 0; self._update_irq(); return v if n == 4 else v & 0xFFFF
        if o == 9:
            return 0
        return self.regs.get(o, reset_value(self.m.regdb[a][1]) if a in self.m.regdb else 0)
    def sr(self):
        idl = 1 if (self.cr0 & 0x40 and not (self.cr0 & 0x08)) else 0       # slave: IDLNF=1 while SPE=1
        return (self.sprf << 7) | (self.sptef << 5) | self.err | (idl << 1)
    def write(self, a, n, v):
        o = a - self.base
        if o == 0:
            if v & 0x08: raise StrictStop(f"SBI{self.i} master mode (MSTR=1) not modeled")
            old = self.cr0; self.cr0 = v & 0xFF
            if not (v & 0x40):                         # SPE=0: initialize (§18.3.9): SPTEF=1, buffers empty
                self.sptef = 1; self.txbuf = None; self.shift = None
            self._update_irq(); return
        if o == 3:
            rd = getattr(self, "_sr_read", 0)
            if not (v & 0x80) and rd & 0x80: self.sprf = 0
            if not (v & 0x20) and rd & 0x20:
                self.sptef = 0                         # SPTEF written 0 after reading 1 -> shift-in (§18.3.11 (1-1))
            self.err &= ~((~v) & rd & 0x0D)
            self._load_shift(); self._update_irq(); return
        if o == 4:
            if self.sptef:
                self.txbuf = v & (0xFFFFFFFF if n == 4 else 0xFFFF); self.sptef = 0
                self._load_shift()
            self._update_irq(); return
        self.regs[o] = v
        if o == 0xB and n == 1: pass


class _SBIDR:
    """Routes 16-bit accesses of SBiDR (offset 4) straight to the SBI model (§18.2.5, SPLW=0 word frames)."""
    def __init__(self, sb): self.sb = sb
    def claims(self, a, n):
        if a == self.sb.base + 4 and n == 2:
            if self.sb.regs.get(0xB, 0) & 0x20: raise StrictStop("SBiDR word access with SPLW=1 (longword frames)")
            return True
        return False
    def read(self, a, n): return self.sb.read(a, n)
    def write(self, a, n, v): return self.sb.write(a, n, v)


# ------------------------------------------------------------------------------------------------ WDT (§10)
PLACEHOLDERS["LOCO_HZ"] = (125_000, "Low-speed on-chip oscillator f(LOCO) = 125 kHz nominal (§5.3.2); tolerance not modeled.")


class WDT(Device):
    """§10 WDT. WDTCR0 (H'FF468002, write-once): CSS[1:0] b7-6 (00 PBA/16, 01 PBA/128, 11 LOCO), RPS0 b4-3,
    TOPS[1:0] b2-1 (1024/4096/8192/16384 cycles). WDTRR (H'FF468003): writing H'00 then H'FF reloads the 14-bit
    down-counter; underflow resets the MCU (§10.2.1). Modeled: counting from the WDTCR0 write, reload on the
    H'00,H'FF sequence, underflow -> host stop 'WDT reset'. Not modeled: the refresh-window (non-refresh period) reset
    of Figure 10.2 (RPS0/RPS1)."""
    name = "wdt"
    def __init__(self, m):
        super().__init__(m)
        self.cr0 = 0xDE; self.cr1 = 0x03; self.started = False; self.reload_t = 0; self.last = None
        self.refreshes = 0; self.fired = False; self.cr0_written = False
    def period(self):
        cyc = (1024, 4096, 8192, 16384)[(self.cr0 >> 1) & 3]
        css = (self.cr0 >> 6) & 3
        if css == 3: return int(cyc * F_SYS / PLACEHOLDERS["LOCO_HZ"][0])
        if css == 2: raise StrictStop("WDTCR0.CSS=10 (setting prohibited)")
        return cyc * self.m.clock.pba_div * (16 if css == 0 else 128)
    def read(self, a, n):
        if a == 0xFF468002: return self.cr0
        if a == 0xFF468013: return self.cr1
        if a == 0xFF468000:
            if not self.started: return 0x3FFF
            rem = self.period() - (self.m.now() - self.reload_t)
            cyc = (1024, 4096, 8192, 16384)[(self.cr0 >> 1) & 3]
            return max(0, rem * cyc // self.period())
        return 0
    def write(self, a, n, v):
        if a == 0xFF468002:
            if self.cr0_written: return                    # "WDTCR0 can be written only once after a reset" (§10.2.2)
            self.cr0_written = True
            self.cr0 = v & 0xDE; self.started = True; self.reload_t = self.m.now()
        elif a == 0xFF468013: self.cr1 = v & 3
        elif a == 0xFF468003:
            if v == 0xFF and self.last == 0x00:
                self.refreshes += 1; self.started = True; self.reload_t = self.m.now()
            self.last = v
    def next_event(self):
        return self.reload_t + self.period() if self.started else None
    def advance(self, now):
        if self.started and now >= self.reload_t + self.period() and not self.fired:
            self.fired = True
            raise StrictStop(f"WDT underflow -> MCU reset (no refresh for {self.period() / F_SYS * 1e3:.1f} ms)")


# ------------------------------------------------------------------------------------------------ A/D converters (§21, §22)
# Constant conversion results (placeholder for the analog front end). Values are the raw data-register words the running
# ECU left in RAM in the live SRAM dump: the firmware's own raw-snapshot routines FUN_35070 / FUN_350AA copy
# AD0DR0-4, AD1DR31, AD1DR4, AD1DR5 to H'FFF80040.. and AD1DR16, AD1DR17, AD1DR24, AD1DR28, AD1DR30, AD0DR5 to
# H'FFF80050.. (left-aligned format, AD0CEX/AD1CEX.ADRFMT=0).
ADC_LIVE = {k: 0x8000 for k in [("AD0", c) for c in range(6)] + [("AD1", c) for c in (31, 4, 5, 16, 17, 24, 28, 30)]}   # mid-scale defaults
_p = os.environ.get("SH2A_ADC_LIVE")       # your own car's values: JSON {"AD0:0": 32368, "AD1:16": 31808, ...}
if _p:
    for _k, _v in json.load(open(os.path.expanduser(_p))).items():
        _u, _c = _k.split(":"); ADC_LIVE[(_u, int(_c))] = int(_v)
PLACEHOLDERS["ADC_VALUES"] = (None, "A/D results are constants taken from the live SRAM raw-ADC snapshot (H'FFF80040-5F); "
                                    "channels not in the snapshot convert to mid-scale (AD0 H'8000 / AD1 H'8000) and are "
                                    "listed as unknown.")


# ------------------------------------------------------------------------------------------------ CURRENT: motor + supply
# Motor electrical model and supply-voltage model (CURRENT_RESULTS.md). FIRMWARE FACTS used (CleanPTM image):
#  * Phase-current shunts: AD0DR0/1/2 = phase 0/1/2 (DMA0 -> 0xFFF8853C.., FUN_354CA -> 0xFFF885F8..; FUN_36FF0 maps
#    AD0DR0 -> 0xFFF886B4 (+0x30 of the 0xFFF88684 block), AD0DR1 -> +0x32, AD0DR2 -> +0x34). Conversion FUN_35C98:
#    I = -((raw16 * 0x53B1 + 0xD6278000) >> 16) = 10712.5 - 0.32692 * raw16 (raw16 = left-aligned 16-bit result).
#  * Phase k is driven by compare register (MT4GRB, MT4GRA, MT3GRB)[k] (buffers MT4GRD/MT4GRC/MT3GRD written by
#    FUN_3505E from FUN_37868: C = (0x8000 - V) * 0x7EF >> 16, V = phase voltage command Q15, 0x3F7 = 50 %).
#    Low-side shunt: the phase current is seen only while the low-side switch conducts (carrier below C); the trough
#    scan (TRG4AN) is the measurement, the crest scan (TRG4BN, low sides off) the zero reference (FUN_35612/36984).
#  * Park transform is power-invariant (sine table 0x48714 amplitude 3344/4096 = sqrt(2/3)); phase order k = 0, 1, 2
#    at theta, theta - 120 deg, theta + 120 deg; electrical angle 0xFFF88550 = -theta_resolver - 152.0 deg (fit).
#  * Bridge enable: the inverter runs only when 0xFFF8891A has b3|b4 (main supply switches) and b9 (FUN_44284/44350
#    PWM-run bit); that word is the firmware's own switch command (its hardware path goes through the SBI0 partner and
#    is not observable) -> read from RAM (MODEL SHORTCUT, documented).
# Everything electrical below is a PLACEHOLDER with the basis given in CURRENT_RESULTS.md §3.
MOTOR_ON = True
MOTOR_I_LSB = 0.01                 # A per firmware phase-current count (PLACEHOLDER; 801B2 = Iq_ref range +-8400 -> 84 A)
MOTOR_G = 65536.0 / 0x53B1 / MOTOR_I_LSB   # ADC raw16 counts per A (inverse of FUN_35C98 slope)
MOTOR_R = 0.0343                   # ohm per phase: FIT of logged 0x1AB (= Vq*Iq power, motor_fit.py) gives R*I_LSB = 3.43e-4
MOTOR_L = 0.0343 / 1402.0          # H (24.5 uH): INFERENCE, current-PI zero Ki/Kp = 0x334/0xB6E per 200 us = 1402/s = R/L
MOTOR_LAMBDA = 0.00572             # Wb peak flux linkage per phase: FIT of logged 0x1AB (motor_fit.py)
MOTOR_THETA_OFF = -152.0           # deg: motor electrical angle = -(resolver electrical angle) + this (FIT, see §1.5)
MOTOR_DT_MAX = 2000                # sys ticks (25 us): longest integration step
MOTOR_BRIDGE_MASK = 0x0218         # 0xFFF8891A bits that must all be set for the inverter to conduct
TWO_PI_3 = 2.0 * 3.141592653589793 / 3.0
DEG = 3.141592653589793 / 180.0


class Motor:
    """3-phase surface PMSM, amplitude-invariant d/q state (physical A), driven by the active PWM compare registers.
    Per step h (<= MOTOR_DT_MAX): phase voltages v_k = Vbus * d_k - sgn(i_k) * Vbus * Td/T (dead time), d_k = (CD + DTD/2
    - C_k) / CD clipped to [0,1]; Park (amplitude-invariant) at the mid-step angle; exact solution of
    L di/dt = v - R i - j w L i - j w lambda  (i = id + j iq, w = electrical rad/s) for constant v over the step."""
    def __init__(self, m):
        self.m = m; self.t = 0; self.id = 0.0; self.iq = 0.0; self.on = MOTOR_ON
        self.push = None; self.ke = 0.0; self.phase = 0.0; self.sens = None; self.n_int = 0
    def angle(self, t):
        """(steering-side resolver angle in deg, its rate in deg/s) at sys tick t."""
        if self.push is not None:
            t0, th0, w = self.push
            return th0 + w * ((t - t0) / F_SYS), w
        s = self.sens
        if s is not None and s.use_resolver:
            tl = s.tlog(t); ts, vs = s.angle.ts, s.angle.vs
            import bisect
            i = bisect.bisect_right(ts, tl); n = len(ts)
            if i <= 0: return vs[0], 0.0
            if i >= n: return vs[n - 1], 0.0
            t0, t1, v0, v1 = ts[i - 1], ts[i], vs[i - 1], vs[i]
            if t1 > t0:
                sl = (v1 - v0) / (t1 - t0)
                th = v0 + (v1 - v0) * (tl - t0) / (t1 - t0)
            else: sl = 0.0; th = v1
            if s.tmap is not None: sl = sl / s.tmap.K
            return th, sl
        return 0.0, 0.0
    def bridge(self):
        return (self.m.cpu.read(getattr(self.m, "motor_en_cell", 0xFFF8891A), 2) & MOTOR_BRIDGE_MASK) == MOTOR_BRIDGE_MASK   # per-image cell (family_current.py)
    def vbus(self, t):
        sp = self.m.supply
        if sp is not None and sp.on: return sp.v_bridge(t)
        return ADC_LIVE[("AD1", 16)] * 30.0 / 65536.0
    def integrate(self, t1):
        """advance the electrical state to sys tick t1 with the compare registers currently active"""
        t = self.t
        if t1 <= t: return
        self.t = t1
        if not self.on: return
        if not self.bridge():
            self.id = 0.0; self.iq = 0.0; return
        mtu = self.m.mtu
        tcdr = mtu.other.get(0xFFFF8214, 0xFFFF); dtd = mtu.other.get(0xFFFF8216, 0)
        if not mtu._buf_active() or tcdr == 0 or tcdr == 0xFFFF:
            self.id = 0.0; self.iq = 0.0; return
        C = (mtu.ch[4].gr["B"], mtu.ch[4].gr["A"], mtu.ch[3].gr["B"])
        d = [min(1.0, max(0.0, (tcdr + dtd / 2.0 - c) / tcdr)) for c in C]
        tdf = dtd / (2.0 * tcdr)
        R, L, lam = MOTOR_R, MOTOR_L, MOTOR_LAMBDA
        while t < t1:
            t2 = min(t1, t + MOTOR_DT_MAX)
            h = (t2 - t) / F_SYS
            th_s, w_s = self.angle(t + (t2 - t) // 2)
            th = (MOTOR_THETA_OFF - (self.ke * th_s + self.phase)) * DEG
            we = -self.ke * w_s * DEG
            vb = self.vbus(t)
            vd = 0.0; vq = 0.0
            for k in range(3):
                a = th - k * TWO_PI_3
                ca = math.cos(a); sa = math.sin(a)
                ik = self.id * ca - self.iq * sa
                vk = vb * d[k]
                if ik > 0.0: vk = vk - vb * tdf
                elif ik < 0.0: vk = vk + vb * tdf
                vd = vd + vk * ca; vq = vq - vk * sa
            vd = vd * (2.0 / 3.0); vq = vq * (2.0 / 3.0)
            are = R / L
            ex = math.exp(-are * h)
            e_re = ex * math.cos(we * h); e_im = -(ex * math.sin(we * h))
            n_re = 1.0 - e_re; n_im = -e_im
            den = are * are + we * we
            g_re = (n_re * are + n_im * we) / den; g_im = (n_im * are - n_re * we) / den
            u_re = vd / L; u_im = (vq - we * lam) / L
            i_d = self.id * e_re - self.iq * e_im + u_re * g_re - u_im * g_im
            i_q = self.id * e_im + self.iq * e_re + u_re * g_im + u_im * g_re
            self.id = i_d; self.iq = i_q
            self.n_int += 1
            t = t2
    def advance(self, t1):
        self.m.mtu.buf_sync(t1); self.integrate(t1)
    def set_push(self, t0, th0, w, ke, phase):
        """host angle source (closed loop): steering-side resolver angle th0 (deg) at sys tick t0, rate w (deg/s)"""
        self.push = (t0, th0, w); self.ke = ke; self.phase = phase
    def get_dq(self): return self.id, self.iq
    def sample(self, ch, n, t_end, sel):
        """AD0DR0..2 raw16 for channel ch (n-th in the scan) of the scan ending at t_end. The shunt sees the phase
        current only while that phase's low-side switch conducts. Which instant the scan stands for is taken from the
        firmware's own arming (AD1 ISR FUN_44DEA alternates AD0STRSL each 50 us): sel = 11 (TRG4AN+TRG4BN armed,
        DMA0 -> 0xFFF8853C) = the trough sample, TRG4AN at MT4CNT = MT4ADSRCSEA on the down-count; sel = 10 (TRG4BN
        only, DMA2 -> 0xFFF88542) = the crest (zero-reference) sample, TRG4BN at MT4CNT = MT4ADSRCSEB on the up-count.
        The channel is sampled m = (tD + tSPL + 50 n) f(PBA) cycles after the trigger (Table 21.9 terms) on a
        triangular carrier of half-period MT34CD; the low side conducts iff carrier < C - MT34DTD. (The emulated MTU
        restarts MT3/MT4 at every MT0 clear, so only TRG4BN fires there; the sampled carrier position is therefore
        reconstructed from the trigger settings instead of read from the emulated counter.)"""
        self.advance(t_end)
        live = ADC_LIVE[("AD0", ch)]
        if self.id == 0.0 and self.iq == 0.0: return live
        mtu = self.m.mtu
        C = (mtu.ch[4].gr["B"], mtu.ch[4].gr["A"], mtu.ch[3].gr["B"])[ch]
        tcdr = mtu.other.get(0xFFFF8214, 0xFFFF); dtd = mtu.other.get(0xFFFF8216, 0)
        adc = self.m.adcs[0]
        cyc = (6 if adc.trig_kind == "mtu" else 7) + 30 + (50 if adc.regs.get(0x30, 0) & 0x0800 else 0) + 50 * n
        mt = (cyc * self.m.clock.pba_div) // mtu.ch[4].tick_len()
        if sel == 11:
            sea = mtu.other.get(0xFFFF8244, 0xFFFF)
            k = sea - mt if mt <= sea else mt - sea
        else:
            u = mtu.other.get(0xFFFF8246, 0xFFFF) + mt
            k = u if u <= tcdr else 2 * tcdr - u
        if not (k < C - dtd): return live
        th_s, w_s = self.angle(t_end)
        a = (MOTOR_THETA_OFF - (self.ke * th_s + self.phase)) * DEG - ch * TWO_PI_3
        ik = self.id * math.cos(a) - self.iq * math.sin(a)
        v = live - int(round(MOTOR_G * ik))
        return max(0, min(0xFFF0, v))


# Supply model (opt-in: Machine.supply.on, replay --supply-model). FIRMWARE FACTS: AD1DR16 = switched (bridge) supply,
# 0xFFF885A6 = AD1DR16 * 0x1E00 >> 16 = V * 256 (30 V full scale, FUN_34BEC); AD1DR4 = unswitched battery/IGN,
# FUN_35244 (>= 9 V for 25 ticks -> 0xFFF889B0 b2). Commands: 0xFFF88934 -> 0xFFF8891A b2 (precharge, power-up state 3
# test FUN_3A0C0 needs V >= 4 V), b3 / b4 (the two series supply switches, state-1 test FUN_39F3A needs V < 5.5 V with
# only one of them on), b3&b4 = run (0x0BF9). PLACEHOLDERS: ramp and time constants, precharge level.
SUPPLY_T_RAMP = 0.002              # s, battery/IGN rise at power-up (PLACEHOLDER)
SUPPLY_V_MAIN = ADC_LIVE[("AD1", 16)] * 30.0 / 65536.0     # 14.56 V: live AD1DR16 (running car)
SUPPLY_PRE = 0.85                  # precharge level / main (PLACEHOLDER)
SUPPLY_TAU = (0.001, 0.010, 0.050) # s: main switches on, precharge, discharge (PLACEHOLDERS)


class Supply:
    def __init__(self, m):
        self.m = m; self.on = False; self.v = 0.0; self.t = 0
    def ramp(self, t):
        x = (t / F_SYS) / SUPPLY_T_RAMP
        return 1.0 if x >= 1.0 else x
    def v_bridge(self, t):
        if t > self.t:
            c = self.m.cpu.read(getattr(self.m, "motor_en_cell", 0xFFF8891A), 2)
            vm = SUPPLY_V_MAIN * self.ramp(t)
            if c & 0x18 == 0x18: tgt = vm; tau = SUPPLY_TAU[0]
            elif c & 0x04: tgt = vm * SUPPLY_PRE; tau = SUPPLY_TAU[1]
            else: tgt = 0.0; tau = SUPPLY_TAU[2]
            self.v = tgt + (self.v - tgt) * math.exp(-((t - self.t) / F_SYS) / tau)
            self.t = t
        return self.v
    def sample(self, ch, t_end):
        if ch == 4: return max(0, min(0xFFF0, int(round(ADC_LIVE[("AD1", 4)] * self.ramp(t_end)))))
        if ch == 16: return max(0, min(0xFFF0, int(round(self.v_bridge(t_end) * 65536.0 / 30.0))))
        return None


class ADC(Device):
    """AD0 (§21, 12-bit, 6 channels, H'FFFE7800) and AD1 (§22, 10-bit, H'FFFE8000), scan conversion only.
    ADnCR (§21.2.2/§22.2.2): ADST b7 (rising edge starts a scan), ADCS b6 (continuous), ADIE b4, TRGE b1, EXTRG b0.
    ADnCSR: ADSCACT b7, ADF b0 (set at end of each scan; cleared by writing 0 after reading 1, or when the DMAC is
    started by ADI). Triggers: AD0 = MTU source selected by AD0STRSL (Table 21.8); AD1 = MTU sources enabled in
    AD1SCEN1 b15-8 (Table 22.10). A trigger is ignored while a scan is active (§21.2.2 notes).
    Scan time (Table 21.9 / 22.11, f(PBA) cycles): AD0 tD(6 MTU / 7 software) + tSPL 30 + tDIAG 50 (if DIAGM) +
    50*n + tED 12; AD1 (CKS=0) 7 + 20 + 30*n + 4, (CKS=1) 12 + 40 + 60*n + 7.
    End of scan: ADF=1; if ADIE, scan-end interrupt request (AD0: vector 214, AD1: vector 148, edge) and DMA request
    (DCTG 73 / 7). Interrupt conversion (AD1ICENx) is not modeled (strict if enabled)."""
    name = "adc"
    def __init__(self, m, unit):
        super().__init__(m); self.unit = unit
        self.base = 0xFFFE7800 if unit == 0 else 0xFFFE8000
        self.cr = 0; self.adf = 0; self.active_until = None; self.trig_kind = None; self.scan_start = 0; self.scan_sel = 0
        self.data = {}; self.regs = {}
        self.scans = 0; self.unknown = collections.Counter()
        self.vec = 214 if unit == 0 else 148; self.dctg = 73 if unit == 0 else 7
    def claims(self, a, n): return False
    def channels(self):
        if self.unit == 0: return [c for c in range(6) if (self.regs.get(0x20, 0) >> c) & 1]
        chans = []
        csl0, csl1, csl2 = self.regs.get(0x26, 0), self.regs.get(0x28, 0), self.regs.get(0x2A, 0)
        for c in range(16):
            if (csl0 >> c) & 1: chans.append(c)
        for c in range(16):
            if (csl1 >> c) & 1: chans.append(16 + c)
        for c in range(16):
            if (csl2 >> c) & 1: chans.append(32 + c)
        return chans
    def scan_time(self, trig):
        n = len(self.channels())
        if self.unit == 0:
            cyc = (6 if trig == "mtu" else 7) + 30 + (50 if self.regs.get(0x30, 0) & 0x0800 else 0) + 50 * n + 12
        else:
            cyc = (7 + 20 + 30 * n + 4) if not (self.regs.get(0x30, 0) & 0x80) else (12 + 40 + 60 * n + 7)
        return cyc * self.m.clock.pba_div
    def start(self, trig):
        if self.active_until is not None: return
        if self.unit == 1 and any(self.regs.get(o, 0) for o in (0x04, 0x06, 0x08)):
            raise StrictStop("AD1 interrupt conversion (AD1ICENx) not modeled")
        self.scan_start = self.m.now(); self.scan_sel = self.regs.get(0x90, 0) & 0x1F
        self.active_until = self.m.now() + self.scan_time(trig); self.trig_kind = trig
    def mtu_trigger(self, name):
        if not (self.cr & 0x02) or (self.cr & 0x01): return          # TRGE=1, EXTRG=0 selects the timer source
        if self.unit == 0:
            sel = self.regs.get(0x90, 0) & 0x1F
            ok = {1: ("TRGA0N",), 2: ("TRGA1N",), 3: ("TRGA2N",), 4: ("TRGA3N",), 5: ("TRGA4N",), 6: ("TRGA6N",),
                  7: ("TRGA7N",), 8: ("TRG0N",), 9: ("TRG4AN",), 10: ("TRG4BN",), 11: ("TRG4AN", "TRG4BN")}.get(sel)
            if sel in (12, 13, 14, 15, 16): raise StrictStop(f"AD0STRSL={sel} (interrupt skipping 2 / MT7) not modeled")
            if ok and name in ok: self.start("mtu")
        else:
            scen1 = self.regs.get(0x2E, 0)
            src = {15: "TRG0N", 14: "TRGA7N", 13: "TRGA6N"}
            for b, nm in src.items():
                if (scen1 >> b) & 1 and nm == name: self.start("mtu")
            if scen1 & 0x0FFF or self.regs.get(0x2C, 0): pass
    value_fn = None      # M4: optional host hook value_fn(ch, now_sys) -> 16-bit left-aligned result or None (use default)
    def _value(self, ch, n=0):
        if self.value_fn is not None:
            v = self.value_fn(ch, self.m.now())
            if v is not None: return v & 0xFFF0
        # CURRENT: motor phase currents (AD0 ch0-2, see Motor.sample) and the opt-in supply model (AD1 ch4/16),
        # evaluated at the scan end
        if self.unit == 0 and ch < 3 and self.m.motor is not None and self.m.motor.on:
            return self.m.motor.sample(ch, n, self.active_until, self.regs.get(0x90, 0) & 0x1F) & 0xFFF0
        if self.unit == 1 and self.m.supply is not None and self.m.supply.on:
            v = self.m.supply.sample(ch, self.active_until)
            if v is not None: return v & 0xFFF0
        key = ("AD0" if self.unit == 0 else "AD1", ch)
        if key in ADC_LIVE: return ADC_LIVE[key]
        self.unknown[ch] += 1; return 0x8000
    def advance(self, now):
        if self.active_until is not None and now >= self.active_until:
            chans = self.channels(); self.crest_pend = None
            for n, ch in enumerate(chans): self.data[ch] = self._value(ch, n)
            if self.unit == 0 and self.m.motor is not None and self.m.motor.on and (self.regs.get(0x90, 0) & 0x1F) == 11:
                # CURRENT: second (crest) conversion of the pair the firmware arms with AD0STRSL = 11. On the board TRG4AN
                # (trough, captured by DMA0 -> 0xFFF8853C) and TRG4BN (crest, left in AD0DR0-2 and copied by the next
                # AD1 ISR's software DMA2 -> 0xFFF88542, zero reference) both convert; the emulated carrier fires only
                # TRG4BN, so this scan provides the trough values and, once DMA0 has taken them (its ADI-started
                # transfer completes = _dma_ack), the registers present the crest values (sel = 10 geometry).
                self.crest_pend = [(ch, self.m.motor.sample(ch, n, self.active_until, 10) & 0xFFF0)
                                   for n, ch in enumerate(chans) if ch < 3]
            self.active_until = None; self.adf = 1; self.scans += 1
            if self.cr & 0x10:
                self.m.intc.request(self.vec); self.m.dmac.peripheral_request(self.dctg, ack=self._dma_ack)
            if self.cr & 0x40 and self.cr & 0x80: self.start(self.trig_kind)
    crest_pend = None
    def _dma_ack(self):
        self.adf = 0
        if self.crest_pend:
            for ch, v in self.crest_pend: self.data[ch] = v
            self.crest_pend = None
    def _dma_ack_doc(self): pass          # ADF cleared when the DMAC is started by ADI (§21.2.5); applied at the end of
                                          # that DMA transfer (assumption: the manual gives no clear latency)
    def next_event(self): return self.active_until
    def fast_spec(self, a, n, r):
        """M4: ADnCSR is constant until the scan ends (an event), a DMA ack (an event) or a write."""
        if a - self.base != 2: return None
        return ("const", r, self.active_until or 0)
    def read(self, a, n):
        self.advance(self.m.now())
        o = a - self.base
        if o == 0: return self.cr
        if o == 2: self._csr_read = self.adf; return (0x80 if self.active_until is not None else 0) | self.adf
        lo = 0x40; hi = 0x4C if self.unit == 0 else 0xA0
        if lo <= o < hi:
            ch = (o - 0x40) // 2
            v = self.data.get(ch, 0)
            fmt_right = self.regs.get(0x30, 0) & 0x8000
            if fmt_right: v >>= (4 if self.unit == 0 else 6)
            if self.unit == 0 and self.regs.get(0x30, 0) & 0x20: self.data[ch] = 0      # ACE auto-clear
            return v
        return self.regs.get(o, reset_value(self.m.regdb[a][1]) if a in self.m.regdb else 0)
    def write(self, a, n, v):
        self.advance(self.m.now())
        o = a - self.base
        if o == 0:
            old = self.cr; self.cr = v & 0xD3
            if (v & 0x80) and not (old & 0x80): self.start("sw")
            if not (v & 0x80) and (old & 0x80) and self.cr & 0x40: self.active_until = None
            return
        if o == 2:
            if not (v & 1) and getattr(self, "_csr_read", 0): self.adf = 0
            return
        self.regs[o] = v


# ------------------------------------------------------------------------------------------------ machine
class Machine:
    POLL_LIMIT = 5000
    STALL_SYS = int(0.2 * F_SYS)      # an unchanged poll must also last 200 ms of virtual time to count as a stall
    c_periph = False
    def __new__(cls, *a, **kw):
        if cls is Machine and C_PERIPH: return super().__new__(CMachine)
        return super().__new__(cls)
    def _push_clock(self): pass
    def __init__(self, cpu, names=None, log_cap=200000, spi_master=False, *, sbi0_frame=None, sbi0_ready_bit=1):
        self.cpu = cpu
        self.regdb = load_regdb()
        self.names = names or {}
        self.notes = []
        self.log = collections.deque(maxlen=log_cap); self.log_cap = log_cap
        self.count = collections.Counter()
        self.first = {}
        self.unmodeled = collections.Counter()
        self.stall = None; self._poll = (None, None, None, 0, 0)
        self.stop_reason = None
        self.max_sys = None
        self.latch = Latch(self)
        self.clock = Clock(self)
        self.intc = INTC(self)
        self.mtu = MTU(self)
        self.dmac = DMAC(self)
        self.fcu = FCU(self)
        self.cmt = CMT(self)
        self.ports = Ports(self)
        self.sbi = [SBI(self, i) for i in range(4)]
        self.wdt = WDT(self)
        self.adcs = [ADC(self, 0), ADC(self, 1)]
        self.motor = Motor(self); self.mtu.motor = self.motor; self.supply = Supply(self)
        if spi_master:
            self.sbi[0].master = _spi_master_state(sbi0_frame)
            self.ports.dynamic[("G", sbi0_ready_bit)] = self.sbi[0].pg01
        self.can = [CANChannel(self, i) for i in range(6)]
        self.devices = [self.clock, self.intc, self.mtu, self.dmac, self.fcu, self.cmt, self.wdt] + self.sbi + self.adcs + self.can
        self.range_devs = [self.intc] + self.can          # devices that also own addresses absent from the register tables
        # M4 fix: SBiDR is a 16-bit-frame buffer under SPLW=0 (§18.2.5): a word access at H'FF62x004 reads/writes one
        # frame. The generic splitter treated it as the upper half of a 32-bit register (DMA4/DMA5 moved zeros).
        self.range_devs += [_SBIDR(sb) for sb in self.sbi]
        self.owner = {}
        for a in (Clock.CCDR, Clock.PBCDR, Clock.PBCCR): self.owner[a] = self.clock
        for a, r in self.regdb.items():
            if 0xFFFD9400 <= a <= 0xFFFD9C88: self.owner[a] = self.intc
            elif 0xFFFF8200 <= a < 0xFFFF8500 or 0xFFFF9200 <= a < 0xFFFF9500: self.owner[a] = self.mtu
            elif 0xFF460000 <= a < 0xFF460600: self.owner[a] = self.dmac
            elif 0xFFFFA800 <= a < 0xFFFFAC00: self.owner[a] = self.fcu
            elif 0xFFFEC000 <= a < 0xFFFEC030: self.owner[a] = self.cmt
            elif a in self.ports.by_addr: self.owner[a] = self.ports
            elif 0xFF468000 <= a < 0xFF468020: self.owner[a] = self.wdt
            elif 0xFFFE7800 <= a < 0xFFFE7900: self.owner[a] = self.adcs[0]
            elif 0xFFFE8000 <= a < 0xFFFE8100: self.owner[a] = self.adcs[1]
            elif 0xFF620000 <= a < 0xFF620400: self.owner[a] = self.sbi[(a - 0xFF620000) // 0x100]
            elif 0xFF600000 <= a < 0xFF603000: self.owner[a] = self.can[(a - 0xFF600000) // 0x800]
        # register containing each byte address
        self.byte_reg = {}
        for a, r in self.regdb.items():
            for k in range(r[2]): self.byte_reg.setdefault(a + k, a)
        cpu.set_periph(self)
        cpu.irq_stop(1)
        # M4 fast-read cache (C side): polled registers whose value the C core may serve without a Python callback
        self.fast_enabled = FAST_READS
        self.fast_regs = {}
        for a in self.regdb:
            d = self.owner.get(a)
            if d is self.mtu and self.mtu.map.get(a, (0, ""))[1] == "cnt": self.fast_regs[a] = d
            elif d in self.adcs and a - d.base == 2: self.fast_regs[a] = d
            elif d is self.ports and self.ports.by_addr.get(a) == ("G", "r"): self.fast_regs[a] = d
        self._fast_ck = None

    # ---- time
    def now(self): return self.clock.now()
    def advance_all(self):
        t = self.now()
        for d in self.devices: d.advance(t)
    def next_event(self):
        ts = [t for t in (d.next_event() for d in self.devices) if t is not None]
        return min(ts) if ts else None
    def reschedule(self):
        """A write may start/stop an event source: re-arm the core's cycle limit at the next event."""
        nxt = self.next_event()
        if self.max_sys is not None: nxt = self.max_sys if nxt is None else min(nxt, self.max_sys)
        if nxt is None: self.cpu.cycle_limit(0)
        else: self.cpu.cycle_limit(max(self.clock.sys_to_cycles(nxt), self.cpu.s.cycles + 1))
    def sync(self):
        self.advance_all(); self.intc.update()
    def on_irq_accepted(self, vec):
        self.intc.on_accept(vec); self.intc.update()
    def note(self, s): self.notes.append((self.cpu.s.steps, self.cpu.s.pc, s))

    def rname(self, a):
        r = self.regdb.get(a)
        if r: return r[0]
        return self.names.get(a, "?")

    # ---- register access with multi-register / partial splitting
    def _dev(self, a): return self.owner.get(a, self.latch)
    def _reg_read(self, a):
        r = self.regdb[a]; return self._dev(a).read(a, r[2]) & ((1 << (8 * r[2])) - 1)
    def _access(self, a, n, w, v):
        """Split an access into whole registers (Table 'Access Size' allows multi-register 16/32-bit access)."""
        if a in self.regdb and self.regdb[a][2] == n:
            if w: self._dev(a).write(a, n, v); return 0
            return self._dev(a).read(a, n)
        for d in self.range_devs:
            if d.claims(a, n):
                if w: d.write(a, n, v); return 0
                return d.read(a, n)
        # gather bytes
        out = 0; k = 0
        segs = []
        while k < n:
            b = a + k
            ra = self.byte_reg.get(b)
            if ra is None: return None
            rw = self.regdb[ra][2]
            lo = b - ra; take = min(rw - lo, n - k)
            segs.append((ra, rw, lo, take)); k += take
        if not w:
            for ra, rw, lo, take in segs:
                full = self._reg_read(ra)
                part = (full >> (8 * (rw - lo - take))) & ((1 << (8 * take)) - 1)
                out = (out << (8 * take)) | part
            return out
        sh = 8 * n
        for ra, rw, lo, take in segs:
            sh -= 8 * take
            part = (v >> sh) & ((1 << (8 * take)) - 1)
            if take == rw: self._dev(ra).write(ra, rw, part)
            else:
                full = self._reg_read(ra)
                pos = 8 * (rw - lo - take); mask = ((1 << (8 * take)) - 1) << pos
                self._dev(ra).write(ra, rw, (full & ~mask) | (part << pos))
        return 0

    def __call__(self, a, n, w, v):
        cpu = self.cpu; pc = cpu.s.pc
        if a < 0xFF000000:
            if not self.fcu.claims_mem(a): return None
            try:
                if w: self.fcu.mem_write(a, n, v); self.intc.update(); self.reschedule(); return 0
                return self.fcu.mem_read(a, n)
            except StrictStop as e:
                self.stop_reason = f"STRICT: {e} (pc={pc:#x})"; cpu.s.status = 10; return 0
        if 0xFFF80000 <= a < 0xFFF90000: return None
        try:
            r = self._access(a, n, w, v)
        except StrictStop as e:
            self.stop_reason = f"STRICT: {e} (pc={pc:#x} {'W' if w else 'R'}{n} {a:#x} {self.rname(a)})"
            cpu.s.status = 10; return 0
        if r is None and w and a in WRITE_SINKS:
            self.count[(a, 'W')] += 1
            if a not in self.first: self.first[a] = (cpu.s.steps, pc, 'W', n, v)
            return 0
        if r is None:
            self.unmodeled[(a, 'W' if w else 'R')] += 1
            self.stop_reason = f"unmapped peripheral address {a:#x} [{self.names.get(a, '?')}] (not in manual register tables)"
            return None
        key = (a, 'W' if w else 'R'); self.count[key] += 1
        if a not in self.first: self.first[a] = (cpu.s.steps, pc, 'W' if w else 'R', n, v if w else r)
        self.log.append((cpu.s.steps, pc, 'W' if w else 'R', a, n, v if w else r))
        if w:
            self.intc.update()
            self.reschedule()
            return 0
        p = self._poll
        if p[0] == a and p[1] == pc and p[2] == r:
            self._poll = (a, pc, r, p[3] + 1, p[4])
            if p[3] + 1 > self.POLL_LIMIT and self.stall is None and self.now() - p[4] > self.STALL_SYS:
                self.stall = (a, pc, r)
                self.stop_reason = (f"STALL: pc={pc:#x} polls {a:#x} [{self.rname(a)}] = {r:#x} unchanged for "
                                    f"{p[3] + 1} reads / {(self.now() - p[4]) / F_SYS * 1e3:.1f} ms")
                cpu.s.status = 10
        else:
            self._poll = (a, pc, r, 1, self.now())
        if self.fast_enabled and a in self.fast_regs:
            try:
                self._fast_publish(a, n, r)
            except StrictStop:
                pass
        return r

    def _fast_publish(self, a, n, r):
        spec = self.fast_regs[a].fast_spec(a, n, r)
        if spec is None: return
        ck = self.clock; key = (ck.base_sys, ck.base_cyc, ck.cpu_div)
        if key != self._fast_ck: self.cpu.fast_clock(*key); self._fast_ck = key
        if spec[0] == "const": self.cpu.fast_const(a, n, spec[1], spec[2])
        else: self.cpu.fast_linear(a, n, *spec[1:])


# ================================================================================================ SPEED: C peripherals
# CMachine runs the INTC, MTU, DMAC, CMT, ports, plain latches, SBI (with the placeholder master), ADC (with the replay
# sensor model) and CAN models plus the Boot.run event loop in periph_core.c, a statement-by-statement transliteration of
# the Python classes above (which stay the behaviour reference: periph.C_PERIPH = False). Python keeps Clock, FCU/EEPROM,
# WDT, the access splitter for accesses touching those, logging/notes and the host hooks (SBI0 frame end, non-C ADC
# value functions, non-constant dynamic pins), which periph_core.c calls back.
# Diagnostics that change: Machine.log/count/first and the poll-stall detector see only Python-handled accesses (the
# stall detector's run of identical reads is broken by any C-handled read in between); fast-read cache unused.
import ctypes as _C
import sh2a as _sh2a

_L = _sh2a._l
_vp, _i64, _u32, _u64, _int, _dbl = _C.c_void_p, _C.c_int64, _C.c_uint32, _C.c_uint64, _C.c_int, _C.c_double
_P = _C.POINTER
PYCB = _C.CFUNCTYPE(_i64, _int, _int, _int, _i64)
for _fn, _args, _res in [
        ("pm_new", [_vp], _vp), ("pm_reg_add", [_vp, _u32, _int, _u32, _int], _int), ("pm_byte_add", [_vp, _u32, _u32], None),
        ("pm_mtu_map", [_vp, _u32, _int, _int], None), ("pm_mtu_ch", [_vp, _int, _int], None),
        ("pm_mtu_vec", [_vp, _int, _int, _int], None), ("pm_level_type", [_vp, _int], None),
        ("pm_adc_live", [_vp, _int, _int, _int], None), ("pm_adc_vmode", [_vp, _int, _int], None),
        ("pm_set_clock", [_vp, _i64, _i64, _u32, _u32], None), ("pm_set_consts", [_vp, _i64, _i64], None),
        ("pm_set_pycb", [_vp, PYCB], None), ("pm_port_def", [_vp, _u32, _u32, _u32, _int], None),
        ("pm_pin", [_vp, _int, _int, _int, _i64], None), ("pm_pin_input", [_vp, _int, _int, _i64], None),
        ("pm_set_wdt", [_vp, _int, _i64], None), ("pm_set_max", [_vp, _int, _i64], None),
        ("pm_sci_reply", [_vp, _int, _P(_C.c_uint8), _int], _int),
        ("pm_master_setup", [_vp, _int, _i64, _i64, _i64, _i64, _i64], None),
        ("pm_master_data", [_vp, _int, _P(_u32), _int, _int], None), ("pm_master_wait", [_vp, _int, _int, _u32, _int], None), ("pm_port_latch", [_vp, _u32, _int], _u32), ("pm_motor_enaddr", [_vp, _u32], None), ("pm_tjb_adcsync", [_vp, _int], None), ("pm_master_get", [_vp, _int, _P(_i64)], _int),
        ("pm_sens_setup", [_vp, _P(_dbl), _P(_dbl), _int, _P(_dbl), _P(_dbl), _int], None),
        ("pm_sens_params", [_vp, _dbl, _dbl, _dbl, _dbl, _int, _dbl, _dbl, _dbl, _dbl, _int, _int], None),
        ("pm_sens_nres", [_vp], _u64), ("pm_sens_set_nres", [_vp, _u64], None),
        ("pm_err", [_vp, _C.c_char_p, _int, _P(_u32)], _int), ("pm_clear_err", [_vp], None), ("pm_strict", [_vp, _C.c_char_p], None),
        ("pm_sync", [_vp], None), ("pm_advance_all_ext", [_vp], None), ("pm_resched", [_vp], None), ("pm_next", [_vp], _i64),
        ("pm_intc_update", [_vp], None), ("pm_on_accept", [_vp, _int], None), ("pm_accepted", [_vp, _P(_int), _P(_u64)], _int),
        ("pm_reg_read", [_vp, _u32, _int], _u32), ("pm_reg_write", [_vp, _u32, _int, _u32], None),
        ("pm_mtu_invalidate", [_vp], None), ("pm_tioc0a", [_vp], _int), ("pm_pg01", [_vp, _int], _int),
        ("pm_can_inject", [_vp, _int, _int, _P(_i64), _P(_u32), _P(_C.c_uint8), _P(_C.c_uint8), _P(_C.c_uint8), _P(_C.c_uint8)], None),
        ("pm_can_rlog", [_vp, _int, _int, _int, _P(_u32), _P(_C.c_uint8), _P(_C.c_uint8)], _int),
        ("pm_can_tx", [_vp, _int, _int, _int, _P(_i64), _P(_int), _P(_C.c_uint8)], _int),
        ("pm_can_counts", [_vp, _int, _P(_int)], _int),
        ("pm_notes", [_vp, _P(_u64), _P(_u32), _P(_int), _P(_u32)], _int), ("pm_stat", [_vp, _int, _int], _u64),
        ("pm_run", [_vp, _u64], _u32),
        ("pm_motor_params", [_vp, _int, _dbl, _dbl, _dbl, _dbl, _dbl, _i64, _u32], None),
        ("pm_motor_push", [_vp, _i64, _dbl, _dbl, _dbl, _dbl], None), ("pm_motor_get", [_vp, _P(_dbl)], None),
        ("pm_supply_params", [_vp, _int, _dbl, _dbl, _dbl, _dbl, _dbl, _dbl], None), ("pm_supply_v", [_vp], _dbl)]:
    _f = getattr(_L, _fn); _f.argtypes = _args; _f.restype = _res
PM_ST_STRICT, PM_ST_WDT = 100, 101
OW = {"latch": 0, "py": 1, "intc": 2, "mtu": 3, "dmac": 4, "cmt": 5, "ports": 6, "adc0": 7, "adc1": 8, "sbi0": 9, "can0": 13}
TRG_NAMES = {1: "TRG4AN", 2: "TRG4BN", 3: "TRGA6N"}


class _CDev(Device):
    """Proxy for a model that lives in periph_core.c (register accesses arriving from the Python splitter)."""
    def read(self, a, n): return self.m._c_call(_L.pm_reg_read, self.m._p, a, n)
    def write(self, a, n, v): self.m._c_call(_L.pm_reg_write, self.m._p, a, n, v)
    def claims(self, a, n): return False


class _CLatch(_CDev):
    name = "latch"
    def read(self, a, n):
        if a in self.m.regdb: return self.m._c_call(_L.pm_reg_read, self.m._p, a, n)
        return 0


class _CINTC(_CDev):
    name = "intc"
    LEVEL_TYPE = INTC.LEVEL_TYPE
    @property
    def accepted(self):
        vecs = (_int * 512)(); cnts = (_u64 * 512)(); n = _L.pm_accepted(self.m._p, vecs, cnts)
        return collections.Counter({vecs[k]: cnts[k] for k in range(n)})
    def update(self): _L.pm_intc_update(self.m._p)
    def on_accept(self, vec): _L.pm_on_accept(self.m._p, vec)


class _CMTU(_CDev):
    name = "mtu"
    def tioc0a(self): return self.m._c_call(_L.pm_tioc0a, self.m._p)
    def invalidate(self): _L.pm_mtu_invalidate(self.m._p)
    @property
    def events(self):
        return collections.Counter({nm: _L.pm_stat(self.m._p, 0, k) for k, nm in TRG_NAMES.items() if _L.pm_stat(self.m._p, 0, k)})


class _CDMAC(_CDev):
    name = "dmac"
    @property
    def completions(self):
        return collections.Counter({i: _L.pm_stat(self.m._p, 1, i) for i in range(8) if _L.pm_stat(self.m._p, 1, i)})
    @property
    def requests(self):
        return collections.Counter({d: _L.pm_stat(self.m._p, 2, d) for d in range(256) if _L.pm_stat(self.m._p, 2, d)})


class _CCMT(_CDev):
    name = "cmt"
    @property
    def fired(self):
        return collections.Counter({i: _L.pm_stat(self.m._p, 3, i) for i in range(6) if _L.pm_stat(self.m._p, 3, i)})


class _PinDict(dict):
    """Ports.dynamic: (port, bit) -> callable. Registered into periph_core.c: const_pin() levels and the SBI0 master's
    frame line are served in C, anything else is called back."""
    def __init__(self, m): super().__init__(); self.m = m
    def __setitem__(self, key, fn):
        super().__setitem__(key, fn)
        k, bit = key; idx = self.m._port_idx[k]
        if getattr(fn, "_const", None) is not None: _L.pm_pin(self.m._p, idx, bit, 1, int(fn._const))
        elif getattr(fn, "__func__", None) is _CSBI._pg01 and fn.__self__.i == 0: _L.pm_pin(self.m._p, idx, bit, 3, 0)
        else: _L.pm_pin(self.m._p, idx, bit, 2, 0)


class _CPorts(_CDev):
    name = "ports"
    def __init__(self, m):
        super().__init__(m); self.dynamic = _PinDict(m)
        self.by_addr = {}
        for k, (a, mask) in PORTS.items(): self.by_addr[a] = (k, "r"); self.by_addr[a + 0x20] = (k, "dr")
    @property
    def unknown(self): return collections.Counter({"total": _L.pm_stat(self.m._p, 7, 0)})


class _CSBI(_CDev):
    name = "sbi"
    master = None
    def __init__(self, m, i):
        super().__init__(m); self.i = i; self.base = 0xFF620000 + 0x100 * i
        self.pg01 = self._pg01   # SBI0 frame line (PG01); _PinDict recognises it and serves the pin in C
    def _pg01(self): return self.m._c_call(_L.pm_pg01, self.m._p, self.i)


class _CADC(_CDev):
    name = "adc"
    def __init__(self, m, unit):
        super().__init__(m); self.unit = unit; self.base = 0xFFFE7800 if unit == 0 else 0xFFFE8000; self._fn = None
    @property
    def value_fn(self): return self._fn
    @value_fn.setter
    def value_fn(self, fn):
        self._fn = fn
        sens = getattr(fn, "__self__", None)
        if fn is None: mode = 0
        elif sens is not None and hasattr(sens, "c_export") and getattr(fn, "__name__", "") in ("ad0", "ad1") \
                and fn.__name__ == ("ad0", "ad1")[self.unit]:
            self.m._attach_sensors(sens); mode = 1
        else: mode = 2
        _L.pm_adc_vmode(self.m._p, self.unit, mode)
    @property
    def scans(self): return _L.pm_stat(self.m._p, 4, self.unit)
    @property
    def unknown(self):
        return collections.Counter({c: _L.pm_stat(self.m._p, 5 + self.unit, c) for c in range(48) if _L.pm_stat(self.m._p, 5 + self.unit, c)})


class _CCAN(_CDev):
    name = "can"
    def __init__(self, m, i):
        super().__init__(m); self.i = i; self.base = 0xFF600000 + 0x800 * i
        self.tx_log = []; self.on_tx = None; self._tx_pos = 0; self._rl_pos = 0
        self._ctr = {k: collections.Counter() for k in ("log", "stored", "lost", "dropped", "unmatched")}
    def inject_rx(self, frames):
        fr = list(frames); n = len(fr)
        t = (_i64 * max(1, n))(*[f[0] for f in fr]); ident = (_u32 * max(1, n))(*[f[1] for f in fr])
        ext = (_C.c_uint8 * max(1, n))(*[1 if f[2] else 0 for f in fr]); rtr = (_C.c_uint8 * max(1, n))(*[1 if f[3] else 0 for f in fr])
        dlc = (_C.c_uint8 * max(1, n))(*[min(len(f[4]), 8) for f in fr])
        data = (_C.c_uint8 * (8 * max(1, n)))(*b"".join(bytes(f[4][:8]).ljust(8, b"\0") for f in fr))
        _L.pm_can_inject(self.m._p, self.i, n, t, ident, ext, rtr, dlc, data)
    def _drain_tx(self):
        cnt = (_int * 3)(); _L.pm_can_counts(self.m._p, self.i, cnt); n = cnt[1] - self._tx_pos
        if n <= 0: return
        t = (_i64 * n)(); j = (_int * n)(); mb = (_C.c_uint8 * (16 * n))()
        _L.pm_can_tx(self.m._p, self.i, self._tx_pos, n, t, j, mb); self._tx_pos += n
        raw = bytes(mb)
        for k in range(n):
            b = raw[16 * k:16 * k + 16]
            self.tx_log.append((t[k], j[k], b.hex()))
            if self.on_tx: self.on_tx(t[k], j[k], b)
    def _drain_rx(self):
        cnt = (_int * 3)(); _L.pm_can_counts(self.m._p, self.i, cnt); n = cnt[0] - self._rl_pos
        if n <= 0: return
        ident = (_u32 * n)(); ext = (_C.c_uint8 * n)(); oc = (_C.c_uint8 * n)()
        _L.pm_can_rlog(self.m._p, self.i, self._rl_pos, n, ident, ext, oc); self._rl_pos += n
        c = self._ctr
        for k in range(n):
            key = (ident[k], bool(ext[k])); o = oc[k]
            c["log"][key] += 1
            if o == 1: c["dropped"][key] += 1
            elif o == 2: c["unmatched"][key] += 1
            elif o == 3: c["stored"][key] += 1
            elif o == 4: c["lost"][key] += 1
            elif o == 5: c["lost"][key] += 1; c["stored"][key] += 1
    def _counter(self, k): self._drain_rx(); return self._ctr[k]
    rx_log = property(lambda self: self._counter("log"))
    rx_stored = property(lambda self: self._counter("stored"))
    rx_lost = property(lambda self: self._counter("lost"))
    rx_dropped = property(lambda self: self._counter("dropped"))
    rx_unmatched = property(lambda self: self._counter("unmatched"))


class _CMotor:
    """CURRENT: handle on the C motor model (periph_core.c motor_*), same API as Motor for the host."""
    def __init__(self, m):
        self.m = m; self.sens = None; self.ke = 0.0; self.phase = 0.0
        _L.pm_motor_params(m._p, int(MOTOR_ON), MOTOR_R, MOTOR_L, MOTOR_LAMBDA, MOTOR_G, MOTOR_THETA_OFF, MOTOR_DT_MAX, MOTOR_BRIDGE_MASK)
    @property
    def on(self): return MOTOR_ON
    def set_push(self, t0, th0, w, ke, phase): _L.pm_motor_push(self.m._p, int(t0), float(th0), float(w), float(ke), float(phase))
    def _get(self):
        o = (_dbl * 4)(); _L.pm_motor_get(self.m._p, o); return o
    def get_dq(self): o = self._get(); return o[0], o[1]
    @property
    def n_int(self): return int(self._get()[2])


class _CSupply:
    def __init__(self, m): self.m = m; self._on = False
    @property
    def on(self): return self._on
    @on.setter
    def on(self, v):
        self._on = bool(v)
        _L.pm_supply_params(self.m._p, int(self._on), SUPPLY_T_RAMP, SUPPLY_V_MAIN, SUPPLY_PRE, *SUPPLY_TAU)
    @property
    def v(self): return _L.pm_supply_v(self.m._p)


class CMachine(Machine):
    c_periph = True
    def __init__(self, cpu, names=None, log_cap=200000, spi_master=False, *, sbi0_frame=None, sbi0_ready_bit=1):
        self.cpu = cpu; self._p = cpu._p
        self.regdb = load_regdb()
        self.names = names or {}
        self.notes = []
        self.log = collections.deque(maxlen=log_cap); self.log_cap = log_cap
        self.count = collections.Counter()
        self.first = {}
        self.unmodeled = collections.Counter()
        self.stall = None; self._poll = (None, None, None, 0, 0); self._c_reads_seen = 0
        self._stop_reason = None
        _L.pm_new(self._p)
        self._max_sys = None
        self.latch = _CLatch(self)
        self.clock = Clock(self)
        self.intc = _CINTC(self)
        self.mtu = _CMTU(self)
        self.dmac = _CDMAC(self)
        self.fcu = FCU(self)
        self.cmt = _CCMT(self)
        self._port_idx = {}
        self.ports = _CPorts(self)
        self.sbi = [_CSBI(self, i) for i in range(4)]
        self.wdt = WDT(self)
        self.adcs = [_CADC(self, 0), _CADC(self, 1)]
        self.motor = _CMotor(self); self.supply = _CSupply(self)
        self.can = [_CCAN(self, i) for i in range(6)]
        self.devices = [self.clock, self.intc, self.mtu, self.dmac, self.fcu, self.cmt, self.wdt] + self.sbi + self.adcs + self.can
        self.range_devs = []
        # ---- ownership exactly as Machine.__init__
        self.owner = {}
        for a in (Clock.CCDR, Clock.PBCDR, Clock.PBCCR): self.owner[a] = self.clock
        for a, r in self.regdb.items():
            if 0xFFFD9400 <= a <= 0xFFFD9C88: self.owner[a] = self.intc
            elif 0xFFFF8200 <= a < 0xFFFF8500 or 0xFFFF9200 <= a < 0xFFFF9500: self.owner[a] = self.mtu
            elif 0xFF460000 <= a < 0xFF460600: self.owner[a] = self.dmac
            elif 0xFFFFA800 <= a < 0xFFFFAC00: self.owner[a] = self.fcu
            elif 0xFFFEC000 <= a < 0xFFFEC030: self.owner[a] = self.cmt
            elif a in self.ports.by_addr: self.owner[a] = self.ports
            elif 0xFF468000 <= a < 0xFF468020: self.owner[a] = self.wdt
            elif 0xFFFE7800 <= a < 0xFFFE7900: self.owner[a] = self.adcs[0]
            elif 0xFFFE8000 <= a < 0xFFFE8100: self.owner[a] = self.adcs[1]
            elif 0xFF620000 <= a < 0xFF620400: self.owner[a] = self.sbi[(a - 0xFF620000) // 0x100]
            elif 0xFF600000 <= a < 0xFF603000: self.owner[a] = self.can[(a - 0xFF600000) // 0x800]
        self.byte_reg = {}
        for a, r in self.regdb.items():
            for k in range(r[2]): self.byte_reg.setdefault(a + k, a)
        code = {id(self.latch): OW["latch"], id(self.clock): OW["py"], id(self.fcu): OW["py"], id(self.wdt): OW["py"],
                id(self.intc): OW["intc"], id(self.mtu): OW["mtu"], id(self.dmac): OW["dmac"], id(self.cmt): OW["cmt"],
                id(self.ports): OW["ports"], id(self.adcs[0]): OW["adc0"], id(self.adcs[1]): OW["adc1"]}
        for i in range(4): code[id(self.sbi[i])] = OW["sbi0"] + i
        for i in range(6): code[id(self.can[i])] = OW["can0"] + i
        for a, r in self.regdb.items():
            _L.pm_reg_add(self._p, a, r[2], reset_value(r[1]), code[id(self.owner.get(a, self.latch))])
        for b, ra in self.byte_reg.items(): _L.pm_byte_add(self._p, b, ra)
        # ---- MTU tables from the Python model's own constructor
        import types
        ref = MTU(types.SimpleNamespace(intc=types.SimpleNamespace(level_src={})))
        fields = {"cr": 0, "md": 1, "ien": 2, "sr": 3, "cnt": 4}
        for a, (ch, f) in ref.map.items():
            _L.pm_mtu_map(self._p, a, ch, fields[f] if f in fields else 5 + "ABCDEF".index(f[2]))
        for i, c in ref.ch.items():
            _L.pm_mtu_ch(self._p, i, sum(1 << "ABCDEF".index(g) for g in c.gr))
            for bit, vec in c.vecs.items(): _L.pm_mtu_vec(self._p, i, bit, vec)
        for v in INTC.LEVEL_TYPE: _L.pm_level_type(self._p, v)
        for (unit, ch), v in ADC_LIVE.items(): _L.pm_adc_live(self._p, 0 if unit == "AD0" else 1, ch, v)
        for k, (a, mask) in PORTS.items():
            self._port_idx[k] = len(self._port_idx)
            fb = PORT_FN_BASE.get(k); _L.pm_port_def(self._p, a, mask, fb or 0, 1 if fb is not None else 0)
        for (k, bit), (lvl, why) in PIN_INPUTS.items(): _L.pm_pin_input(self._p, self._port_idx[k], bit, lvl)
        _L.pm_set_consts(self._p, int(CAN_FRAME_TIME * F_SYS), PLACEHOLDERS["DMA_BCYC_PER_UNIT"][0])
        self._push_clock()
        self._pycb = PYCB(self._pycb_fn); _L.pm_set_pycb(self._p, self._pycb)
        if spi_master:
            ms = self.sbi[0].master = _spi_master_state(sbi0_frame)
            _L.pm_master_setup(self._p, 0, ms["period"], ms["word"], ms["lead"], ms["trail"], ms["frame_start"])
            self._push_master()
            self.ports.dynamic[("G", sbi0_ready_bit)] = self.sbi[0].pg01
        self._sens = None
        cpu.set_periph(self)
        cpu.irq_stop(1)
        self.fast_enabled = False; self.fast_regs = {}; self._fast_ck = None
        self.max_sys = None
        self._push_wdt()

    def set_sci_reply(self, channel, data):
        """Replay one captured receive byte for each transmitted byte in a synchronous exchange."""
        reply = (_C.c_uint8 * len(data)).from_buffer_copy(data)
        if _L.pm_sci_reply(self._p, channel, reply, len(reply)) != 0:
            raise ValueError("SCI replay requires a channel from 0 to 3 and a reply of 1 to 64 bytes")

    # ---- C plumbing
    def _c_call(self, fn, *args):
        r = fn(*args)
        self._raise_c_err()
        return r
    def _c_err(self):
        buf = _C.create_string_buffer(256); acc = (_u32 * 3)()
        k = _L.pm_err(self._p, buf, 256, acc)
        return (k, buf.value.decode(errors="replace"), tuple(acc)) if k else None
    def _raise_c_err(self):
        e = self._c_err()
        if e: _L.pm_clear_err(self._p); raise StrictStop(e[1])
    def _push_clock(self):
        ck = self.clock; _L.pm_set_clock(self._p, ck.base_sys, ck.base_cyc, ck.ccdr, ck.pbcdr)
    def _push_wdt(self):
        t = self.wdt.next_event(); _L.pm_set_wdt(self._p, 0 if t is None else 1, 0 if t is None else t)
    @property
    def max_sys(self): return self._max_sys
    @max_sys.setter
    def max_sys(self, v):
        self._max_sys = v; _L.pm_set_max(self._p, 0 if v is None else 1, 0 if v is None else v)
    @property
    def stop_reason(self):
        if self._stop_reason: return self._stop_reason
        e = self._c_err()
        if e and e[0] == 2:
            a, n, w = e[2]
            return f"STRICT: {e[1]} (pc={self.cpu.s.pc:#x} {'W' if w else 'R'}{n} {a:#x} {self.rname(a)})"
        return None
    @stop_reason.setter
    def stop_reason(self, v): self._stop_reason = v
    def _push_master(self):
        ms = self.sbi[0].master
        if ms is None: return
        d = ms["data"]; arr = (_u32 * len(d))(*d)
        _L.pm_master_data(self._p, 0, arr, len(d), 1 if ms.get("on_frame") else 0)
    def _pull_master(self):
        ms = self.sbi[0].master
        if ms is None: return
        out = (_i64 * 80)(); n = _L.pm_master_get(self._p, 0, out)
        ms["phase"] = ("idle", "active", "tail")[out[0]]; ms["k"] = out[1]; ms["frames"] = out[2]; ms["words"] = out[3]
        ms["frame_start"] = out[4]; ms["last"] = out[5]; ms["underruns"] = out[6]; ms["ignored"] = out[7]; ms["frame_rx"] = out[8]
        ms["data"][:] = [out[9 + k] for k in range(n)]
    def _attach_sensors(self, sens):
        if self._sens is sens: return
        self._sens = sens
        a = (_dbl * len(sens.angle.ts))(*sens.angle.ts), (_dbl * len(sens.angle.vs))(*sens.angle.vs)
        t = (_dbl * len(sens.torque.ts))(*sens.torque.ts), (_dbl * len(sens.torque.vs))(*sens.torque.vs)
        _L.pm_sens_setup(self._p, a[0], a[1], len(sens.angle.ts), t[0], t[1], len(sens.torque.ts))
        _L.pm_sens_set_nres(self._p, getattr(sens, "n_res", 0))
        self._push_sensors()
    def _push_sensors(self):
        s = self._sens
        if s is None: return
        import sensors as _s
        tm = s.tmap
        _L.pm_sens_params(self._p, float(s.ke), float(_s.PHASE), float(_s.A_RES), float(s.F), 0 if tm is None else 1,
                          float(tm.start if tm is not None else s.start), float(tm.V0 if tm is not None else 0.0),
                          float(tm.K if tm is not None else 1.0), float(s.boot), int(bool(s.use_torque)), int(bool(s.use_resolver)))
    def _pycb_fn(self, kind, a, b, c):
        try:
            if kind == 1:                                   # SBI0 master frame end: host hooks (replay torque echo, Q/A)
                ms = self.sbi[a].master
                self._pull_master()
                if ms.get("on_frame"): ms["on_frame"](ms)
                self._push_master(); return 0
            if kind == 2:
                v = self.adcs[a]._fn(b, c)
                return -1 if v is None else int(v)
            if kind == 3:
                k = [p for p, i in self._port_idx.items() if i == a][0]
                return int(self.ports.dynamic[(k, b)]())
        except StrictStop as e:
            _L.pm_strict(self._p, str(e).encode())
        except Exception as e:                              # never let an exception die inside the ctypes callback
            import traceback; traceback.print_exc()
            _L.pm_strict(self._p, f"host callback {kind}: {e!r}".encode())
        return 0
    def _pre_run(self):
        self._push_master(); self._push_sensors(); self._push_wdt()
    def _post_run(self):
        self._pull_master()
        if self._sens is not None: self._sens.n_res = _L.pm_sens_nres(self._p)
        for cn in self.can: cn._drain_tx()
        steps = (_u64 * 256)(); pc = (_u32 * 256)(); kind = (_int * 256)(); abc = (_u32 * 768)()
        n = _L.pm_notes(self._p, steps, pc, kind, abc)
        for k in range(n):
            a, b, c = abc[3 * k], abc[3 * k + 1], abc[3 * k + 2]
            if kind[k] == 1: s = f"MTCSYSTR={a:#04x}: synchronous start -> MT01234STR={b:#04x} MT67STR={c:#04x}"
            else: s = f"CAN{a} CTLR={b:#06x} -> mode {('operation', 'reset', 'halt')[c // 2]}{' (sleep)' if c & 1 else ''}"
            self.notes.append((steps[k], pc[k], s))
    def pm_run(self, end_steps):
        self._pre_run()
        try: return _L.pm_run(self._p, max(0, end_steps))
        finally: self._post_run()

    # ---- time (Machine API)
    def advance_all(self):
        t = self.now()
        self._c_call(_L.pm_advance_all_ext, self._p)
        self.fcu.advance(t); self.wdt.advance(t)
    def next_event(self):
        self._push_wdt(); t = self._c_call(_L.pm_next, self._p)
        return None if t < 0 else t
    def reschedule(self):
        self._push_wdt(); self._c_call(_L.pm_resched, self._p)
    def sync(self):
        self._push_wdt(); self._c_call(_L.pm_sync, self._p); self.wdt.advance(self.now())
    def on_irq_accepted(self, vec):
        _L.pm_on_accept(self._p, vec); _L.pm_intc_update(self._p)
    def __call__(self, a, n, w, v):
        cr = _L.pm_stat(self._p, 8, 0)
        if cr != self._c_reads_seen: self._c_reads_seen = cr; self._poll = (None, None, None, 0, 0)
        return Machine.__call__(self, a, n, w, v)
