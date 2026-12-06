import os, sys
E_DIR = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, E_DIR)
sys.path.insert(0, os.path.join(os.path.dirname(E_DIR), "sh2a_emu"))
import mz_canfifo, periph, paths, boot as bootmod
ICEN_SEEN = []
_st = periph.ADC.start
def _start(self, trig):
    if self.unit == 1 and any(self.regs.get(o, 0) for o in (0x04, 0x06, 0x08)):
        regs = tuple(self.regs.get(o, 0) for o in (0x04, 0x06, 0x08))
        if not ICEN_SEEN or ICEN_SEEN[-1] != regs: ICEN_SEEN.append(regs)
        saved = {o: self.regs.pop(o) for o in (0x04, 0x06, 0x08) if o in self.regs}
        try: return _st(self, trig)
        finally: self.regs.update(saved)
    return _st(self, trig)
periph.ADC.start = _start

class SCI1(periph.Device):
    """Minimal SCI1 (H'FFFF6100) partner: TB write -> byte 'shifted' at once, TEND/TDRE=1, reply -> RB, RDRF=1."""
    name = "sci1"
    def __init__(self, m):
        super().__init__(m); self.r = {0: 0, 1: 0xFF, 2: 0, 3: 0xFF, 4: 0x84, 5: 0, 8: 0}; self.tx = []; self.reply = lambda k, b: 0
        self._rd = 0
    def read(self, a, n):
        o = a - 0xFFFF6100
        if o == 4: self._rd = self.r[4]; return self.r[4]
        if o == 5: self.r[4] &= ~0x40; return self.r[5]
        return self.r.get(o, 0)
    def write(self, a, n, v):
        o = a - 0xFFFF6100
        if o == 4:
            self.r[4] = (self.r[4] & ~(self._rd & ~v & 0xF8)) | 0x00; return
        if o == 3:
            self.tx.append((self.m.now(), v & 0xFF)); self.r[3] = v & 0xFF
            if self.r[2] & 0x10:
                self.r[5] = self.reply(len(self.tx) - 1, v & 0xFF) & 0xFF
                if self.r[4] & 0x40: self.r[4] |= 0x20
                self.r[4] |= 0x40
            self.r[4] |= 0x84; return
        self.r[o] = v & 0xFF
    def advance(self, t): pass
    def next_event(self): return None
b = bootmod.Boot(paths.env_path("SH2A_IMAGE", "the Mazda EPS flash image (app G0H7W21A, 0x60000 bytes)"), spi_master=True); m = b.m
m.ports.dynamic.pop(("G", 1), None); m.ports.dynamic[("G", 2)] = m.sbi[0].pg01; F = periph.F_SYS
sci = SCI1(m)
for _a in range(0xFFFF6100, 0xFFFF6109): m.owner[_a] = sci  # Mazda frame line = PG2
b.run(10**15, int(float(sys.argv[1]) * F))
print("AD1ICEN seen", [tuple(hex(x) for x in r) for r in ICEN_SEEN]); print("pc %#x t=%.3fs reason %s" % (b.cpu.s.pc, m.now() / F, getattr(b, "reason", None)))
def m32(c, o):
    if not all((o + k) in c.mem for k in range(4)): return None
    return int.from_bytes(bytes(c.mem[o + k] for k in range(4)), "big")
for c in m.can:
    print(f"CAN{c.i}: mode={c.mode} ctlr={c.ctlr:#06x}")
    if c.mode != "operation": continue
    for j in range(64):
        ctl = c.mctl[j]; v = m32(c, 16 * j)
        if ctl & 0xC0 and v is not None: print(f"   MB{j:2d} {'RX' if (ctl&0xC0)==0x40 else 'TX'} {'ext' if v>>31 else 'std'} id={(v>>18)&0x7FF:#05x}")
ms=m.sbi[0].master; print("master frames", ms["frames"], "words", ms["words"], "underruns", ms["underruns"], "ignored", ms["ignored"])
for c in m.dmac.ch:
    if c.den or c.cnt: print(" DMA%d cr0=%#x md=%#x cnt=%d sa=%#x da=%#x done=%d" % (c.i, c.cr0, c.md, c.cnt, c.sa, c.da, m.dmac.completions[c.i]))
print("wdt", vars(m.wdt).get("cr0"))
print("SCI1 MD=%#x BR=%#x CR=%#x EMD=%#x tx bytes %d" % (sci.r[0], sci.r[1], sci.r[2], sci.r[8], len(sci.tx)))
print(" first tx:", " ".join("%02x" % b for _, b in sci.tx[:80]))
