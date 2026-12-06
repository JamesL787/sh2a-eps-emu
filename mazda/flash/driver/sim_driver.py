#!/usr/bin/env python3
"""
Pre-emulator test bench for flashdrv.bin. NOT the project emulator: a small SH-2 interpreter for exactly the
instruction subset sh2asm emits, plus a strict model of the SH72A0 ROM FCU written from the hardware manual
(R01UH0164EJ0100 section 24), CMT1, RCCR and the boot's calling convention (0x3BF0..0x3CFA).
Anything the model does not expect raises Strict (test failure): ROM reads while FENTRYR != 0, FCU command
cycles outside the target block, writes to memory other than the allowed set, reads of stale ROM-cache lines,
unknown opcodes, register/stack/SR corruption seen by the caller.

Run: SH2A_IMAGE=... python3 sim_driver.py   (exit 0 = all scenarios pass; skips without SH2A_IMAGE)
"""
import os, struct, sys, random
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build as B

sys.path.insert(0, os.path.dirname(HERE))
import inputs
IMG = None                      # your image (SH2A_IMAGE): flash contents and the boot's RAM-copied routines
BASE = 0xFFF80000
PARAM = 0xFFF80D94
CALLBACK = 0xFFF80DF0
STACK_TOP = 0xFFF8C000
RET_MAGIC = 0xFFF8FFF0          # fake return address for the boot's jsr


class Strict(Exception):
    pass


def s8(v): return v - 0x100 if v & 0x80 else v
def s12(v): return v - 0x1000 if v & 0x800 else v
def sx(v, bits): return (v ^ (1 << (bits - 1))) - (1 << (bits - 1))
U = 0xFFFFFFFF


class FCU:
    """ROM side of the FCU (manual 24.3, 24.6, Table 24.13/24.14/24.15), times in CMT1 counts."""
    def __init__(self, m, lock_blocks=(), hang=None, prog_fail=False):
        self.m = m
        self.fentryr = 0; self.fstatr0 = 0x80; self.fstatr1 = 0; self.fastat = 0; self.pban = 0
        self.notified = None; self.fpestat = 0; self.busy_until = None; self.on_done = None
        self.seq = []; self.lock_blocks = set(lock_blocks); self.hang = hang; self.prog_fail = prog_fail
        self.reset_held_from = None; self.cmd_log = []; self.resets = 0; self.rommat = 0
    def block_of(self, a):
        return (a & ~0x1FFF) if a < 0x10000 else (a & ~0xFFFF)
    def lock(self, bit):
        self.fstatr0 |= bit
    def tick(self):
        if self.busy_until is not None and self.m.cmt_now() >= self.busy_until:
            self.busy_until = None; self.fstatr0 |= 0x80
            if self.on_done: self.on_done(); self.on_done = None
    def reg_read(self, a, n):
        self.tick()
        if a == 0xFFFFA900: return (self.fstatr0 << 8 | self.fstatr1) if n == 2 else self.fstatr0
        if a == 0xFFFFA901 and n == 1: return self.fstatr1
        if a == 0xFFFFA902 and n == 2: return self.fentryr
        if a == 0xFFFFA810 and n == 1: return self.fastat | (0x10 if self.fstatr0 & 0x70 else 0)
        if a == 0xFFFFA91C and n == 2: return self.fpestat
        if a == 0xFFFFA820 and n == 2: return self.rommat
        raise Strict(f'FCU register read {a:#x}/{n} not expected')
    def reg_write(self, a, n, v):
        self.tick()
        if a == 0xFFFFA902:
            if n != 2: self.fentryr = 0; raise Strict('FENTRYR byte write')
            if v >> 8 != 0xAA: raise Strict(f'FENTRYR key {v:#x}')
            if not self.fstatr0 & 0x80: return          # write disabled while busy
            new = v & 0x81
            if new and self.fentryr: new = 0
            if new not in (0, 1): raise Strict(f'FENTRYR {new:#x} (driver must only use ROM P/E)')
            self.fentryr = new; return
        if a == 0xFFFFA906:
            if n != 2 or v >> 8 != 0xCC: raise Strict(f'FRESETR {v:#x}')
            if v & 1:
                self.reset_held_from = self.m.cmt_now(); self.resets += 1
                self.fentryr = 0; self.fstatr0 = 0x80; self.fstatr1 = 0; self.pban = 0; self.notified = None
                self.busy_until = None; self.on_done = None; self.seq = []; self.fpestat = 0
            else:
                if self.reset_held_from is None: raise Strict('FRESET release without set')
                held = self.m.cmt_now() - self.reset_held_from
                if held < 125: raise Strict(f'FRESET held only {held} counts')
                self.reset_held_from = None
            return
        if a == 0xFFFFA810:
            if n != 1: raise Strict('FASTAT width')
            self.fastat &= v | 0x10; return
        if a == 0xFFFFA938:
            if n != 2: raise Strict('PBAN width')
            self.pban = v & 0xFF; return
        raise Strict(f'FCU register write {a:#x} = {v:#x} not expected')
    def pe_write(self, a, n, v):
        """Write to the ROM P/E area 0x8080_0000.. (command cycles)."""
        self.tick()
        ra = a - 0x80800000
        if self.fentryr != 1:
            self.fastat |= 0x80; self.lock(0x40); raise Strict(f'P/E write {a:#x} with FENTRYR={self.fentryr:#x}')
        tb = self.m.allowed_block
        if tb is None or not (tb[0] <= ra < tb[1]):
            raise Strict(f'FCU command cycle at {ra:#x} outside the target {tb}')
        self.cmd_log.append((ra, n, v))
        if self.busy_until is not None: self.lock(0x40); raise Strict('command while busy')
        s = self.seq; s.append((ra, n, v)); c0 = s[0][2] & 0xFF
        locked = bool(self.fstatr0 & 0x70)
        if locked and c0 != 0x50:
            self.lock(0x40); self.seq = []; return
        def busy(counts, done=None):
            self.fstatr0 &= ~0x80; self.busy_until = self.m.cmt_now() + counts; self.on_done = done; self.seq = []
        if c0 == 0x50:
            self.fstatr0 &= 0x80; self.fastat &= ~0x10; self.seq = []; return
        if c0 == 0xE9:
            if len(s) < 6: return
            ok = s[1][2] & 0xFF == 3 and all(x[1] == 2 and x[2] & 0xFFFF == 0x0F0F for x in s[2:5]) and s[5][2] & 0xFF == 0xD0
            ok = ok and s[0][1] == 1 and s[1][1] == 1 and s[5][1] == 1 and s[2][0] % 4 == 0
            if not ok: self.lock(0x40); self.seq = []; raise Strict(f'bad notification {s}')
            if not 8 <= self.pban <= 50: self.lock(0x40); self.seq = []; raise Strict(f'PBAN {self.pban}')
            def done(): self.notified = self.pban
            busy(60, done); return
        if self.notified is None: raise Strict('P/E command before clock notification')
        if c0 == 0x20:
            if len(s) < 2: return
            if s[1][2] & 0xFF != 0xD0: self.lock(0x40); self.seq = []; return
            blk = self.block_of(s[1][0]); size = 0x2000 if blk < 0x10000 else 0x10000
            if blk in self.lock_blocks:
                self.fpestat = 0x11; busy(10, lambda: self.lock(0x20)); return
            if self.hang == 'erase': self.fstatr0 &= ~0x80; self.busy_until = 1 << 60; self.seq = []; return
            def done():
                self.m.flash[blk:blk + size] = b'\xff' * size; self.m.stale(blk, size)
            busy(62500 if size == 0x2000 else 500000, done); return   # 50 ms / 400 ms
        if c0 == 0xE8:
            if len(s) < 2: return
            if s[1][2] & 0xFF != 0x80: self.lock(0x40); self.seq = []; return
            if len(s) < 3 + 128: return
            wa = s[2][0]
            if wa & 0xFF: raise Strict('program WA not page aligned')
            if any(x[1] != 2 for x in s[2:130]) or s[130][2] & 0xFF != 0xD0 or s[130][1] != 1:
                raise Strict('program cycle shape')
            if [x[0] for x in s[2:130]] != [wa + 2 * k for k in range(128)]:
                raise Strict('program word addresses not WA+2n')
            data = b''.join((x[2] & 0xFFFF).to_bytes(2, 'big') for x in s[2:130])
            blk = self.block_of(wa)
            if blk in self.lock_blocks:
                self.fpestat = 0x01; busy(10, lambda: self.lock(0x10)); return
            if self.hang == 'program': self.fstatr0 &= ~0x80; self.busy_until = 1 << 60; self.seq = []; return
            if self.prog_fail:
                self.fpestat = 0x02; busy(10, lambda: self.lock(0x10)); return
            def done():
                if self.m.flash[wa:wa + 256] != b'\xff' * 256: raise Strict(f'program over non-erased page {wa:#x}')
                self.m.flash[wa:wa + 256] = data; self.m.stale(wa, 256)
            busy(2500, done); return                                   # 2 ms
        self.lock(0x40); self.seq = []
        raise Strict(f'unknown FCU command {c0:#x}')


class Machine:
    def __init__(self, blob, fcu_kw=None, clock_ok=True, cmt_ok=True, callback=CALLBACK, ramcopy_ok=True):
        self.ram = bytearray(0x10000)              # 0xFFF80000..0xFFF8FFFF
        self.flash = bytearray(IMG[:0x60000])
        self.ram[0:len(blob)] = blob
        # boot RAM copy of tick_service + wdt_kick (0x49B2) and the kick pointer
        rc = IMG[0x4A58:0x4BDC] + IMG[0x22EE:0x235A]
        if not ramcopy_ok: rc = rc[:10] + b'\x00' + rc[11:]
        self.ram[0xDF0:0xDF0 + len(rc)] = rc
        struct.pack_into('>I', self.ram, 0xFF8, 0xFFF80F74)
        # parameter block as flashdrv_init fills it (0x3C0C..0x3C26)
        self.ram[0xD94:0xD94 + 4] = bytes([0, 5, 1, 0])
        struct.pack_into('>I', self.ram, 0xD94 + 0x14, callback)
        self.fcu = FCU(self, **(fcu_kw or {}))
        self.cycles = 0; self.clock_ok = clock_ok; self.cmt_ok = cmt_ok
        self.stale_ranges = []; self.cache_flushes = 0; self.callbacks = 0; self.allowed_block = None
        self.r = [0] * 16; self.sr = 0xF0; self.sr_in = 0xF1; self.pr = 0; self.t = 0; self.trace = []
    # time: 1 instruction = 1 us -> 1.25 CMT1 counts
    def cmt_now(self): return (self.cycles * 5) // 4
    def stale(self, a, n): self.stale_ranges.append((a, a + n))
    # ---- memory
    def read(self, a, n):
        a &= U
        if a % n: raise Strict(f'unaligned read {a:#x}/{n}')
        if 0xFFF80000 <= a < 0xFFF90000:
            return int.from_bytes(self.ram[a - 0xFFF80000:a - 0xFFF80000 + n], 'big')
        if a < 0x60000:
            if self.fcu.fentryr != 0: raise Strict(f'ROM read {a:#x} while FENTRYR={self.fcu.fentryr:#x} (ROMAE)')
            for lo, hi in self.stale_ranges:
                if lo <= a < hi: raise Strict(f'ROM read {a:#x} hits a line changed since the last cache flush')
            return int.from_bytes(self.flash[a:a + n], 'big')
        if 0xFFFFA800 <= a < 0xFFFFAC00: return self.fcu.reg_read(a, n)
        if a == 0xFFFC1400 and n == 4: return 1
        if a == 0xFF46E808 and n == 4: return 0x33130000 if self.clock_ok else 0x31130000
        if a == 0xFFFEC000 and n == 2: return 3
        if a == 0xFFFEC008 and n == 2: return 0x0080          # b7 reads undefined
        if a == 0xFFFEC00C and n == 2: return 0xFFFF
        if a == 0xFFFEC00A and n == 2: return (self.cmt_now() & 0xFFFF) if self.cmt_ok else 0x1234
        raise Strict(f'read of {a:#x}/{n} not expected')
    def write(self, a, n, v):
        a &= U; v &= (1 << 8 * n) - 1
        if a % n: raise Strict(f'unaligned write {a:#x}/{n}')
        if 0xFFF80000 <= a < 0xFFF90000:
            off = a - 0xFFF80000
            ok = (a == PARAM + 4 and n == 2) or (self.r[15] - 0x200 <= a < STACK_TOP)
            if not ok: raise Strict(f'RAM write {a:#x} = {v:#x} outside param error word / stack')
            self.ram[off:off + n] = v.to_bytes(n, 'big'); return
        if 0x80800000 <= a < 0x80860000: return self.fcu.pe_write(a, n, v)
        if 0xFFFFA800 <= a < 0xFFFFAC00: return self.fcu.reg_write(a, n, v)
        if a == 0xFFFC1400 and n == 4:
            if v != 9: raise Strict(f'RCCR write {v:#x}')
            self.stale_ranges = []; self.cache_flushes += 1; return
        raise Strict(f'write {a:#x} = {v:#x} not allowed')
    # ---- CPU
    def call(self, entry_off, max_steps=50_000_000):
        entry = struct.unpack_from('>I', self.ram, entry_off)[0]
        r = self.r
        for i in range(16): r[i] = 0xDEAD0000 + i
        r[4] = PARAM; r[15] = STACK_TOP - 0x40
        saved = list(r); self.sr = self.sr_in; self.pr = RET_MAGIC; sr_in = self.sr
        pc = entry; steps = 0; delay = None
        while True:
            if pc == RET_MAGIC: break
            if pc == CALLBACK:                       # boot tick_service: clobber r0-r7 + T, return
                self.callbacks += 1
                for i in range(8): r[i] = random.getrandbits(32)
                self.sr ^= 1; pc = self.pr; self.cycles += 30; continue
            if not 0xFFF80000 <= pc < 0xFFF80800: raise Strict(f'PC {pc:#x} left the driver')
            w = self.read(pc, 2); steps += 1; self.cycles += 1
            if steps > max_steps: raise Strict('step limit')
            npc = self.exec(w, pc)
            if delay is not None:
                if w != 0x0009: raise Strict('non-nop in delay slot')
                pc = delay; delay = None; continue
            if isinstance(npc, tuple): delay = npc[1]; pc = pc + 2
            else: pc = npc
        for i in range(8, 16):
            if r[i] != saved[i]: raise Strict(f'r{i} not preserved')
        if self.sr != (sr_in & 0x3F3): raise Strict(f'SR not restored: {self.sr:#x}')
        err = struct.unpack_from('>H', self.ram, PARAM + 4 - 0xFFF80000)[0]
        if (r[0] & 0xFFFF) != err: raise Strict('r0 != error word')
        return err

    def exec(self, w, pc):
        r = self.r; n = (w >> 8) & 15; m = (w >> 4) & 15; lo4 = w & 15; i8 = w & 0xFF; hi = w >> 12
        T = lambda c: setattr(self, 'sr', (self.sr & ~1) | (1 if c else 0))
        t = self.sr & 1; nxt = pc + 2
        if w == 0x0009: return nxt
        if w == 0x000B: return ('d', self.pr)
        if hi == 0 and i8 == 0x02: r[n] = self.sr; return nxt
        if hi == 1: self.write(r[n] + lo4 * 4, 4, r[m]); return nxt
        if hi == 2:
            if lo4 in (0, 1, 2): self.write(r[n], 1 << lo4, r[m]); return nxt
            if lo4 == 6: r[n] = (r[n] - 4) & U; self.write(r[n], 4, r[m]); return nxt
            if lo4 == 8: T((r[n] & r[m]) == 0); return nxt
            if lo4 == 9: r[n] &= r[m]; return nxt
            if lo4 == 0xA: r[n] ^= r[m]; return nxt
            if lo4 == 0xB: r[n] |= r[m]; return nxt
        if hi == 3:
            a, b = r[n], r[m]
            if lo4 == 0: T(a == b); return nxt
            if lo4 == 2: T(a >= b); return nxt
            if lo4 == 6: T(a > b); return nxt
            if lo4 == 3: T(sx(a, 32) >= sx(b, 32)); return nxt
            if lo4 == 7: T(sx(a, 32) > sx(b, 32)); return nxt
            if lo4 == 8: r[n] = (a - b) & U; return nxt
            if lo4 == 0xC: r[n] = (a + b) & U; return nxt
        if hi == 4:
            sh = {0x00: lambda x: (x << 1) & U, 0x01: lambda x: x >> 1, 0x08: lambda x: (x << 2) & U, 0x09: lambda x: x >> 2,
                  0x18: lambda x: (x << 8) & U, 0x19: lambda x: x >> 8, 0x28: lambda x: (x << 16) & U, 0x29: lambda x: x >> 16}
            if i8 in (0x00, 0x01): T(r[n] >> 31 if i8 == 0 else r[n] & 1)
            if i8 in sh: r[n] = sh[i8](r[n]); return nxt
            if i8 == 0x10: r[n] = (r[n] - 1) & U; T(r[n] == 0); return nxt
            if i8 == 0x22: r[n] = (r[n] - 4) & U; self.write(r[n], 4, self.pr); return nxt
            if i8 == 0x26: self.pr = self.read(r[n], 4); r[n] = (r[n] + 4) & U; return nxt
            if i8 == 0x0E: self.sr = r[n] & 0x3F3; return nxt
            if i8 == 0x0B: self.pr = pc + 4; return ('d', r[n])
        if hi == 5: r[n] = self.read(r[m] + lo4 * 4, 4); return nxt
        if hi == 6:
            if lo4 in (0, 1, 2): r[n] = sx(self.read(r[m], 1 << lo4), 8 << lo4) & U; return nxt
            if lo4 == 3: r[n] = r[m]; return nxt
            if lo4 in (4, 5, 6):
                sz = {4: 1, 5: 2, 6: 4}[lo4]; v = self.read(r[m], sz); r[m] = (r[m] + sz) & U
                r[n] = sx(v, 8 * sz) & U; return nxt
            if lo4 == 0xC: r[n] = r[m] & 0xFF; return nxt
            if lo4 == 0xD: r[n] = r[m] & 0xFFFF; return nxt
        if hi == 7: r[n] = (r[n] + s8(i8)) & U; return nxt
        if hi == 8:
            if n == 1: self.write(r[m] + lo4 * 2, 2, r[0]); return nxt
            if n == 8: T(r[0] == (s8(i8) & U)); return nxt
            if n == 9: return pc + 4 + 2 * s8(i8) if t else nxt
            if n == 0xB: return pc + 4 + 2 * s8(i8) if not t else nxt
        if hi == 0xA: return ('d', (pc + 4 + 2 * s12(w & 0xFFF)) & U)
        if hi == 0xB: self.pr = pc + 4; return ('d', (pc + 4 + 2 * s12(w & 0xFFF)) & U)
        if hi == 0xC:
            if n == 8: T((r[0] & i8) == 0); return nxt
            if n == 9: r[0] &= i8; return nxt
            if n == 0xB: r[0] |= i8; return nxt
        if hi == 0xD: r[n] = self.read((pc & ~3) + 4 + 4 * i8, 4); return nxt
        if hi == 0xE: r[n] = s8(i8) & U; return nxt
        raise Strict(f'opcode {w:#06x} at {pc:#x} not in the simulated subset')

    # ---- boot-side wrappers (mirror 0x3BF0 / 0x3CE4 / 0x3C7A / 0x3C36)
    def init(self):
        self.allowed_block = (0x10000, 0x20000)      # init probe RA = alias of 0x10000
        return self.call(0x04)
    def deinit(self):
        self.allowed_block = (0x10000, 0x20000)
        return self.call(0x08)
    def erase(self, addr, length, allowed=None):
        struct.pack_into('>II', self.ram, 0xD9C, addr, length)
        self.allowed_block = allowed if allowed else (addr, addr + length)
        return self.call(0x0C)
    def write_page(self, addr, data, length=0x100, ptr=0xFFF80900):
        self.ram[ptr - 0xFFF80000:ptr - 0xFFF80000 + len(data)] = data
        struct.pack_into('>H', self.ram, 0xD98, 0)
        struct.pack_into('>III', self.ram, 0xD9C, addr, length, ptr)
        self.allowed_block = (addr, addr + 0x100)
        return self.call(0x10)
    def fcu_clean(self):
        f = self.fcu
        return f.fentryr == 0 and f.fstatr0 == 0x80 and f.fastat == 0 and f.busy_until is None and f.notified == 10

    # RAM write guard needs the test buffer to be writable by the bench itself (bench writes go straight to self.ram).


def blob():
    b, _ = B.build()
    return b


def run():
    global IMG
    IMG = inputs.read('SH2A_IMAGE', inputs.IMAGE_WHAT, test=True)
    random.seed(1)
    bl = blob(); res = []
    def check(name, cond, detail=''):
        res.append((name, bool(cond), detail)); print(('PASS ' if cond else 'FAIL ') + name + (f'  {detail}' if detail else ''))

    # 1. init / normal erase + program + verify
    m = Machine(bl)
    e = m.init(); check('init ok', e == 0 and m.fcu_clean(), f'err={e:#x} pban={m.fcu.notified}')
    check('init issued only the notification', [c[2] & 0xFF for c in m.fcu.cmd_log] == [0xE9, 3, 0x0F, 0x0F, 0x0F, 0xD0])
    m.fcu.cmd_log = []
    e = m.erase(0x10000, 0x10000); check('erase 0x10000 ok', e == 0 and m.fcu_clean() and m.flash[0x10000:0x20000] == b'\xff' * 0x10000, f'{e:#x}')
    check('erase flushed cache', m.cache_flushes >= 1 and not m.stale_ranges)
    check('watchdog callback called during erase', m.callbacks > 100, str(m.callbacks))
    new = bytes(random.getrandbits(8) for _ in range(0x10000))
    errs = [m.write_page(0x10000 + p, new[p:p + 256]) for p in range(0, 0x10000, 0x100)]
    check('program 256 pages ok', all(x == 0 for x in errs) and m.flash[0x10000:0x20000] == new and m.fcu_clean())
    e = m.write_page(0x10000, new[:256]); check('reprogram same page refused', e == 0x4001 and m.flash[0x10000:0x10100] == new[:256], f'{e:#x}')
    ff = b'\xff' * 256
    m.erase(0x30000, 0x10000); n0 = len(m.fcu.cmd_log)
    e = m.write_page(0x30000, ff); check('all-FF page: no command, ok', e == 0 and len(m.fcu.cmd_log) == n0)
    e = m.erase(0xC000, 0x2000); check('erase 8K block 0xC000 ok', e == 0 and m.flash[0xC000:0xE000] == b'\xff' * 0x2000, f'{e:#x}')
    e = m.deinit(); check('deinit ok', e == 0 and m.fcu_clean())

    # 2. refusals: no FCU access at all
    for name, a, l, want in [('boot block 0x0', 0x0, 0x2000, 0x2001), ('0x6000', 0x6000, 0x2000, 0x2001),
                             ('0x7F00 straddle', 0x7F00, 0x2000, 0x2001), ('kernel 0x8000 (policy)', 0x8000, 0x2000, 0x2002),
                             ('0xA000 (policy)', 0xA000, 0x2000, 0x2002), ('above 0x60000', 0x60000, 0x10000, 0x2001),
                             ('wrap', 0x50000, 0xFFFF8000, 0x2001), ('len 0', 0x10000, 0, 0x2001),
                             ('end past 0x60000', 0x50000, 0x20000, 0x2001), ('misaligned', 0x10100, 0x10000, 0x2003),
                             ('two blocks', 0x10000, 0x20000, 0x2003), ('partial', 0x10000, 0x8000, 0x2003),
                             ('8K len on 64K block', 0x20000, 0x2000, 0x2003), ('64K len on 8K block', 0xC000, 0x10000, 0x2003)]:
        m = Machine(bl); m.init(); m.fcu.cmd_log = []; before = bytes(m.flash)
        try:
            e = m.erase(a, l, allowed=(0, 0))
            check(f'erase refused: {name}', e == want and not m.fcu.cmd_log and m.flash == before, f'{e:#x}')
        except Strict as x:
            check(f'erase refused: {name}', False, str(x))
    for name, a, l, ptr, want in [('write boot block', 0x7F00, 0x100, 0xFFF80900, 0x2001), ('write 0x8000', 0x8000, 0x100, 0xFFF80900, 0x2002),
                                  ('write unaligned', 0x10080, 0x100, 0xFFF80900, 0x2003), ('write len 0x200', 0x10000, 0x200, 0xFFF80900, 0x2003),
                                  ('data ptr in ROM', 0x10000, 0x100, 0x00004000, 0x2004), ('data ptr in driver', 0x10000, 0x100, 0xFFF80100, 0x2004),
                                  ('data ptr past RAM', 0x10000, 0x100, 0xFFF8BF04, 0x2004)]:
        m = Machine(bl); m.init(); m.erase(0x10000, 0x10000); m.fcu.cmd_log = []
        try:
            struct.pack_into('>III', m.ram, 0xD9C, a, l, ptr); m.allowed_block = (0, 0)
            e = m.call(0x10)
            check(f'write refused: {name}', e == want and not m.fcu.cmd_log, f'{e:#x}')
        except Strict as x:
            check(f'write refused: {name}', False, str(x))

    # 3. environment checks
    m = Machine(bl, callback=0x4A58)
    try: e = m.init(); check('init: wrong callback refused', e == 0x1002 and not m.fcu.cmd_log, f'{e:#x}')
    except Strict as x: check('init: wrong callback refused', False, str(x))
    m = Machine(bl, clock_ok=False); e = m.init(); check('init: clock check', e == 0x1005 and not m.fcu.cmd_log, f'{e:#x}')
    m = Machine(bl, cmt_ok=False); e = m.init(); check('init: CMT1 check', e == 0x1006 and not m.fcu.cmd_log, f'{e:#x}')
    m = Machine(bl, ramcopy_ok=False); e = m.init(); check('init: RAM copy check', e == 0x1004 and not m.fcu.cmd_log, f'{e:#x}')
    bad = bytearray(bl); bad[0x700] ^= 1
    m = Machine(bytes(bad)); e = m.init(); check('init: self checksum', e == 0x1001 and not m.fcu.cmd_log, f'{e:#x}')
    m = Machine(bl); m.init(); m.fcu.fentryr = 0x80; m.fcu.cmd_log = []
    try:
        e = m.erase(0x10000, 0x10000)
        check('erase refused while FCU in EEPROM P/E', e == 0x3001 and not m.fcu.cmd_log, f'{e:#x}')
    except Strict as x: check('erase refused while FCU in EEPROM P/E', False, str(x))

    # 4. FCU failures: lock bit, program error, timeouts -> error code, FCU left clean and notified
    m = Machine(bl, fcu_kw={'lock_blocks': {0x50000}}); m.init(); before = bytes(m.flash)
    e = m.erase(0x50000, 0x10000)
    check('locked block erase -> E_CMD|FPESTAT 0x11, clean', e == 0x8000 | 0x1100 | 0xA0 and m.fcu_clean() and m.flash == before, f'{e:#x}')
    m = Machine(bl, fcu_kw={'prog_fail': True}); m.init(); m.erase(0x10000, 0x10000)
    e = m.write_page(0x10000, bytes(range(256)))
    check('program error -> E_CMD|0x02, clean', e == 0x8000 | 0x0200 | 0x90 and m.fcu_clean(), f'{e:#x}')
    m = Machine(bl, fcu_kw={'hang': 'erase'}); m.init()
    e = m.erase(0x10000, 0x10000)
    check('erase FRDY timeout -> E_CMD_TMO, reset, re-notified', e == 0x3004 and m.fcu.resets == 1 and m.fcu_clean(), f'{e:#x} resets={m.fcu.resets}')
    m = Machine(bl, fcu_kw={'hang': 'program'}); m.init(); m.erase(0x10000, 0x10000)
    e = m.write_page(0x10000, bytes(range(256)))
    check('program FRDY timeout -> E_CMD_TMO, reset, re-notified', e == 0x3004 and m.fcu.resets == 1 and m.fcu_clean(), f'{e:#x}')
    # verify catches a silently wrong program (FCU says ok, cells differ)
    m = Machine(bl); m.init(); m.erase(0x10000, 0x10000)
    orig = m.fcu.pe_write
    def corrupt(a, n, v, orig=orig):
        if n == 2 and a == 0x80810010: v ^= 0x0100
        return orig(a, n, v)
    m.fcu.pe_write = corrupt
    e = m.write_page(0x10000, bytes(range(256)))
    check('verify catches a wrong cell', e == 0x4002 and m.fcu_clean(), f'{e:#x}')
    # erase that leaves a non-FF cell
    m = Machine(bl); m.init()
    def bad_erase(a, n, v, orig=m.fcu.pe_write, mm=m):
        r = orig(a, n, v)
        if mm.fcu.on_done and v & 0xFF == 0xD0 and mm.fcu.seq == []:
            d0 = mm.fcu.on_done
            def d(): d0(); mm.flash[0x1FFF0] = 0x7F
            mm.fcu.on_done = d
        return r
    m.fcu.pe_write = bad_erase
    e = m.erase(0x10000, 0x10000); check('blank check catches a non-FF cell', e == 0x4003 and m.fcu_clean(), f'{e:#x}')

    ok = all(x[1] for x in res)
    print(f'\n{sum(x[1] for x in res)}/{len(res)} scenarios passed')
    return ok


def test_sim_driver():
    assert run()


if __name__ == '__main__':
    import unittest
    try:
        sys.exit(0 if run() else 1)
    except unittest.SkipTest as e:
        print('skipped:', e)
