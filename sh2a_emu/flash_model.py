"""SH72A0 code flash (user MAT) array model for ROM P/E mode: what is stored, what has been erased/programmed, lock bits,
erase-block map, timing. The FCU command state machine that drives it lives in periph.FCU (ROM P/E part).

Source: Renesas "SH72A2 Group, SH72A0 Group User's Manual: Hardware" R01UH0164EJ0100 Rev.1.00 (Apr 2012), section 24
(ROM) and Table 30.25 (ROM characteristics). Section numbers below refer to it. Tags: [manual] from the manual, [read]
from Mazda's own code (boot block KJ01 / CCP kernel 0x9000), [inferred] / [placeholder] otherwise; FLASH_EMU.md lists
every assumption.

Erase-block map (Figure 24.2) [manual]: EB00-EB07 8 KB at 0x00000-0x0FFFF, then 64 KB blocks from 0x10000. The
Mazda CX-5 EPS part is the 384 KB R5F72A07 (package marking), so its user MAT is 0x00000-0x5FFFF = EB00-EB12, which is
also where the boot's memory table (0x5AA0) ends [read]. There is no array at 0x60000 and up on this part: any P/E
access there is a strict stop. The 512 KB parts (EB13/EB14 at 0x60000-0x7FFFF) are not modelled.
"""
import collections, hashlib

ROM_SIZE = 0x60000                       # 384 KB user MAT of the R5F72A07 (EB00-EB12)
PE_BASE = 0x80800000                     # §24.1 Figure 24.1: program/erase address = read address + H'8080 0000
PE_END = PE_BASE + ROM_SIZE              # P/E addresses H'8080 0000-H'8085 FFFF on the 384 KB part
BOOT_BLOCK_END = 0x8000                  # KJ01 boot block 0x0000-0x7FFF (EB00-EB03)
PAGE = 256                               # §24.1 Table 24.1: programming unit 256 bytes
NPEC = 100                               # Table 30.25: guaranteed P/E cycles of the ROM (min 100)


def _blocks():
    out = [(k * 0x2000, 0x2000) for k in range(8)]                 # EB00-EB07: 8 KB
    out += [(0x10000 + k * 0x10000, 0x10000) for k in range(7)]    # EB08-EB14: 64 KB
    return out


BLOCKS = [(a, n) for a, n in _blocks() if a + n <= ROM_SIZE]       # EB00-EB12 (Figure 24.2) [manual]

# Table 30.25 [manual]: (typ, max) seconds. 'min' is not given by the manual; the 'fast' profile below is a test
# convenience only (labelled as such wherever it is used).
T_P256 = (2e-3, 12e-3)
T_E8K = (50e-3, 150e-3)
T_E64K = (400e-3, 1120e-3)
# §24.6.3 (5) Figure 24.18 note: tPCAN = 60 us at f(PBA) = 50 MHz, 120 us at 25 MHz, i.e. 3000 us / f(PBA)[MHz]
# [manual for the two points, inferred for the 1/f law in between and below 25 MHz]
def t_pcan(f_pba_hz): return 3000e-6 / (f_pba_hz / 1e6)
TIMING_PROFILES = {"typ": 0, "max": 1}


class FlashModelError(Exception):
    """A behaviour the real MCU would reject (error bit, undefined result) or that the model does not cover."""


class RomFlash:
    """The code flash array. Persistent across emulated resets (the harness keeps one instance and re-attaches it to
    each new CPU). `data` is authoritative; attach() mirrors it into the CPU's ROM region buffer.

    Per-page state ('pages'):  E = erased in this session (programmable once)
                               P = programmed in this session
                               U = initial content, never erased here: it may have been programmed (even with H'FF),
                                   so programming it again violates §24.9.2 (6) and is refused
                               X = indeterminate (an erase/program was interrupted: FRESET, MCU reset or power loss)
    """
    def __init__(self, image, timing="typ", strict=True, lock_bits=None, allow_boot_block=True):
        if len(image) != ROM_SIZE:
            raise ValueError(f"code flash image must be {ROM_SIZE:#x} bytes, got {len(image):#x}")
        self.data = bytearray(image)
        self.pages = bytearray(b"U" * (ROM_SIZE // PAGE))
        self.timing = timing if timing in ("typ", "max", "fast") else None
        if self.timing is None: raise ValueError("timing must be 'typ', 'max' or 'fast'")
        self.strict = strict
        # Lock bit per erase block (§24.6.3 (12)/(13)): None = unknown (the default: the state of this unit's lock bits
        # is not in any dump), 1 = not protected, 0 = protected. With FPROTR.FPROTCN = 1 lock bits are ignored.
        self.lock = dict(lock_bits) if lock_bits else {a: None for a, n in BLOCKS}
        self.allow_boot_block = allow_boot_block
        self.boot_block_touched = False
        self.erase_count = collections.Counter()
        self.events = []                 # (t_s, kind, detail) - every erase/program/abort/error, in order
        self.errors = []                 # non-strict mode: error conditions that latched FCU error bits
        self.cpu_bufs = []               # attached CPU ROM region buffers (ctypes arrays)
        self.clock = None                # callable() -> emulated seconds, set by the owner

    # ---- geometry
    @staticmethod
    def block_of(addr):
        for a, n in BLOCKS:
            if a <= addr < a + n: return a, n
        return None

    def t(self): return self.clock() if self.clock else 0.0

    # ---- CPU mirror
    def attach(self, buf):
        """Mirror the array into a CPU ROM region buffer (ctypes c_uint8 array, len >= ROM_SIZE)."""
        import ctypes
        ctypes.memmove(buf, bytes(self.data), ROM_SIZE)
        self.cpu_bufs = [buf]

    def _sync(self, lo, hi):
        import ctypes
        for buf in self.cpu_bufs:
            ctypes.memmove(ctypes.addressof(buf) + lo, bytes(self.data[lo:hi]), hi - lo)

    # ---- events / errors
    def event(self, kind, detail):
        self.events.append((round(self.t(), 6), kind, detail))

    def fail(self, msg):
        """Strict: raise. Non-strict: record (the caller latches the hardware error bits)."""
        self.event("error", msg)
        if self.strict: raise FlashModelError(msg)
        self.errors.append((self.t(), msg))

    def _touch_boot(self, what, addr):
        if addr < BOOT_BLOCK_END:
            self.boot_block_touched = True
            self.event("BOOT_BLOCK_TOUCHED", f"{what} at {addr:#07x}")

    # ---- operations (called by the FCU model at command acceptance / completion)
    def duration(self, kind, size=None, f_pba=None):
        i = 0 if self.timing in ("typ", "fast") else 1
        if kind == "program": d = T_P256[i]
        elif kind == "erase": d = (T_E8K if size == 0x2000 else T_E64K)[i]
        elif kind == "notify": d = t_pcan(f_pba)
        else: raise ValueError(kind)
        return d / 100.0 if self.timing == "fast" else d

    def lock_check(self, blk, fprotcn, what):
        """True if the command may proceed; raises / returns False (error bits) otherwise."""
        if fprotcn: return True
        lb = self.lock.get(blk)
        if lb is None:
            raise FlashModelError(f"{what} of block {blk:#07x} with FPROTR.FPROTCN=0: this unit's lock bit is unknown, "
                                  "so the outcome (PRGERR/ERSERR or success) cannot be predicted. Set FPROTR=H'5501 after "
                                  "entering ROM P/E mode (as Mazda's CCP kernel does at 0x991E) or give lock_bits.")
        return lb == 1

    def begin(self, kind, addr):
        """Command accepted: the target becomes indeterminate until completion (§24.9.2 (3)/(5))."""
        if kind == "erase":
            a, n = self.block_of(addr)
            self._touch_boot("erase", a)
            for p in range(a // PAGE, (a + n) // PAGE): self.pages[p] = ord("X")
            self.event("erase_start", f"{a:#07x}+{n:#x}")
        else:
            self._touch_boot("program", addr)
            prev = chr(self.pages[addr // PAGE])
            if prev != "E":
                self.fail(f"program of page {addr:#07x} that is not erased in this session (state {prev}: "
                          f"{'programmed' if prev == 'P' else 'initial content / possibly programmed' if prev == 'U' else 'indeterminate'}). "
                          "§24.9.2 (6): an area cannot be programmed twice without an erase; the hardware result is undefined.")
            self._prog_prev = prev
            self.pages[addr // PAGE] = ord("X")
            self.event("program_start", f"{addr:#07x}")

    def finish_erase(self, addr):
        a, n = self.block_of(addr)
        self.data[a:a + n] = b"\xff" * n
        for p in range(a // PAGE, (a + n) // PAGE): self.pages[p] = ord("E")
        self.erase_count[a] += 1
        self._sync(a, a + n)
        self.event("erase_done", f"{a:#07x}+{n:#x} (cycle {self.erase_count[a]})")
        if self.erase_count[a] > NPEC:
            self.event("warning", f"block {a:#07x} erased {self.erase_count[a]} times in this session > NPEC {NPEC} (Table 30.25)")

    def finish_program(self, addr, data):
        assert len(data) == PAGE and addr % PAGE == 0
        if self._prog_prev == "E":
            self.data[addr:addr + PAGE] = data
        else:                                   # non-strict over-programming: optimistic AND (bits only go 1 -> 0)
            self.data[addr:addr + PAGE] = bytes(x & y for x, y in zip(self.data[addr:addr + PAGE], data))
            self.event("OVERPROGRAM", f"{addr:#07x}: stored AND of old and new data (hardware: undefined)")
        self.pages[addr // PAGE] = ord("P")
        self._sync(addr, addr + PAGE)
        self.event("program_done", f"{addr:#07x}")

    def abort(self, why):
        self.event("ABORT", why)

    # ---- power-up policy for interrupted operations
    def indeterminate_ranges(self):
        out = []; p = 0; n = len(self.pages)
        while p < n:
            if self.pages[p] == ord("X"):
                q = p
                while q < n and self.pages[q] == ord("X"): q += 1
                out.append((p * PAGE, q * PAGE)); p = q
            else: p += 1
        return out

    def resolve_indeterminate(self, policy):
        """Decide what interrupted cells read as at the next power-up. policy: 'strict' (raise), 'erased' (H'FF, page
        state E: the optimistic end of an interrupted erase), 'keep' (old data, state U), 'zero' (H'00, state U)."""
        rng = self.indeterminate_ranges()
        if not rng: return []
        if policy == "strict":
            raise FlashModelError("flash content indeterminate after an interrupted P/E operation at "
                                  + ", ".join(f"{a:#07x}-{b - 1:#07x}" for a, b in rng)
                                  + "; choose indeterminate='erased'|'keep'|'zero' to explore an outcome")
        for a, b in rng:
            if policy == "erased": self.data[a:b] = b"\xff" * (b - a); st = "E"
            elif policy == "zero": self.data[a:b] = b"\x00" * (b - a); st = "U"
            elif policy == "keep": st = "U"
            else: raise ValueError(policy)
            for p in range(a // PAGE, b // PAGE): self.pages[p] = ord(st)
            self._sync(a, b)
        self.event("indeterminate_resolved", f"{policy}: " + ", ".join(f"{a:#07x}-{b - 1:#07x}" for a, b in rng))
        return rng

    def sha256(self): return hashlib.sha256(bytes(self.data)).hexdigest()
