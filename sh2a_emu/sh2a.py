"""ctypes wrapper for the strict SH-2A C core (sh2a_core.c -> libsh2a.dylib)."""
import ctypes as C, os, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.join(HERE, "libsh2a" + (".dylib" if sys.platform == "darwin" else ".so"))
SRC = os.path.join(HERE, "sh2a_core.c")
SRCS = [SRC, os.path.join(HERE, "periph_core.c")]        # SPEED: sh2a_core.c #includes periph_core.c
if not os.path.exists(LIB) or os.path.getmtime(LIB) < max(os.path.getmtime(s) for s in SRCS):
    # -ffp-contract=off: the replay sensor arithmetic in periph_core.c must round exactly like CPython (no FMA)
    subprocess.check_call([os.environ.get("CC", "cc"), "-O2", "-Wall", "-ffp-contract=off", "-shared", "-fPIC", "-o", LIB, SRC])
_l = C.CDLL(LIB)

STATUS = {0: "ok", 1: "stop_pc", 2: "maxsteps", 3: "unmapped", 4: "romwrite", 5: "illegal", 6: "slot_illegal",
          7: "unverified", 8: "div_exception", 9: "sleep", 10: "hoststop", 11: "trap", 12: "misaligned",
          13: "cycle_limit", 14: "irq_accepted", 15: "sleep_idle"}


class State(C.Structure):
    _fields_ = [("r", C.c_uint32 * 16), ("pc", C.c_uint32), ("sr", C.c_uint32), ("gbr", C.c_uint32),
                ("vbr", C.c_uint32), ("tbr", C.c_uint32), ("mach", C.c_uint32), ("macl", C.c_uint32),
                ("pr", C.c_uint32), ("cycles", C.c_uint64), ("steps", C.c_uint64), ("status", C.c_uint32),
                ("fault_addr", C.c_uint32), ("fault_pc", C.c_uint32), ("last_op", C.c_uint32),
                ("strict", C.c_uint32), ("exceptions", C.c_uint32), ("flat", C.c_uint32), ("msg", C.c_char * 160)]


CB = C.CFUNCTYPE(C.c_uint32, C.c_void_p, C.c_uint32, C.c_int, C.c_int, C.c_uint32, C.POINTER(C.c_int))
_l.sh2a_new.restype = C.POINTER(State)
for fn, args, res in [("sh2a_free", [C.c_void_p], None),
                      ("sh2a_add_region", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_void_p, C.c_int], C.c_int),
                      ("sh2a_set_cb", [C.c_void_p, CB, C.c_void_p], None),
                      ("sh2a_set_stops", [C.c_void_p, C.POINTER(C.c_uint32), C.c_int], None),
                      ("sh2a_wlog", [C.c_void_p, C.c_int], None), ("sh2a_wlog_n", [C.c_void_p], C.c_int),
                      ("sh2a_wlog_ptr", [C.c_void_p], C.POINTER(C.c_uint32)), ("sh2a_wlog_clear", [C.c_void_p], None),
                      ("sh2a_flat_clear", [C.c_void_p], None),
                      ("sh2a_read", [C.c_void_p, C.c_uint32, C.c_int], C.c_uint32),
                      ("sh2a_write", [C.c_void_p, C.c_uint32, C.c_int, C.c_uint32], C.c_int),
                      ("sh2a_run", [C.c_void_p, C.c_uint64], C.c_uint32), ("sh2a_step", [C.c_void_p], C.c_uint32),
                      ("sh2a_sizeof", [], C.c_size_t), ("sh2a_set_macsat", [C.c_void_p, C.c_int], None),
                      ("sh2a_set_irq", [C.c_void_p, C.c_uint32, C.c_uint32], None),
                      ("sh2a_set_bankctl", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_uint32], None),
                      ("sh2a_get_bn", [C.c_void_p], C.c_uint32),
                      ("sh2a_set_irq_stop", [C.c_void_p, C.c_uint32], None),
                      ("sh2a_set_cycle_limit", [C.c_void_p, C.c_uint64], None),
                      ("sh2a_sleeping", [C.c_void_p], C.c_uint32),
                      ("sh2a_irq_info", [C.c_void_p, C.POINTER(C.c_uint32)], None),
                      ("sh2a_bank_word", [C.c_void_p, C.c_int, C.c_int], C.c_uint32),
                      ("sh2a_set_rwatch", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_uint32], None),
                      ("sh2a_rwatch_n", [C.c_void_p], C.c_int), ("sh2a_rwatch_ptr", [C.c_void_p], C.POINTER(C.c_uint32)),
                      ("sh2a_set_wwatch", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_uint32], None),
                      ("sh2a_wwatch_n", [C.c_void_p], C.c_int), ("sh2a_wwatch_ptr", [C.c_void_p], C.POINTER(C.c_uint32)),
                      ("sh2a_wwatch_clear", [C.c_void_p], None),
                      ("sh2a_stuck", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_uint32], C.c_int),
                      ("sh2a_stuck_clear", [C.c_void_p], None), ("sh2a_stuck_n", [C.c_void_p], C.c_uint64),
                      ("sh2a_fast_clock", [C.c_void_p, C.c_uint64, C.c_uint64, C.c_uint64], None),
                      ("sh2a_fast_add", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_uint32] + [C.c_uint64] * 6, C.c_int),
                      ("sh2a_fast_hits", [C.c_void_p], C.c_uint64),
                      ("sh2a_set_free", [C.c_void_p, C.c_int, C.c_uint32, C.c_uint32], None),
                      ("sh2a_set_free_call", [C.c_void_p, C.c_uint32], None),
                      ("sh2a_set_cov", [C.c_void_p, C.c_void_p, C.c_uint32], None),
                      ("sh2a_set_stress", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_uint32, C.c_uint32], None),
                      ("sh2a_trace", [C.c_void_p, C.c_void_p, C.c_uint32], None), ("sh2a_trace_n", [C.c_void_p], C.c_uint32),
                      ("sh2a_sp_track", [C.c_void_p, C.c_uint32], None), ("sh2a_sp_min", [C.c_void_p, C.POINTER(C.c_uint32)], C.c_uint32)]:
    f = getattr(_l, fn); f.argtypes = args; f.restype = res


class CPU:
    def __init__(self, flat=False, exceptions=False):
        self._p = _l.sh2a_new(); self.s = self._p.contents; self._bufs = []; self._cb = None
        self.s.flat = int(flat); self.s.exceptions = int(exceptions)

    def __del__(self):
        try: _l.sh2a_free(self._p)
        except Exception: pass

    def add_region(self, base, data, readonly=False, size=None):
        size = size or len(data)
        buf = (C.c_uint8 * size).from_buffer_copy(bytes(data).ljust(size, b"\0")); self._bufs.append(buf)
        _l.sh2a_add_region(self._p, base, size, buf, int(readonly)); return buf

    def set_periph(self, fn):
        """fn(addr, size, is_write, value) -> value or None (None = not claimed -> strict fault)."""
        def _cb(user, a, n, w, v, ok):
            r = fn(a, n, w, v)
            if r is None: ok[0] = 0; return 0
            ok[0] = 1; return r & 0xFFFFFFFF
        self._cb = CB(_cb); _l.sh2a_set_cb(self._p, self._cb, None)

    def stops(self, pcs):
        arr = (C.c_uint32 * len(pcs))(*pcs); _l.sh2a_set_stops(self._p, arr, len(pcs))

    def macsat(self, m): _l.sh2a_set_macsat(self._p, m)
    def run(self, max_steps=10**9): return _l.sh2a_run(self._p, max_steps)
    def step(self): return _l.sh2a_step(self._p)
    def read(self, a, n): return _l.sh2a_read(self._p, a, n)
    def write(self, a, n, v): return _l.sh2a_write(self._p, a, n, v)
    def wlog_on(self, cap=4096): _l.sh2a_wlog(self._p, cap)
    def wlog(self):
        n = _l.sh2a_wlog_n(self._p); p = _l.sh2a_wlog_ptr(self._p)
        return [(p[3 * i], p[3 * i + 1], p[3 * i + 2]) for i in range(n)]
    def wlog_clear(self): _l.sh2a_wlog_clear(self._p)
    def flat_clear(self): _l.sh2a_flat_clear(self._p)
    # ---- M2 interrupt / bank / time API ----
    def set_irq(self, level, vec): _l.sh2a_set_irq(self._p, level, vec)
    def set_bankctl(self, be, bcr, bove): _l.sh2a_set_bankctl(self._p, be, bcr, bove)
    def bn(self): return _l.sh2a_get_bn(self._p)
    def irq_stop(self, on): _l.sh2a_set_irq_stop(self._p, int(on))
    def cycle_limit(self, lim): _l.sh2a_set_cycle_limit(self._p, lim)
    def sleeping(self): return _l.sh2a_sleeping(self._p)
    def irq_info(self):
        a = (C.c_uint32 * 4)(); _l.sh2a_irq_info(self._p, a); return tuple(a)
    def bank_word(self, b, i): return _l.sh2a_bank_word(self._p, b, i)
    def rwatch(self, lo, hi, cap=4096): _l.sh2a_set_rwatch(self._p, lo, hi, cap)
    def rwatch_log(self):
        n = _l.sh2a_rwatch_n(self._p); p = _l.sh2a_rwatch_ptr(self._p)
        return [(p[2 * i], p[2 * i + 1]) for i in range(n)]
    # ---- M4 fast-read cache (see sh2a_core.c cpu_t.fast)
    def set_stress(self, slow_num=0, burn_lo=0, burn_hi=0, burn_cyc=0): _l.sh2a_set_stress(self._p, slow_num, burn_lo, burn_hi, burn_cyc)   # STRESS (default off)
    def trace(self, cap):          # TRACE (off by default): returns a numpy structured array view after the run via trace_get
        import numpy as np
        self._tr = np.zeros(cap, dtype=[("pc", "<u4"), ("op", "<u4"), ("a1", "<u4"), ("nacc", "u1"), ("kind", "u1"), ("imask", "u1"), ("cyc", "u1")])
        _l.sh2a_trace(self._p, self._tr.ctypes.data, cap)
    def trace_get(self):
        n = _l.sh2a_trace_n(self._p); _l.sh2a_trace(self._p, None, 0); return self._tr[:n].copy()
    def sp_track(self, on=1): _l.sh2a_sp_track(self._p, on)
    def sp_min(self):
        pc = C.c_uint32(); v = _l.sh2a_sp_min(self._p, C.byref(pc)); return v, pc.value
    def fast_clock(self, base_sys, base_cyc, div): _l.sh2a_fast_clock(self._p, base_sys, base_cyc, div)
    def fast_const(self, addr, size, value, expiry=0): return _l.sh2a_fast_add(self._p, addr, size, 1, expiry, value, 0, 0, 1, 1)
    def fast_linear(self, addr, size, cnt0, t0, frac, tl, per, expiry=0):
        return _l.sh2a_fast_add(self._p, addr, size, 2, expiry, cnt0, t0, frac, tl, per)
    def fast_hits(self): return _l.sh2a_fast_hits(self._p)
    def cov_on(self, size=0x50000):
        self._cov = (C.c_uint8 * (size // 2))(); _l.sh2a_set_cov(self._p, self._cov, size // 2); return self._cov
    def set_free_call(self, ret): _l.sh2a_set_free_call(self._p, ret)    # MODESW: zero-cycle callee window (proof only)
    def set_free(self, i, lo, hi): _l.sh2a_set_free(self._p, i, lo, hi)   # MODESW: zero-cycle PC range (proof only)
    def wwatch(self, lo, hi, cap=4096): _l.sh2a_set_wwatch(self._p, lo, hi, cap)
    def wwatch_log(self):
        n = _l.sh2a_wwatch_n(self._p); p = _l.sh2a_wwatch_ptr(self._p)
        return [(p[4 * i], p[4 * i + 1], p[4 * i + 2], p[4 * i + 3]) for i in range(n)]
    def wwatch_clear(self): _l.sh2a_wwatch_clear(self._p)
    def stuck(self, a, mask, val):
        """Dead RAM bits: the bits in mask of the 16-bit word at a keep val, whatever is written. Up to 8 words."""
        if _l.sh2a_stuck(self._p, a, mask, val): raise ValueError("stuck: needs an even RAM address, 8 words at most")
    def stuck_clear(self): _l.sh2a_stuck_clear(self._p)
    @property
    def stuck_hits(self): return _l.sh2a_stuck_n(self._p)       # writes a stuck bit changed
    @property
    def status_name(self): return STATUS.get(self.s.status, str(self.s.status))
    @property
    def msg(self): return self.s.msg.decode(errors="replace")
