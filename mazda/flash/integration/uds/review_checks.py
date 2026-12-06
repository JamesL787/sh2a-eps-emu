"""
Review fixes re-validated on the real KJ01 boot in the emulator (strict FCU model, ../../driver binaries,
../../container flasher). Emulator only. One job per invocation:
  python3 review_checks.py diag        M3: diagnose_init ladder s1..s7 + production; diag FF00 refused; L5 release
  python3 review_checks.py guard       M1: half-erased guard + Writ set, resume with the guard driver -> target
  python3 review_checks.py guardcut    M1: same, power cut during the guard driver's init erase, then resume
  python3 review_checks.py ffcut DT    M1: same, power cut DT s after the first FF00 frame (Writ-less window)
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402
import campaign as K  # noqa: E402
from probe import Raw, hx  # noqa: E402

U, V = C.U, C.V
WRIT_DF = b"Writ\0\0\0\0"


def half_guard_writ():
    """State after a first fault: FF00 of 0x50000 cut half way (0x50000-0x57FFF erased, 0x5FFFE still B7C8), Writ set."""
    src = C.stock()
    img = bytearray(src)
    img[0x50000:0x58000] = b"\xff" * 0x8000
    eep = bytearray(open(C.DATAFLASH, "rb").read())
    eep[0x6000:0x6800] = b"\xff" * 0x800
    eep[0x6008:0x6010] = WRIT_DF
    h = C.harness(bytes(img), stub=False, eeprom=bytes(eep), companion=False, indeterminate="keep",
                  lock_bits=C.lock_bits("unlocked"))
    h.run_for(1.0)
    return h


class CutTr(C.EmuTransport):
    """Power cut dt after the n-th frame starting with `prefix` (0-based)."""

    def __init__(self, h, prefix, nth, dt):
        super().__init__(h)
        self.prefix, self.nth, self.dt, self.seen, self.fired = prefix, nth, dt, 0, False

    def send(self, arb_id, data):
        hit = bytes(data[:len(self.prefix)]) == self.prefix
        super().send(arb_id, data)
        if hit and not self.fired:
            if self.seen == self.nth:
                self.fired = True
                self.h.schedule_power_cycle(self.h.now() + self.dt, off_s=0.2)
            self.seen += 1


def flash_resume(h, tr, recovered=False):
    return K.run_flasher(h, tr, C.stock(), C.patched(), C.real_driver_vbf(), True, U, recovered=recovered)


def report(tag, h, err, log, t0):
    s = K.snapshot(h, C.stock(), C.patched())
    m1 = [l for l in log if "M1" in l or "M2" in l or "resume" in l or "ABORT" in l]
    print(f"{tag}: err={err} blocks={s['blocks']} Writ={int(s['writ'])} 5FFFE={s['w5FFFE']} wall {time.time() - t0:.0f} s")
    for l in m1:
        print("   ", l.strip()[:200])
    return s


def finish(h):
    """Third run: a clean resume must end at the target with Writ cleared."""
    h.use_companion = True
    err, log = flash_resume(h, C.EmuTransport(h))
    ok = C.sha(h.code_flash()) == C.PATCHED_SHA and not C.writ(h)
    print(f"   resume -> target {ok} {err or ''}")
    return ok


def cmd_guard():
    t0 = time.time()
    h = half_guard_writ()
    st, pn, d, _ = K.who_runs(h)
    print(f"start: runs {st} {pn} D100={d}")
    h.use_companion = True
    err, log = flash_resume(h, C.EmuTransport(h))
    report("guard resume", h, err, log, t0)
    ok = err is None and C.sha(h.code_flash()) == C.PATCHED_SHA and not C.writ(h)
    print("PASS" if ok else "FAIL")
    return ok


def cmd_guardcut(dt=0.2):
    t0 = time.time()
    h = half_guard_writ()
    # second 31 01 03 01 of the run = the guard driver's init (the first is the production driver's)
    err, log = flash_resume(h, CutTr(h, b"\x10\x08\x31\x01\x03\x01", 1, dt))
    s = report(f"cut {dt * 1e3:.0f} ms into the guard init erase", h, err, log, t0)
    st, pn, d, _ = K.who_runs(h)
    crit = st == "app" and s["blocks"] not in ("SSS", "TTT")
    print(f"   after the cut the unit runs {st} {pn} {'CRITICAL' if crit else '(safe)'}")
    ok = not crit and finish(h)
    print("PASS" if ok else "FAIL")
    return ok


def cmd_ffcut(dt):
    t0 = time.time()
    h = half_guard_writ()
    err, log = flash_resume(h, CutTr(h, b"\x10\x0C\x31\x01\xFF\x00", 0, dt))
    if err and K.DF_WINDOW_ERR in err:
        print(f"dt={dt * 1e3:.1f} ms: cut inside a data-flash command (not modelled)")
        return True
    s = report(f"cut {dt * 1e3:.1f} ms after the first FF00", h, err, log, t0)
    st, pn, d, _ = K.who_runs(h)
    crit = st == "app" and s["blocks"] not in ("SSS", "TTT")
    print(f"   after the cut the unit runs {st} {pn} {'CRITICAL' if crit else '(safe)'}")
    ok = not crit and finish(h)
    print("PASS" if ok else "FAIL")
    return ok


def cmd_diag():
    t0 = time.time()
    ok = True
    h = C.harness(C.stock(), stub=False, lock_bits=C.lock_bits("unlocked"))
    h.run_for(1.5)
    tr = C.EmuTransport(h)
    log = []
    f = U.EpsFlasher(tr, log_sink=log.append, image=C.stock())
    first, out = f.diagnose_init([C.variant_vbf(f"flashdrv_diag_s{k}") for k in range(1, 8)], C.real_driver_vbf())
    print(f"diagnose_init: first failing stage {first}; {out}; Writ={C.writ(h)} code==stock {h.code_flash() == C.stock()}")
    ok &= first is None and len(out) == 8 and not C.writ(h) and h.code_flash() == C.stock()
    # a raw FF00 with a diagnostic driver: the boot sets Writ, the driver refuses (0x72), nothing erased
    r = Raw(h)
    x = r.final(b"\x10\x02")
    r.unlock()
    i = r.driver(C.variant_vbf("flashdrv_diag_s7"))
    e = r.ff00(0x50000, 0x10000)
    print(f"diag s7: 10 02 {hx(x)}; 0301 {hx(i)}; FF00 {hx(e)}; Writ={C.writ(h)}; code==stock {h.code_flash() == C.stock()}")
    ok &= hx(e).startswith("7f 31 72") and C.writ(h) and h.code_flash() == C.stock()
    # L5: power cycle, then release Writ without erasing after proving every entry equals the source
    K.who_runs(h)
    h.power_cycle(off_s=0.2, why="L5")
    h.run_for(1.0)
    f = U.EpsFlasher(C.EmuTransport(h), log_sink=log.append)
    err = None
    try:
        f.release_writ_unchanged(C.real_driver_vbf(), C.stock())
    except Exception as ex:
        err = f"{type(ex).__name__}: {ex}"
    st, pn, dd, ids = K.who_runs(h)
    print(f"L5 release: {err or 'ok'}; runs {st} {pn}; Writ={C.writ(h)}; code==stock {h.code_flash() == C.stock()}")
    for l in log[-8:]:
        print("   ", l.strip()[:160])
    ok &= err is None and st == "app" and not C.writ(h) and h.code_flash() == C.stock()
    print(f"wall {time.time() - t0:.0f} s")
    print("PASS" if ok else "FAIL")
    return ok


def cmd_pim():
    """Product-MAT variants on the real boot. The emulator does not model the product information MAT (its FCU model
    stops on the read with 'contents unknown'), so this shows that the variant downloads, passes stages 1-3 and
    reaches the MAT read in read mode, and nothing else."""
    h = C.harness(C.stock(), stub=False, lock_bits=C.lock_bits("unlocked"))
    h.run_for(1.5)
    r = Raw(h)
    r.enter_from_app(); r.unlock()
    out = None
    try:
        out = r.driver(C.variant_vbf("flashdrv_diag_pim07"))
    except Exception as ex:
        out = f"{type(ex).__name__}: {str(ex)[:160]}"
    f = h.b.m.fcu if h.b is not None else None
    print(f"pim07 0301 -> {out if isinstance(out, str) else hx(out)}; FENTRYR={getattr(f, 'fentry', None)}; "
          f"EEPMAT sel={getattr(f, 'eepsel', None)}; Writ={C.writ(h)}; code==stock {h.code_flash() == C.stock()}")
    return True


if __name__ == "__main__":
    c = sys.argv[1]
    r = {"diag": cmd_diag, "guard": cmd_guard, "guardcut": lambda: cmd_guardcut(float(sys.argv[2]) if len(sys.argv) > 2 else 0.2),
         "ffcut": lambda: cmd_ffcut(float(sys.argv[2])), "pim": cmd_pim}[c]()
    sys.exit(0 if r else 1)
