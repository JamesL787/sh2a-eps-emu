"""
Review M4 on the real KJ01 boot (emulator): an application that is valid by its marker words but crash-loops
(constructed as in constructed.py: stock with 0x50000-0x57FFF erased, 0x5FFFE = B7C8, flag
block blank, so no Writ). The tester spams `02 10 02` on 0x730 into the external-watchdog reset loop (no power
cycle), reaches the programming session and runs a full flash to the patched image with the fixed flasher and
driver (which takes the M1 guard path: valid words over damaged content).
  python3 review_m4.py [--attempts 10] [--period 0.002]
"""
import argparse
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402
import campaign as K  # noqa: E402
from step6_recovery import REQ, safe_power_cycle  # noqa: E402


def crash_state():
    src = C.stock()
    img = bytearray(src)
    img[0x50000:0x58000] = b"\xff" * 0x8000
    eep = bytearray(open(C.DATAFLASH, "rb").read())
    eep[0x6000:0x6800] = b"\xff" * 0x800
    return bytes(img), bytes(eep)


def harness(stub=True):
    img, eep = crash_state()
    kw = {} if stub else {"lock_bits": C.lock_bits("unlocked")}
    return C.harness(img, stub=stub, eeprom=eep, companion=False, **kw)


def resets(h):
    return [e[0] for e in h.events if e[1] in ("power_on", "reset")]


def window_after_reset(step=0.0005, upto=0.030):
    """One 02 10 02 at each offset after a power-on (fresh power cycle each). -> answered offsets (ms)."""
    h = harness()
    h.run_for(0.3)
    tp = h.transport()
    hit = []
    for i in range(int(upto / step)):
        d = i * step
        safe_power_cycle(h)
        h.run_for(d)
        tp._q.clear()
        h.send(0x730, REQ)
        r = tp.recv(0.01)
        if r and r[1][:3] == b"\x06\x50\x02":
            hit.append(round(d * 1e3, 2))
    return hit


def spam_into_loop(period, phase, max_s=1.0):
    """Into the running reset loop (no power cycle): wait `phase`, then 02 10 02 every `period`."""
    h = harness()
    tp = h.transport()
    h.run_for(0.5 + phase)
    t0, n = h.now(), 0
    while h.now() - t0 < max_s:
        h.send(0x730, REQ); n += 1
        r = tp.recv(period)
        if r and r[1][:3] == b"\x06\x50\x02":
            last = max(t for t in resets(h) if t <= h.now())
            cycles = len([t for t in resets(h) if t >= t0])
            return True, round((h.now() - last) * 1e3, 2), n, cycles
    return False, None, n, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--attempts", type=int, default=10)
    ap.add_argument("--period", type=float, default=0.002)
    ap.add_argument("--periods", default="0.002,0.020")
    ap.add_argument("--skip-flash", action="store_true")
    a = ap.parse_args()
    t_wall = time.time()
    ok = True
    h = harness()
    h.run_for(2.0)
    rs = [e for e in h.events if e[1] == "reset"]
    per = (rs[-1][0] - rs[0][0]) / (len(rs) - 1) if len(rs) > 1 else None
    print(f"crash loop: {len(rs)} resets in 2 s, period {per * 1e3:.1f} ms, causes {sorted({e[2][:40] for e in rs})}; "
          f"EPS TX {sorted({hex(i) for _, i, _ in h.tx_log})}", flush=True)
    ok &= len(rs) >= 10
    w = window_after_reset()
    print(f"start-up window (single 02 10 02 at offset after power-on, 0.5 ms steps): {min(w) if w else None} .. "
          f"{max(w) if w else None} ms ({len(w)} offsets answered)", flush=True)
    rnd = random.Random(20261205)
    for period in (float(x) for x in a.periods.split(",")):
        res = [spam_into_loop(period, rnd.uniform(0, per)) for _ in range(a.attempts)]
        hits = [x for x in res if x[0]]
        print(f"reset loop, period {period * 1e3:.0f} ms, random phase over one {per * 1e3:.1f} ms cycle: "
              f"{len(hits)}/{len(res)} entered; answer {sorted(x[1] for x in hits)} ms after the reset; "
              f"frames {[x[2] for x in res]}; reset cycles used {[x[3] for x in hits]}", flush=True)
        if period <= 0.002:
            ok &= len(hits) == len(res)
    if not a.skip_flash:
        h = harness(stub=False)
        h.run_for(0.7)
        tr = C.EmuTransport(h)
        lines = []
        got = C.U.recover(tr, timeout_s=5.0, log_sink=lines.append)
        print("recover():", got, lines[-1] if lines else "", flush=True)
        h.use_companion = True
        err, log = K.run_flasher(h, tr, C.stock(), C.patched(), C.real_driver_vbf(), True, C.U, recovered=True)
        fin = C.sha(h.code_flash())
        print("full flash after recovery:", err or "ok", "| sha == patched:", fin == C.PATCHED_SHA, "| Writ", C.writ(h))
        for l in log:
            if "M1" in l or "resume" in l:
                print("   ", l.strip()[:160])
        ok &= bool(got) and err is None and fin == C.PATCHED_SHA and not C.writ(h)
    print(f"wall {time.time() - t_wall:.0f} s")
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
