"""
Step 6: recovery drill on the real KJ01 boot (emulator). The ECU holds an application whose validity words are
intact but whose entry (0x5D0F8, called through the pointer at 0x20000 [read: boot 0x3F28-0x3F38]) is `bra .`, so it
hangs and the watchdogs reset it forever. Measures the start-up window and shows recover() + a full reflash.
  python3 step6_recovery.py [--driver stub|real]
"""
import argparse
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402

REQ = bytes([0x02, 0x10, 0x02, 0, 0, 0, 0, 0])


def crash_image():
    img = bytearray(C.stock())
    img[0x5D0F8:0x5D0FC] = bytes.fromhex("AFFE0009")        # bra . ; nop
    return bytes(img)


def safe_power_cycle(h, off_s=0.05):
    """Power cycle at the next instant no data-flash command is running (the harness does not model a cut inside
    one; the boot and the app both use data flash right after reset)."""
    while h.b is not None and h.b.m.fcu.busy_until is not None:
        h.run_for(0.0002)
    h.power_cycle(off_s=off_s, why="window probe")


def window_probe(img, offsets, reset_kind="power"):
    """One 02 10 02 at each offset after power-on (fresh power cycle per offset). -> {offset_ms: answered}"""
    h = C.harness(img, stub=True, companion=(img == C.stock()))
    tp = h.transport()
    out = {}
    for d in offsets:
        safe_power_cycle(h)
        t0 = h.now()
        h.run_for(d)
        tp._q.clear()
        h.send(0x730, REQ)
        r = tp.recv(0.01)
        out[round(d * 1e3, 2)] = bool(r and r[1][:3] == b"\x06\x50\x02")
    return out


def spam_hit(img, period, phase, max_s=1.5, power=True):
    """Spam 02 10 02 every `period` starting at `phase` after a power cycle (power=True) or into the running reset
    loop (power=False). -> (hit, ms after the last reset, frames sent)"""
    h = C.harness(img, stub=True, companion=False)
    tp = h.transport()
    if power:
        # The first boot on the UART dump's data flash erases the flag block 0x6000-0x67FF (its content is the
        # undefined read of erased cells) for ~70 ms before anything answers; a unit only does that once.
        h.run_for(0.3)
        safe_power_cycle(h)
    else:
        h.run_for(0.3)
    t0 = h.now()
    h.run_for(phase)
    n = 0
    while h.now() - t0 < max_s:
        h.send(0x730, REQ); n += 1
        r = tp.recv(period)
        if r and r[1][:3] == b"\x06\x50\x02":
            last = max([e[0] for e in h.events if e[1] in ("power_on", "reset")])
            return True, round((h.now() - last) * 1e3, 2), n
    return False, None, n


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--driver", choices=("stub", "real"), default="stub")
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args(argv)
    img = crash_image()
    ok = True
    # 1. the crashing application: reset loop, never answers
    # companion=False for the crash image: the harness's companion-learning scratch boot does not finish on an
    # application that hangs at its entry (observed > 15 min wall); the hang happens before the companion matters.
    h = C.harness(img, stub=True, companion=False)
    h.run_for(2.0)
    resets = [e for e in h.events if e[1] in ("reset", "WDT_RESET", "EXT_WDT_RESET")]
    ids = {i for t, i, d in h.tx_log}
    print(f"crash image: {len([e for e in resets if e[1] == 'reset'])} resets in 2 s "
          f"({sorted(set(e[2][:40] for e in resets if e[1] != 'reset'))}); EPS TX ids {sorted(hex(i) for i in ids)}")
    ok &= len([e for e in resets if e[1] == "reset"]) >= 5
    # 2. window width after power-on (fine sweep)
    offs = [x / 1e4 for x in range(0, 300, 5 if a.quick else 2)]        # 0 .. 29.8 ms
    w = window_probe(img, offs)
    hit = [k for k, v in w.items() if v]
    print(f"start-up window after power-on (single 02 10 02 at offset): answered for offsets {min(hit) if hit else None}"
          f" .. {max(hit) if hit else None} ms ({len(hit)}/{len(w)} offsets); map: "
          + "".join("#" if v else "." for v in w.values()))
    w2 = window_probe(C.stock(), offs)
    hit2 = [k for k, v in w2.items() if v]
    print(f"same on the stock image (healthy app): {min(hit2) if hit2 else None} .. {max(hit2) if hit2 else None} ms; "
          f"identical map: {w == w2}")
    # 3. hit rate vs tester period, random phase, both from power-on and into the watchdog reset loop
    rnd = random.Random(1)
    for power in (True, False):
        for period in ((0.002, 0.010, 0.020) if a.quick else (0.001, 0.002, 0.005, 0.010, 0.015, 0.020, 0.030)):
            res = [spam_hit(img, period, rnd.uniform(0, period), max_s=0.6, power=power) for _ in range(3 if a.quick else 8)]
            hits = sum(1 for x in res if x[0])
            print(f"  {'power-on' if power else 'reset loop'}: period {period * 1e3:4.0f} ms: {hits}/{len(res)} entered "
                  f"(answer at {[x[1] for x in res if x[0]]} ms after reset)")
    # 4. recover() + full reflash to the patched target
    h = C.harness(img, stub=(a.driver == "stub"), companion=False,
                  **({} if a.driver == "stub" else {"lock_bits": C.lock_bits("unlocked")}))
    h.run_for(0.7)
    tr = C.EmuTransport(h)
    lines = []
    got = C.U.recover(tr, timeout_s=5.0, log_sink=lines.append)
    print("recover():", got, lines[-1] if lines else "")
    drv = C.stub_vbf() if a.driver == "stub" else C.real_driver_vbf()
    h.use_companion = True          # the reflashed target image boots normally after 11 01
    log = []
    f = C.U.EpsFlasher(tr, log_sink=log.append, allow_test_driver=True)
    err = None
    try:
        f.flash(C.app_vbf(C.stock(), C.patched()), drv, C.stock(), C.stock(), allow_resume=True, recovered=True,
                guard_driver_vbf=C.variant_vbf("flashdrv_guard"))
        f.check_after(f"KSD5-3210X-{C.TARGET_PN}-00", wait_s=5.0)
    except Exception as e:
        err = f"{type(e).__name__}: {e}"
    final = C.sha(h.code_flash())
    print("reflash after recovery:", err or "ok", "| sha", final[:16], "== patched:", final == C.PATCHED_SHA,
          "| Writ", C.writ(h), "|", [l for l in log if "resume" in l or "application reports" in l][:4])
    ok &= bool(got) and err is None and final == C.PATCHED_SHA and not C.writ(h)
    print("STEP PASS" if ok else "STEP FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
