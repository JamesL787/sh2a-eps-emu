"""
Double fault, emulated end to end: session 1 is cut during the guard-block erase (indeterminate policy P), session 2
(resume, Writ still set from session 1) is cut at dt after its first FF00 frame. Its FF00 first erases the flag block
(Writ is not blank) and only then erases the guard. dt is swept to land in that Writ-less window.
  python3 double_fault.py [--policy keep|erased|zero]
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402
import campaign as K  # noqa: E402


def run(policy, dt):
    src, tgt = C.stock(), C.patched()
    drv = C.real_driver_vbf()
    h = C.harness(src, stub=False, indeterminate=policy, lock_bits=C.lock_bits("unlocked"))
    h.run_for(1.5)
    h.schedule_power_cycle(6.9244, off_s=0.2)          # mid guard erase (timeline_real_typ: erase 6.7249-7.1249)
    K.run_flasher(h, K.FaultTr(h), src, tgt, drv, False, C.U)
    h.run_for(0.5)
    s1 = K.snapshot(h, src, tgt)
    err2, _ = K.run_flasher(h, K.FaultTr(h, dict(kind="resume_cut", at="first FF00", dt=dt)), src, tgt, drv, True, C.U)
    if err2 and K.DF_WINDOW_ERR in err2:
        return f"dt={dt * 1e3:5.1f} ms: cut inside a data-flash command (not modelled)"
    s2 = K.snapshot(h, src, tgt)
    st, pn, _, _ = K.who_runs(h)
    crit = st == "app" and s2["blocks"] not in ("SSS", "TTT")
    err3, _ = K.run_flasher(h, C.EmuTransport(h), src, tgt, drv, True, C.U)
    ok = h.code_flash() == tgt and not C.writ(h)
    return (f"dt={dt * 1e3:5.1f} ms: after cut1 {s1['blocks']} Writ={int(s1['writ'])}; after cut2 {s2['blocks']} "
            f"Writ={int(s2['writ'])} 5FFFE={s2['w5FFFE']} -> runs {st} {pn} {'CRITICAL ' if crit else ''}"
            f"reflash -> target {ok} {err3 or ''}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default="keep")
    ap.add_argument("--dt", default="0.0005,0.0730,0.0740,0.0750,0.0760,0.0770,0.0790")
    a = ap.parse_args()
    for dt in (float(x) for x in a.dt.split(",")):
        print(run(a.policy, dt), flush=True)
