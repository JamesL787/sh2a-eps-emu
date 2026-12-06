"""
Reference run (stock -> patched) that records the emulated time of every UDS request/response, of every
data-flash command and of every code-flash erase/program, so the interruption campaign can aim its power cuts.
  python3 timeline.py --driver real|stub [--timing typ|max]  -> work/timeline_<driver>_<timing>.json
"""
import argparse
import json
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402
import stub_demo  # noqa: E402  (df_ops)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--driver", choices=("stub", "real"), default="real")
    ap.add_argument("--timing", default="typ")
    a = ap.parse_args(argv)
    st, pa = C.stock(), C.patched()
    drv = C.stub_vbf() if a.driver == "stub" else C.real_driver_vbf()
    kw = {} if a.driver == "stub" else {"lock_bits": C.lock_bits("unlocked")}
    h = C.harness(st, stub=(a.driver == "stub"), timing=a.timing, **kw)
    df = []
    rom_events = []

    class T(C.EmuTransport):
        def send(self, arb_id, data):
            if bytes(data[:3]) == b"\x02\x11\x01":
                for t, op, ad in stub_demo.df_ops(h, 0):
                    df.append((None if t is None else h._t_base + t / C.M.F, op.split(" (")[0][:40], ad))
                rom_events.extend(h.rom.events)
            super().send(arb_id, data)

    log = []
    C.U.EpsFlasher  # noqa
    tr = T(h)
    h.run_for(1.5)
    f = C.U.EpsFlasher(tr, log_sink=log.append, allow_test_driver=True)
    f.flash(C.app_vbf(st, pa), drv, st, st)
    req = []
    for l in log:
        m = re.match(r"\s*([\d.]+) (REQ|RSP) (.*)", l)
        if m:
            req.append((float(m.group(1)), m.group(2), m.group(3)[:40]))
    out = {"requests": req, "df_ops": df, "rom_events": [e for e in rom_events if e[1] in
                                                          ("erase_start", "erase_done", "stub_erase")]
           + [e for e in rom_events if e[1] in ("program_start",)][:3] + [e for e in rom_events if e[1] == "program_done"][-3:],
           "end": h.now()}
    p = os.path.join(C.WORK, f"timeline_{a.driver}_{a.timing}.json")
    json.dump(out, open(p, "w"), indent=0)
    for x in df:
        print("df", x)
    for e in out["rom_events"]:
        print("rom", e)
    print("written", p)


if __name__ == "__main__":
    main()
