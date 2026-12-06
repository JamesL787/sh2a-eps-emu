"""
Step 2a: the same EpsFlasher session against boot_model.BootModel and against the real KJ01 boot in the emulator.
Prints, per request kind, the response sequence and the time from request to final response on both sides.
  python3 step2_compare.py [--driver stub|real]
"""
import argparse
import collections
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402
import boot_model  # noqa: E402


def transactions(lines):
    out, cur = [], None
    for l in lines:
        m = re.match(r"\s*([\d.]+) (REQ|RSP) (.*)", l)
        if not m:
            continue
        t, kind, rest = float(m.group(1)), m.group(2), m.group(3)
        if kind == "REQ":
            cur = {"t": t, "req": rest, "rsp": []}
            out.append(cur)
        elif cur is not None:
            cur["rsp"].append((t, rest))
    return out


def key(req):
    b = req.split(" ...")[0].split()
    sid = b[0]
    if sid == "31":
        return "31 01 " + " ".join(b[2:4])
    if sid in ("22", "27", "10", "11"):
        return " ".join(b[:3]) if sid == "22" else " ".join(b[:2])
    return sid


def summarize(tx):
    g = collections.OrderedDict()
    for x in tx:
        k = key(x["req"])
        shape = " | ".join(re.sub(r"(RSP )?", "", r[1])[:23] for r in x["rsp"])
        dur = (x["rsp"][-1][0] - x["t"]) if x["rsp"] else None
        g.setdefault(k, []).append((shape, dur))
    return g


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--driver", choices=("stub", "real"), default="stub")
    a = ap.parse_args(argv)
    st, pa = C.stock(), C.patched()
    drv = C.stub_vbf() if a.driver == "stub" else C.real_driver_vbf()
    vbf = C.app_vbf(st, pa)
    # model
    ml = []
    m = boot_model.BootModel(st)
    m.advance(1.5)
    f = C.U.EpsFlasher(m, log_sink=ml.append, allow_test_driver=True)
    f.flash(vbf, drv, st, st)
    # emulator
    el = []
    h = C.harness(st, stub=(a.driver == "stub"), **({} if a.driver == "stub" else {"lock_bits": C.lock_bits("unlocked")}))
    C.flash(h, st, pa, drv, log=el.append)
    gm, ge = summarize(transactions(ml)), summarize(transactions(el))
    print(f"model total {m.now():.2f} s, emulator total {h.now():.2f} s")
    print(f"{'request':16s} {'n':>4s}  {'model responses':40s} {'model s (min/max)':>18s}  {'real boot responses':40s} {'real s (min/max)':>18s}")
    for k in list(dict.fromkeys(list(gm) + list(ge))):
        rm, re_ = gm.get(k, []), ge.get(k, [])
        def fmt(r):
            shapes = collections.Counter(s for s, d in r)
            ds = [d for s, d in r if d is not None]
            return ("; ".join(f"{s}" + (f" x{n}" if n > 1 else "") for s, n in shapes.most_common(2)),
                    f"{min(ds):.4f}/{max(ds):.4f}" if ds else "-")
        sm, dm = fmt(rm)
        se, de = fmt(re_)
        flag = "" if sm == se else "  <-- responses differ"
        print(f"{k:16s} {len(re_):4d}  {sm[:40]:40s} {dm:>18s}  {se[:40]:40s} {de:>18s}{flag}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
