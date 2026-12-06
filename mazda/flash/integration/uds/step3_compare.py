"""
Step 3 / 4 checks on replays of a FLASHED image (cmp3.py logic, plus pass/fail):
  python3 step3_compare.py patched DIR TAG   -> r_TAG_* vs r_auth3_* (same bytes as built) and vs r_stock_*
  python3 step3_compare.py stock   DIR TAG   -> r_TAG_* must equal r_stock_* in every TX frame
"""
import os
import pickle
import sys

import numpy as np

# SH2A_DATA: your drive pickles <drive>.pkl and the reference replays r_stock_<drive>.pkl (and r_auth3_<drive>.pkl
# of the image you built, for "patched") made with the same replay.py invocation as step3_replays.sh.
AC = os.environ.get("SH2A_DATA") or sys.exit("set SH2A_DATA to the directory with the drives and reference replays")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "sh2a_emu"))
import mazda_compare as mc  # noqa: E402

E = mc.SIGNALS[0x241]["LKAS_EFFECTIVE"]
DRIVES = ("stock29", "stock2a", "op279", "auth29b", "uds279")


def load(f):
    o = pickle.load(open(f, "rb"))
    return o, mc.emulated(o), o["ram"]


def faults(r):
    return r[0x19F4:0x19FA], r[0x1048:0x104A], r[0x11AC:0x11B0]


def tx_diff(a, b):
    n = 0
    for cid in set(a) | set(b):
        fa, fb = a.get(cid, []), b.get(cid, [])
        if len(fa) != len(fb):
            n += abs(len(fa) - len(fb))
        n += sum(1 for x, y in zip(fa, fb) if x[1] != y[1] or x[0] != y[0])
    return n


def hold(em, a_, b_):
    fr = em[0x241]
    t = np.array([x[0] for x in fr]); e = np.array([E(x[1]) for x in fr])
    m = (t >= a_) & (t < b_)
    return float(np.median(e[m]))


def main(mode, d, tag):
    ok = True
    for drive in DRIVES:
        f = os.path.join(d, f"r_{tag}_{drive}.pkl")
        o, em, r = load(f)
        ntx = sum(len(v) for v in em.values())
        fw = faults(r)
        zero = all(not any(x) for x in fw)
        ref_name = "auth3" if mode == "patched" else "stock"
        _, emr, rr = load(os.path.join(AC, f"r_{ref_name}_{drive}.pkl"))
        dref = tx_diff(em, emr)
        _, ems, _ = load(os.path.join(AC, f"r_stock_{drive}.pkl"))
        dst = tx_diff(em, ems)
        ram_same = bytes(r) == bytes(rr)
        line = (f"{drive:8s} TX frames {ntx:6d}  vs r_{ref_name}: {dref} differ, end RAM identical {ram_same}  "
                f"vs r_stock: {dst} differ  fault words zero {zero}")
        if not zero or dref != 0:
            ok = False
        if mode == "patched" and drive in ("stock29", "stock2a", "op279") and dst != 0:
            ok = False
        if drive == "uds279":
            for x in em.get(0x738, []):
                pass
            resp = b"".join(x[1] for x in em.get(0x738, []))
            pn = b"KSD5-3210X-Z-00" if mode == "patched" else b"KSD5-3210X-C-00"
            got = pn in resp.replace(b"\x21", b"").replace(b"\x22", b"") or _iso_has(em.get(0x738, []), pn)
            line += f"  F188 contains {pn.decode()}: {got}"
            ok &= got
        if drive == "auth29b":
            fr = em[0x241]; e = np.array([E(x[1]) for x in fr]); t = np.array([x[0] for x in fr])
            hi = {lab: hold(em, a_, b_) for lab, (a_, b_) in {"1650": (67.5, 69), "-1650": (74.5, 76), "1980": (95, 96)}.items()}
            line += f"  eff {e.min():.0f}..{e.max():.0f}  holds {hi}"
            if mode == "patched":
                ok &= abs(hi["1650"] - 1116) <= 8 and abs(hi["-1650"] + 1116) <= 8
            else:
                ok &= abs(abs(hi["1650"]) - 620) <= 8
        print(line)
    print("STEP PASS" if ok else "STEP FAIL")
    return 0 if ok else 1


def _iso_has(frames, pn):
    """Reassemble ISO-TP payloads from 0x738 frames and look for pn."""
    buf = b""
    for _, d in frames:
        if d[0] >> 4 == 1:
            buf = bytes(d[2:8])
        elif d[0] >> 4 == 2:
            buf += bytes(d[1:8])
        if pn in buf:
            return True
    return False


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:4]))
