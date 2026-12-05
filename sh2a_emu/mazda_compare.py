"""Score a mazda-cx5 replay against what the real EPS sent in the same log.

    python3 sh2a_emu/mazda_compare.py SEGMENT.pkl REPLAY_OUT.pkl [--from S] [--to S]

SEGMENT.pkl comes from rlog_extract.py, REPLAY_OUT.pkl from replay.py --out. Both are trusted pickles: only
load files you made. Each emulated frame is paired with the last logged frame of the same ID at or before it.
"""
import argparse, bisect, pickle

SIGNALS = {   # opendbc mazda_2017.dbc; raw counts
    0x241: {"LKAS_REQUEST": lambda b: ((b[0] & 0xF) << 8 | b[1]) - 2048,
            "LKAS_EFFECTIVE": lambda b: (b[4] << 2 | b[5] >> 6) * 4 - 2048,
            "STEER_ANGLE_RATE": lambda b: (b[2] << 8 | b[3]) - 32768,
            "status byte 6": lambda b: b[6]},
    0x240: {"STEER_TORQUE_SENSOR": lambda b: b[0] - 127,
            "SUPPLY_CURRENT": lambda b: b[1],
            "SENSOR1": lambda b: b[4] - 128,
            "STEER_TORQUE_MOTOR": lambda b: (((b[5] & 0x7F) << 9 | b[6] << 1 | b[7] >> 7) ^ 0x8000) - 0x8000},
    0x086: {"STEER_ANGLE": lambda b: (b[0] << 8 | b[1]) - 16000},
}
EXACT = ("status byte 6",)


def emulated(out):
    frames = {}
    for t, _, mb in out["tx"]:
        frames.setdefault(int.from_bytes(mb[0:2], "big") >> 2, []).append((t / out["F"] - out["boot"] + out["start"], bytes(mb[6:14])))
    return frames


def logged(seg):
    frames = {}
    for t, _, _, addr, data in seg["can0"]:
        if addr in SIGNALS: frames.setdefault(addr, []).append(((t - seg["t0"]) / 1e9, bytes(data)))
    return frames


def pair(emu, log, t_from, t_to):
    times = [t for t, _ in log]
    for t, data in emu:
        if not t_from <= t < t_to: continue
        i = bisect.bisect_right(times, t) - 1
        if i >= 0 and t - times[i] < 0.1: yield t, data, log[i][1]


def stats(pairs):
    n = len(pairs)
    me = sum(e for e, _ in pairs) / n; ml = sum(l for _, l in pairs) / n
    cov = sum((e - me) * (l - ml) for e, l in pairs); ve = sum((e - me) ** 2 for e, _ in pairs); vl = sum((l - ml) ** 2 for _, l in pairs)
    return {"n": n, "exact": sum(e == l for e, l in pairs) / n, "mean_abs_err": sum(abs(e - l) for e, l in pairs) / n,
            "corr": cov / (ve * vl) ** 0.5 if ve and vl else None, "log_span": (min(l for _, l in pairs), max(l for _, l in pairs))}


def compare(emu, log, t_from=0.0, t_to=float("inf")):
    """emu, log: {addr: [(seconds, data)]} from emulated() and logged()."""
    result = {}
    for addr, signals in SIGNALS.items():
        rows = list(pair(emu.get(addr, []), log.get(addr, []), t_from, t_to))
        for name, fn in signals.items():
            if rows: result[(addr, name)] = stats([(fn(e), fn(l)) for _, e, l in rows])
    return result


def transitions(frames, fn):
    last = None
    for t, data in frames:
        v = fn(data)
        if v != last: yield t, v
        last = v


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("segment"); ap.add_argument("replay")
    ap.add_argument("--from", dest="t_from", type=float, default=0.0); ap.add_argument("--to", dest="t_to", type=float, default=float("inf"))
    a = ap.parse_args()
    with open(a.segment, "rb") as f: seg = pickle.load(f)
    with open(a.replay, "rb") as f: out = pickle.load(f)
    print(f"{'signal':32} {'frames':>7} {'exact':>7} {'|err|':>8} {'corr':>6}  logged range")
    emu, log = emulated(out), logged(seg)
    for (addr, name), s in compare(emu, log, a.t_from, a.t_to).items():
        corr = "" if s["corr"] is None or name in EXACT else f"{s['corr']:.3f}"
        print(f"0x{addr:03X} {name:26} {s['n']:7d} {s['exact']:7.1%} {s['mean_abs_err']:8.2f} {corr:>6}  {s['log_span'][0]}..{s['log_span'][1]}")
    fn = SIGNALS[0x241]["status byte 6"]
    for label, frames in (("logged", log.get(0x241, [])), ("emulated", emu.get(0x241, []))):
        steps = [(t, v) for t, v in transitions(frames, fn) if a.t_from <= t < a.t_to]
        print(f"0x241 status byte 6, {label}: " + " ".join(f"{t:.2f}s={v:02X}" for t, v in steps[:16]) + (" ..." if len(steps) > 16 else ""))


if __name__ == "__main__":
    main()
