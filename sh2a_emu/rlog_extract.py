"""M4: extract what the EPS replay needs from an openpilot rlog segment (run with the openpilot venv python).

Usage: <venv python> rlog_extract.py SEG_DIR_OR_RLOG OUT.pkl
       <venv python> rlog_extract.py --summary ROUTE_GLOB...  (engagement / lateral-activity summary per segment)
Output pickle dict:
  can0    : [(t_event_ns, k, n, addr, bytes)]   bus 0 frames (panda src 0) in event order; k = index of the frame among
            the src-0 frames of that `can` event, n = their count (for in-batch time interpolation)
  echo128 : [(t_event_ns, k, n, addr, bytes)]   panda TX echoes of bus-0 sends (src 128), for TX-time estimation only
  sendcan0: [(t_event_ns, addr, bytes)]          openpilot sends to bus 0 (sendcan src 0)
  carState: [(t, steeringAngleDeg, steeringRateDeg, steeringTorque, steeringTorqueEps, vEgo, steerFaultTemporary,
              steerFaultPermanent, steeringPressed)]
  carControl: [(t, latActive, enabled)]
  vbat    : [(t, volts)]                         the panda's measured vehicle supply (pandaStates[0].voltage)
  t0      : first logMonoTime of the segment
  bus     : [(t_event_ns, pos, N, src, addr)]       (M4B) every src-0 and src-128 frame with its position pos among ALL N
            frames of its `can` event: the panda queues RX frames and TX echoes in bus-completion order, so pos gives
            the bus order of openpilot's sends relative to the EPS's own frames inside a batch
"""
import sys, os, glob, pickle
from pathlib import Path
sys.path.insert(0, os.environ.get("OPENPILOT_DIR", "."))     # checkout providing `cereal`
from cereal import log
import capnp
import zstandard as zstd


def events(seg):
    path = Path(seg)
    if path.is_dir(): path /= "rlog.zst"
    with path.open("rb") as source, zstd.ZstdDecompressor().stream_reader(source) as stream:
        data = stream.read()
    return log.Event.read_multiple_bytes(data)


def known_events(seg):
    for event in events(seg):
        try:
            kind = event.which()
        except capnp.KjException:
            # A fork or newer schema can add unrelated event types to the union.
            continue
        yield event, kind


def extract(seg):
    out = {"can0": [], "echo128": [], "sendcan0": [], "carState": [], "carControl": [], "vbat": [], "t0": None, "bus": []}
    for e, w in known_events(seg):
        t = e.logMonoTime
        if out["t0"] is None: out["t0"] = t
        if w == "can":
            c0 = [c for c in e.can if c.src == 0]; c128 = [c for c in e.can if c.src == 128]
            for k, c in enumerate(c0): out["can0"].append((t, k, len(c0), c.address, bytes(c.dat)))
            for k, c in enumerate(c128): out["echo128"].append((t, k, len(c128), c.address, bytes(c.dat)))
            N = len(e.can)
            for pos, c in enumerate(e.can):
                if c.src in (0, 128): out["bus"].append((t, pos, N, c.src, c.address))
        elif w == "sendcan":
            for c in e.sendcan:
                if c.src == 0: out["sendcan0"].append((t, c.address, bytes(c.dat)))
        elif w == "carState":
            cs = e.carState
            out["carState"].append((t, cs.steeringAngleDeg, cs.steeringRateDeg, cs.steeringTorque, cs.steeringTorqueEps,
                                    cs.vEgo, cs.steerFaultTemporary, cs.steerFaultPermanent, cs.steeringPressed))
        elif w == "carControl":
            cc = e.carControl
            out["carControl"].append((t, cc.latActive, cc.enabled))
        elif w == "pandaStates" and len(e.pandaStates):
            out["vbat"].append((t, e.pandaStates[0].voltage / 1000.0))
    return out


def summary(seg):
    lat = n = 0; angs = []; e4 = []
    for e, w in known_events(seg):
        if w == "carControl":
            n += 1; lat += e.carControl.latActive
        elif w == "carState":
            angs.append(e.carState.steeringAngleDeg)
        elif w == "sendcan":
            for c in e.sendcan:
                if c.src == 0 and c.address == 0xE4:
                    v = int.from_bytes(bytes(c.dat)[0:2], "big"); e4.append(v - 65536 if v > 32767 else v)
    import statistics as st
    return (lat / max(n, 1), st.pstdev(angs) if angs else 0, max(map(abs, angs)) if angs else 0,
            st.pstdev(e4) if e4 else 0, max(map(abs, e4)) if e4 else 0)


if __name__ == "__main__":
    if sys.argv[1] == "--summary":
        segs = sorted(sum((glob.glob(g) for g in sys.argv[2:]), []), key=lambda s: (s.rsplit("--", 1)[0], int(s.rsplit("--", 1)[1])))
        for s in segs:
            try: r = summary(s)
            except Exception as ex: print(s, "ERR", ex); continue
            print(f"{os.path.basename(s):32s} latActive={r[0]:.2f} angle_sd={r[1]:6.1f} angle_max={r[2]:6.1f} e4_sd={r[3]:7.1f} e4_max={r[4]:6d}", flush=True)
    else:
        pickle.dump(extract(sys.argv[1]), open(sys.argv[2], "wb"))
