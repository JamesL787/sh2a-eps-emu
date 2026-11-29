"""M4B: bus-time estimation for replay (which instants the real EPS saw / did things), independent of telemetry values.

Why it matters (FACT, timeline_probe.py on the CleanPTM image): R5 in 0x6A3 is sampled by the telemetry cave 0x4F9CC,
which runs in the 4 ms background loop ~65 us BEFORE the 0xE4 handler FUN_1CDD4 (polls mailbox 20) and ~150 us before
FUN_1EA8C (copies the latch into the LKAS record). The 500 Hz law reads the record. So the R5 in snapshot k is the map of
the 0xE4 frame that was in the mailbox at the PREVIOUS background poll, 3.935 ms before the snapshot. The 1 kHz ISR phase
does not enter (a law tick always falls between the previous copy and the snapshot). An 0xE4 frame arriving within a
fraction of a ms of a poll therefore decides which command a record shows, so the replay must place both
  (a) the EPS background-loop phase (log time of each snapshot), and
  (b) each 0xE4 bus time
to sub-ms accuracy. M4 used the batch-interpolated frame times for (a) implicitly (boot-determined phase, not aligned at
all) and sendcan + 0.5 ms for (b).

Estimators (log time = logMonoTime - seg_t0, seconds; "read time" = logMonoTime of the `can` event = the panda read):
  * Snapshot grid from 0x1AB (sent 5 us after the snapshot, 2nd on the bus after 0x6A3 when the bus is idle, 1st when it
    is busy): period b from a least-squares fit of the batch-interpolated times (M4 estimator; the drift EPS vs comma
    clock is +18..+25 ppm and is kept). Offset: the batch-interpolated fit is BIASED by up to ~1.7 ms because the
    panda reads are phase-locked to the EPS traffic for long stretches (e.g. seg 33: 0x6A3 is the first frame of its
    batch 64 % of the time). Every frame was on the bus after the previous read and before its own read, so the
    offset is bounded: a in (a_lo, a_hi] with a_lo = p99.5 of (prev_read - b*i), a_hi = p0.5 of (read - b*i)
    (percentiles for the read-latency jitter). The estimate is clamp(a_fit, a_lo, a_hi).
  * 0xE4 bus time: openpilot's sendcan time + C_E4, C_E4 = the smallest observed (echo read time - sendcan time) in the
    segment (0.89-0.90 ms on be 11/33/39), i.e. the fastest observed send-to-readback, expressed in read time like the
    snapshot grid. Other bus frames keep the M4 batch interpolation (their timing does not reach R5).
"""
import statistics as st


def _pc(xs, p):
    xs = sorted(xs); return xs[min(len(xs) - 1, max(0, int(p / 100 * len(xs))))]


def seg_t0(d): return d["can0"][0][0]


def read_times(d):
    t0 = seg_t0(d)
    bt = sorted(set((t - t0) / 1e9 for t, *_ in d["bus"]))
    return bt, {bt[i]: bt[i - 1] for i in range(1, len(bt))}


def fit_grid(ts, per):
    idx = [round((x - ts[0]) / per) for x in ts]
    mi = st.mean(idx); mt = st.mean(ts)
    b = sum((i - mi) * (x - mt) for i, x in zip(idx, ts)) / sum((i - mi) ** 2 for i in idx)
    return mt - b * mi, b, idx


def snapshot_grid(d, t_lo=-1e9, t_hi=1e9, cid=0x1AB, per=0.02):
    """Returns dict(a, b, a_fit, a_lo, a_hi): 0x1AB bus time of occurrence i ~= a + b*i (log time, read coordinates)."""
    if "bus" not in d: raise SystemExit("segment pickle lacks the 'bus' key: re-extract with rlog_extract.py (M4B)")
    t0 = seg_t0(d); _, prevb = read_times(d)
    fr = [((t - t0) / 1e9, k, n) for t, k, n, a, b in d["can0"] if a == cid]
    a, b, idx = fit_grid([tb - 0.01 + 0.01 * (k + 1) / n for tb, k, n in fr], per)
    lo = [prevb[tb] - b * i for (tb, k, n), i in zip(fr, idx) if tb in prevb and t_lo <= tb < t_hi]
    hi = [tb - b * i for (tb, k, n), i in zip(fr, idx) if t_lo <= tb < t_hi]
    a_lo, a_hi = _pc(lo, 99.5), _pc(hi, 0.5)
    # bring the fit offset into the same period as the envelope before clamping
    a_fit = a + b * round((a_lo - a) / b)
    if a_hi >= a_lo: est = min(max(a_fit, a_lo), a_hi)
    else: est = (a_lo + a_hi) / 2            # bounds cross by the read jitter: take the middle
    return {"a": est, "b": b, "a_fit": a_fit, "a_lo": a_lo, "a_hi": a_hi, "n": len(fr)}


def e4_latency(d):
    """Minimum (echo read time - sendcan time) over all 0xE4 sends of the segment (seconds)."""
    t0 = seg_t0(d)
    s = [((t - t0) / 1e9, b) for t, a, b in d["sendcan0"] if a == 0xE4]
    e = [((t - t0) / 1e9, b) for t, k, n, a, b in d["echo128"] if a == 0xE4]
    j = 0; used = set(); lat = []
    for ts, b in s:
        while j < len(e) and e[j][0] < ts: j += 1
        for jj in range(j, min(j + 6, len(e))):
            if jj in used: continue
            if e[jj][0] - ts > 0.03: break
            if e[jj][1] == b: used.add(jj); lat.append(e[jj][0] - ts); break
    return min(lat), len(lat), len(s)
