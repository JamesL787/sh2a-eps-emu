"""Replay an extracted openpilot drive into the emulated EPS (see rlog_extract.py).

Virtual time: the EPS boots from reset at virtual t=0; log time t_log maps to t_virt = BOOT + (t_log - t_start).
Clarity frames (CAN0 reception, periph.CANChannel.inject_rx):
  * bus-0 frames from the panda log (`can` src 0) minus everything the EPS itself transmits (IDs of the EPS's
    transmit mailboxes: 0x14A 0x18F 0x1AB 0x551 0x6A0-0x6A3 0x621-0x623 0x722 0x723 0x726 0x728 0x18DAF130);
    time = event time - BATCH + BATCH*(k+1)/n for the k-th of the n src-0 frames of a `can` event (panda batches
    are ~10 ms; order inside a batch is the bus order);
  * openpilot's bus-0 sends (`sendcan` src 0: 0xE4, 0x1FA, 0x200, 0x30C, 0x33D), time = sendcan time + TX_LAT.
    src 128 (TX echoes) and the camera's own 0xE4 (src 2, blocked by openpilot) are never injected.
Captured: every EPS transmission (mailbox, data, virtual time).

M4B (default `--timing m4b`, see timing.py): the virtual-time mapping is t_virt = V0 + (t_log - t_start) * K, with K the
real EPS clock rate vs the log clock (from the 0x1AB period) and V0 chosen so that the emulated 0x1AB bus time lands on
the real one (envelope-bounded estimate), i.e. the emulated background loop (which both polls 0xE4 and samples the
telemetry) runs at the real loop's phase. openpilot's sends are injected at sendcan time + C_E4 (min observed
send-to-echo-read latency). `--timing m4` reproduces the M4 mapping (V0 = BOOT, K = 1, sendcan + TX_LAT).
Mazda uses the recorded bus-0 frames and transmit echoes in batch order, with a linear clock mapping.
Usage: python3 replay.py replay_data/be_33.pkl --start 0 --dur 10 [--boot 1.0] [--out res.pkl]
"""
import os, sys, time, pickle, argparse, bisect, collections, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import boot, periph, sensors, timing

H = os.path.dirname(os.path.abspath(__file__))
import paths
IMG_PTM = None        # default image: env SH2A_IMAGE
EPS_TX_IDS = {0x14A, 0x18F, 0x1AB, 0x551, 0x6A0, 0x6A1, 0x6A2, 0x6A3, 0x621, 0x622, 0x623, 0x722, 0x723, 0x726, 0x728}
MAZDA_EPS_TX_IDS = {0x086, 0x240, 0x241}  # CAN0 application TX mailboxes 49–51
BATCH = 10e-3          # panda->pandad USB batch period (measured median 10.03 ms)
TX_LAT = 0.5e-3        # sendcan publish -> bus (bounded by the echo: min observed sendcan->echo-batch latency 0.9 ms)
F = periph.F_SYS
QA_REQ_EVERY = 4       # placeholder: partner requests a self-test (low nibble H'F) every 4th frame (firmware limit: <=7)


def seg_t0(d):
    """Segment time origin: the first bus-0 `can` event (the extract's t0 is the first event of any kind, which can be
    an initData stamp from another clock)."""
    return d["can0"][0][0]


class TimeMap:
    """t_virt = V0 + (t_log - start) * K  (seconds)."""
    def __init__(self, start, V0, K=1.0): self.start, self.V0, self.K = start, V0, K
    def virt(self, tl): return self.V0 + (tl - self.start) * self.K
    def log(self, tv): return self.start + (tv - self.V0) / self.K


def build_frames(d, t_start, t_end, boot_s, tmap=None, tx_lat=None):
    out = []
    t0 = seg_t0(d)
    tmap = tmap or TimeMap(t_start, boot_s)
    tx_lat = TX_LAT if tx_lat is None else tx_lat
    for t, k, n, a, b in d["can0"]:
        if a in EPS_TX_IDS: continue
        tl = (t - t0) / 1e9 - BATCH + BATCH * (k + 1) / n
        if not (t_start <= tl < t_end): continue
        out.append((int(tmap.virt(tl) * F), a, a > 0x7FF, False, b, "can0"))
    for t, a, b in d["sendcan0"]:
        tl = (t - t0) / 1e9 + tx_lat
        if not (t_start <= tl < t_end): continue
        out.append((int(tmap.virt(tl) * F), a, a > 0x7FF, False, b, "sendcan0"))
    out.sort(key=lambda f: f[0])
    return out


def _logged_bus_zero(d):
    streams = {0: iter(d["can0"]), 128: iter(d.get("echo128", ()))}
    if not d.get("bus"):
        for src, stream in streams.items():
            for t, k, n, addr, data in stream:
                yield t, k, n, addr, data, src
        return
    for t, pos, n, src, addr in d["bus"]:
        if src not in streams: continue
        frame = next(streams[src], None)
        if frame is None or (t, addr) != (frame[0], frame[3]):
            raise ValueError("CAN batch index does not match the recorded frames")
        yield t, pos, n, addr, frame[4], src
    if any(next(stream, None) is not None for stream in streams.values()):
        raise ValueError("CAN batch index is missing recorded frames")


def _mazda_log_frames(d):
    t0 = seg_t0(d)
    for t, k, n, addr, data, src in _logged_bus_zero(d):
        log_time = (t - t0) / 1e9 - BATCH + BATCH * (k + 1) / n
        yield log_time, addr, data, src


def build_mazda_frames(d, tmap, duration):
    frames = []
    for log_time, addr, data, src in _mazda_log_frames(d):
        if src == 0 and addr in MAZDA_EPS_TX_IDS: continue
        if tmap.start <= log_time < tmap.start + duration:
            tag = "can0" if src == 0 else "echo128"
            frames.append((int(tmap.virt(log_time) * F), addr, addr > 0x7FF, False, data, tag))
    frames.sort(key=lambda frame: frame[0])
    return frames


CAPTURE_GAP_MIN = 0.25                  # s without any bus-0 frame = a hole in the capture, not a silent bus
MAZDA_COUNTED_IDS = (0x242, 0x243)      # byte 0 high nibble counts, byte 7 = ~sum


def mazda_next_counted(data):
    """The next frame of a camera ID the firmware checks for a moving counter: +1 count, checksum - 1."""
    if len(data) != 8: return data
    count = ((data[0] >> 4) + 1) & 0xF
    step = count - (data[0] >> 4)
    return bytes([(count << 4) | (data[0] & 0xF)]) + data[1:7] + bytes([(data[7] - step) & 0xFF])


def fill_capture_gaps(frames, min_gap=CAPTURE_GAP_MIN, advance=None):
    """Bridge holes in the capture. The panda records nothing for about a second while openpilot takes over
    (every ID stops and resumes together, the EPS's own frames included), but the EPS kept receiving: its
    logged status shows no timeout. Each periodic ID is continued through the hole at its own period with its
    last data; advance = {addr: fn(data) -> next data} steps frames that carry a counter.
    Returns (frames, [(start_s, end_s, added)])."""
    advance = advance or {}
    holes = [(a[0], b[0]) for a, b in zip(frames, frames[1:]) if b[0] - a[0] > min_gap * F]
    if not holes: return frames, []
    by_id = collections.defaultdict(list)
    for f in frames: by_id[f[1]].append(f)
    times = {addr: [f[0] for f in fs] for addr, fs in by_id.items()}
    added, report = [], []
    for lo, hi in holes:
        n0 = len(added)
        for addr, fs in by_id.items():
            end = bisect.bisect_right(times[addr], lo)
            before = fs[max(0, end - 11):end]
            if len(before) < 3: continue
            period = timing._pc([b[0] - a[0] for a, b in zip(before, before[1:])], 50)
            if period <= 0 or period > 0.2 * F or lo - before[-1][0] > 3 * period: continue
            last = before[-1]; data = bytes(last[4]); t = last[0] + period; step = advance.get(addr)
            while t < hi - period // 2:
                if step: data = step(data)
                added.append((int(t), addr, last[2], last[3], data, "gapfill"))
                t += period
        report.append((lo / F, hi / F, len(added) - n0))
    out = frames + added
    out.sort(key=lambda frame: frame[0])
    return out, report


def mazda_sensor_series(d, smooth=True):
    """The saved EPS measurements drive the ADCs without entering CAN RX."""
    angle, torque = [], []
    for log_time, addr, data, src in _mazda_log_frames(d):
        if src != 0 or len(data) != 8:
            continue
        if addr == 0x086:
            raw = int.from_bytes(data[:2], "big")
            if raw < 0x7FFE:
                angle.append((log_time, (raw - 16000) / 10))
        elif addr == 0x240 and data[0] < 0xFE:
            # 0x240 byte 0 is (x * 10 + 0x7F00) >> 8 (0x23400): a floor, so a logged count c means x in
            # [25.6 c, 25.6 (c + 1)). The middle of that interval is unbiased.
            torque.append((log_time, data[0] - 127 + 0.5))
    if smooth:
        angle, torque = smooth_samples(angle), smooth_samples(torque)
    return tuple(sensors.Series(*zip(*sorted(samples))) if samples else None for samples in (angle, torque))


def mazda_battery(d, tmap):
    """callable(now) -> the panda's logged supply voltage (rlog_extract `vbat`), held at its starting value while
    the firmware boots; None if the log has none."""
    t0 = seg_t0(d)
    samples = sorted(((t - t0) / 1e9, v) for t, v in d.get("vbat", ()) if v > 0)
    if not samples: return None
    series = sensors.Series(*zip(*samples))
    return lambda now: series.at(max(tmap.start, tmap.log(now / F)))


def smooth_samples(samples, reach=3):
    """The log gives the sensor values at CAN resolution (0.1 deg, 1 torque count) with host batch timestamps.
    Interpolating that directly puts steps of 12 electrical degrees and rate spikes on the resolver. Timestamps
    are refitted to a straight line per uninterrupted run (the EPS sends at a fixed period), then the values
    pass a centred triangular window of +-reach samples, which adds no delay."""
    samples = sorted(samples)
    if len(samples) < 2 * reach + 2: return samples
    period = timing._pc([b[0] - a[0] for a, b in zip(samples, samples[1:])], 50)
    runs = [[samples[0]]]
    for sample in samples[1:]:
        if sample[0] - runs[-1][-1][0] > 3 * period: runs.append([])
        runs[-1].append(sample)
    return [point for run in runs for point in _smooth_run(run, reach)]


def _smooth_run(run, reach):
    n = len(run)
    times = [t for t, _ in run]; values = [v for _, v in run]
    if n > 2:
        mean_k = (n - 1) / 2; mean_t = sum(times) / n
        slope = sum((k - mean_k) * (t - mean_t) for k, t in enumerate(times)) / sum((k - mean_k) ** 2 for k in range(n))
        times = [mean_t + slope * (k - mean_k) for k in range(n)]
    out = []
    for k in range(n):
        r = min(reach, k, n - 1 - k)                  # symmetric at the ends of a run, so no bias there
        span = range(k - r, k + r + 1)
        out.append((times[k], sum((r + 1 - abs(j - k)) * values[j] for j in span) / (r + 1) ** 2))
    return out


def fix_mazda_sbi0_checksum(frame):
    # RX at 0x5CC2C checks the low bytes of all 13 words against 0xFF.
    # TX at 0x5CBD8..0x5CC16 puts the one's complement in the last word.
    frame[-1] = (frame[-1] & 0xFF00) | ((~sum(frame[:-1])) & 0xFF)


def setup_mazda_sbi0(machine, sens, *, echo_torque, fix_checksum):
    master = machine.sbi[0].master
    if echo_torque:
        def echo_torque_and_checksum(ms):
            frame = ms["data"]
            now = machine.now()
            for word, channel in ((10, 3), (11, 5)):
                frame[word] = (frame[word] & 0xFF00) | (sens.ad0(channel, now) >> 8)
            if fix_checksum:
                fix_mazda_sbi0_checksum(frame)

        master["on_frame"] = echo_torque_and_checksum
        echo_torque_and_checksum(master)
    elif fix_checksum:
        fix_mazda_sbi0_checksum(master["data"])
    machine._push_master()


D_1AB = 0.30e-3   # snapshot request -> 0x1AB end of frame on the bus: 0.40 ms if the bus is idle (0x6A3 8 B, then
                  # 0x1AB 3 B at 500 kbit/s), ~0.15-0.25 ms if busy (0x1AB wins arbitration over 0x6A0-0x6A3); midpoint


def align(b, d, a, tx):
    """M4B: run the boot without frames to BOOT-0.1 s, read the emulated 0x1AB phase, return the TimeMap aligning it
    to the real snapshot grid (timing.snapshot_grid). Deterministic: no frames exist before BOOT."""
    import timing
    g = timing.snapshot_grid(d, a.start - 10, a.start + a.dur + 10)
    pre = a.boot - 0.1
    r = b.run(10**12, int(pre * F))
    if r != "virtual-time budget reached": raise SystemExit("align: boot stopped: " + str(r))
    t1ab = [t / F for t, j, mb in tx if j == 34][-20:]
    if len(t1ab) < 5: raise SystemExit("align: no 0x1AB transmissions before BOOT")
    per = 0.02
    ref = t1ab[-1]
    phv = st_mean([x - per * round((x - ref) / per) for x in t1ab])   # emulated 0x1AB request time (one occurrence)
    K = per / g["b"]                                                     # virtual s per log s
    i0 = round((a.start - g["a"]) / g["b"]); T = g["a"] + g["b"] * i0   # a real 0x1AB bus time near t_start
    target = phv + D_1AB                                                  # an emulated 0x1AB bus time
    V0 = target - (T - a.start) * K
    V0 += per * __import__("math").ceil((a.boot - V0) / per)             # same phase, first one at/after BOOT
    lat, n_e4, n_s = timing.e4_latency(d)
    info = dict(g, V0=V0, K=K, emu_1ab_phase=phv, e4_lat=lat, e4_matched=n_e4, e4_sent=n_s)
    return TimeMap(a.start, V0, K), lat, info


def st_mean(xs): return sum(xs) / len(xs)


# STAND-IN (opt-in, --standin-supply). NOT a model of any input. Why it exists: the assist envelope 0xFFF877FC stays 0
# because 87904 (FUN_276FE) only ramps while 0xFFF8891A bit 0x0800 is set, and 8891A is the copy of the check word
# 0xFFF88934 that the power-up supply/FET sequence (main state word 0xFFF8892E, scheduler FUN_395AA/FUN_39688) only
# writes as 0x0BF9 in its run state 5 (FUN_39A28). The emulated sequence never leaves state 1 (FUN_39810 ->
# FUN_39F3A substate 1): it waits for partner status bit 0xFFF889B9.5 = SBI0 frame word 0 bit 5 to be 0 (and
# 0xFFF88634 bit 3 = 0), then commands the switches (88934 bits 3/4), waits for the feedback, and requires the switched
# supply AD1DR16 (0xFFF885A6 = AD1DR16 * 0x1E00 >> 16, V*256) to fall below 5.5 V (0x580) for 12 ticks, twice. The only
# partner frame we have is the steady-state one (word 0 = 0xFF, bit 5 set) and the circuit behaviour of AD1DR16 during
# the test is unknown, so the inputs that would walk this handshake cannot be determined from the data available.
# What it forces, once, at virtual BOOT - 0.05 s (before any replayed frame), copying the live SRAM dump 2026-06-01:
STANDIN_SUPPLY = {0xFFF8892E: (2, 0x0005), 0xFFF88930: (2, 0x0005), 0xFFF88932: (2, 0x0005),   # main state = 5 (run)
                  0xFFF899F4: (1, 0x06), 0xFFF899F5: (1, 0x07)}                                # sub-sequences: done
# Afterwards the firmware's own state-5 code runs unchanged: it keeps state 5 while 0xFFF8893A != 4, 0xFFF88949 != 1,
# 0xFFF8894A != 1 and the supply 0xFFF8896A >= 0x600 (6.0 V; the M2 constant AD1DR16 = 0x7C40 gives 14.56 V), and
# itself writes 88934 = 0x0BF9 every pass. Nothing else is written.


# STAND-IN (opt-in, --standin-angle). 0x18F/0x14A are only transmitted while 0xFFF872A6 == 1 (0x1DDC8). It is set
# once by FUN_201D8 (called from FUN_1F04C) when word 0xFFF889B0 bit 2 is set (emulated: yes, 0x4045 as live) and the
# resolver/partner cross-check state 0xFFF88510 == 2 (live 2, emulated 0). FUN_3477A only advances 88510 while the
# angle state 0xFFF872A0 == 4 (live 4, emulated 1) and the MCU count 0xFFF8884C matches the partner-reported values
# 0xFFF88854/56 (decoded from the SBI0 frame; live 0x0005/0x0002, emulated 0xFFEE/0xFFEE). The partner protocol behind
# those words is unknown, so: force 0xFFF872A6 = 1 once at BOOT - 0.05 s. Nothing else.
STANDIN_ANGLE = {0xFFF872A6: (1, 0x01)}


def apply_standin_supply(b, a):
    print("!" * 100 + "\n!!! STAND-IN ACTIVE (--standin-supply): power-up supply/FET check FORCED to the live steady state "
          "(state 5).\n!!! Motor-output results (801B2, 0x6A3 word 0, 0x18F/0x14A) are STAND-IN-DEPENDENT. Bytes: " +
          ", ".join(f"{k:#x}={v:#x}" for k, (n, v) in STANDIN_SUPPLY.items()) + "\n" + "!" * 100, flush=True)
    t = int((a.boot - 0.05) * F)
    if b.m.now() < t:
        r = b.run(10**12, t)
        if r != "virtual-time budget reached": raise SystemExit("standin: boot stopped: " + str(r))
    before = {k: b.cpu.read(k, n) for k, (n, v) in STANDIN_SUPPLY.items()}
    for k, (n, v) in STANDIN_SUPPLY.items(): b.cpu.write(k, n, v)
    return {"t": b.m.now() / F, "before": before, "forced": {k: v for k, (n, v) in STANDIN_SUPPLY.items()}}


AMAP_REF = 0xFFF894A2          # angle reference: published = A(raw - ref) (0x1FE26 -> 0x20078); poke-tested 2026-11-18
AMAP_RAW = 0xFFF88508          # hi word = pre-table raw angle (written by 0x34772)
AMAP_PUB = 0xFFF87280


def set_angle_ref(b, a, sens):
    """--amap: once, at BOOT - 0.02 s, set ref = raw - A^-1(-10 x angle) so the published angle equals the input angle.
    The firmware never wrote 0xFFF894A2 in the 1 s / 0.3 s write-watch runs; checked again by the caller's comparison."""
    def s16(x): v = b.cpu.read(x, 2); return v - 65536 if v >= 32768 else v
    def th_at(dt=0.0): return sens.angle_log.at(sens.tlog(b.m.now()) - dt)
    t = int((a.boot - 0.15) * F)
    if b.m.now() < t: b.run(10**12, t)
    th = th_at(); raw = s16(AMAP_RAW); old = s16(AMAP_REF); pub0 = s16(AMAP_PUB)
    ref = int(round(raw - sensors.pub_to_pre_raw(-10.0 * th)))
    b.cpu.write(AMAP_REF, 2, ref & 0xFFFF)
    # refine: let the published angle settle 20 ms after each write (it does not follow a reference change at once),
    # then take the mean of (A^-1(published) - A^-1(-10 x angle 4 ms earlier)) over 10 ms (published trails the input by
    # ~4 ms, best-fit lag on be_39, and carries the firmware's rate correction, so one instant is biased); stop at < 1 raw
    errs = []
    for k in range(5):
        b.run(10**12, b.m.now() + int(0.020 * F))
        t0 = b.m.now(); acc = []
        while b.m.now() < t0 + int(0.010 * F):
            b.run(10**12, b.m.now() + int(0.001 * F))
            acc.append(sensors.pub_to_pre_raw(s16(AMAP_PUB)) - sensors.pub_to_pre_raw(-10.0 * th_at(0.004)))
        e = sum(acc) / len(acc); errs.append(round(e, 2))
        if abs(e) < 1.0: break
        ref = int(round(ref + e)); b.cpu.write(AMAP_REF, 2, ref & 0xFFFF)
    print(f"ANGLE MAP (--amap): KE_AMAP {sensors.KE_AMAP}; angle {th:.2f} deg raw {raw} published {pub0}; "
          f"ref 0xFFF894A2 {old} -> {ref} (refinement errors {errs} raw, done t={b.m.now() / F:.4f})", flush=True)
    return {"t": b.m.now() / F, "angle": th, "raw": raw, "ref_old": old, "ref": ref, "refine": errs, "ke_amap": sensors.KE_AMAP}


def make_parser():
    ap = argparse.ArgumentParser()
    ap.add_argument("seg"); ap.add_argument("--start", type=float, default=0.0); ap.add_argument("--dur", type=float, default=5.0)
    ap.add_argument("--boot", type=float, default=1.0); ap.add_argument("--img", default=None)
    ap.add_argument("--target", choices=boot.TARGETS, default="generic")
    ap.add_argument("--sram-init", metavar="PATH", help="CX-5 SRAM snapshot providing boot and serial peer data")
    ap.add_argument("--out"); ap.add_argument("--no-sensors", action="store_true")
    ap.add_argument("--chunk", type=float, default=0.25)
    ap.add_argument("--ke", type=float, default=None, help="resolver electrical deg per steering deg (target-specific default)")
    ap.add_argument("--no-torque", action="store_true"); ap.add_argument("--no-resolver", action="store_true")
    ap.add_argument("--no-spi-cksum-fix", action="store_true", help="mazda-cx5: only with --no-companion")
    ap.add_argument("--eeprom", help="data-MAT dump (32 KiB). mazda-cx5: holds the vehicle configuration that selects the LKAS variant")
    ap.add_argument("--no-companion", action="store_true",
                    help="mazda-cx5: replay the snapshot SBI0 frame instead of modelling the companion IC")
    ap.add_argument("--no-power", action="store_true", help="mazda-cx5: constant bridge supply instead of the power-stage model")
    ap.add_argument("--no-gap-fill", action="store_true", help="mazda-cx5: leave holes in the CAN capture unbridged")
    ap.add_argument("--raw-sensors", action="store_true", help="mazda-cx5: interpolate the logged angle and torque as captured, without smoothing")
    ap.add_argument("--spi-qa", action="store_true", help="PLACEHOLDER partner Q/A: advance frame word 7 per consumed frame")
    ap.add_argument("--probe", default="", help="comma-separated hex PCs: print time/regs/fault words at each hit")
    ap.add_argument("--probe-max", type=int, default=20)
    ap.add_argument("--tx-lat", type=float, default=None, help="sendcan->bus latency in ms (default TX_LAT)")
    ap.add_argument("--wwatch", default="", help="lo,hi,mask (hex): report writer PCs of [lo,hi) values with mask bits")
    ap.add_argument("--no-spi-torque", action="store_true", help="keep the captured SBI0 partner torque bytes (mazda-cx5: only with --no-companion)")
    ap.add_argument("--no-pe0", action="store_true", help="M4 behaviour: PE0/PE4 read their latch (0)")
    ap.add_argument("--standin-supply", action="store_true",
                    help="STAND-IN (off by default): force the power-up supply/FET check to its live steady state; see STANDIN_SUPPLY")
    ap.add_argument("--amap", action="store_true", help="ANGLE MAP (sensors.py): resolver = KE_AMAP x A^-1(angle) and the reference 0xFFF894A2 set once after boot so 0xFFF87280 = -10 x angle (needs --standin-angle)")
    ap.add_argument("--standin-angle", action="store_true",
                    help="STAND-IN (off by default): set the steering-angle-valid byte 0xFFF872A6 = 1; see STANDIN_ANGLE")
    ap.add_argument("--timing", choices=("m4b", "m4"), help="Clarity frame-time model (default: m4b)")
    ap.add_argument("--supply-model", action="store_true",
                    help="CURRENT (opt-in): power-up supply profile on AD1DR4/AD1DR16 + SBI0 partner switch-B echo; see SUPPLY_MODEL")
    ap.add_argument("--no-motor", action="store_true", help="CURRENT: disable the motor phase-current model (pre-CURRENT behaviour)")
    ap.add_argument("--plant", action="store_true",
                    help="mazda-cx5: close the loop through mazda_plant.ColumnPlant (torque sensor, resolver and 0x082 from a "
                         "steering column) instead of the logged 0x240 torque and 0x086 angle")
    ap.add_argument("--driver", choices=("hold", "off", "steps", "log"), default="hold", help="mazda-cx5 --plant: driver model")
    ap.add_argument("--release", type=float, help="mazda-cx5 --plant --driver log: log time (s) the driver lets go")
    ap.add_argument("--plant-input", choices=("current", "command"), default="current",
                    help="mazda-cx5 --plant: motor torque from the PMSM model's q current or from the firmware's command word")
    ap.add_argument("--lkas-request", metavar="SPEC",
                    help="mazda-cx5: rewrite 0x243 LKAS_REQUEST (checksum kept valid): 'zero', or T:REQ[,T:REQ...] "
                         "piecewise constant from log time T (counts; 0 before the first T)")
    return ap


def parse_lkas_request(spec):
    if spec == "zero": return [(0.0, 0)]
    return sorted((float(t), int(r)) for t, r in (x.split(":") for x in spec.split(",")))


def lkas_request_at(steps, log_time):
    req = 0
    for t, r in steps:
        if log_time >= t: req = r
    return req


def mazda_speed_series(d):
    """ENGINE_DATA 0x202 SPEED (km/h) over log time."""
    samples = [(t, int.from_bytes(data[2:4], "big") * 0.01) for t, addr, data, src in _mazda_log_frames(d)
               if src == 0 and addr == 0x202 and len(data) == 8]
    return sensors.Series(*zip(*sorted(samples))) if samples else 0.0


class PlantFeeder:
    """--plant: injects the replay frames a step ahead of the CPU, with each 0x082 rebuilt from the plant's hand angle."""
    LEAD = 1e-3
    def __init__(self, can, frames, plant):
        import mazda_plant
        self.can, self.frames, self.plant, self.k = can, frames, plant, 0
        self.steer = mazda_plant.steer_082
    def feed(self, until):
        end = until + int(self.LEAD * F); out = []
        while self.k < len(self.frames) and self.frames[self.k][0] < end:
            f = self.frames[self.k]; self.k += 1
            if f[1] == 0x082 and len(f[4]) == 8:
                f = (f[0], f[1], f[2], f[3], self.steer(f[4], self.plant.sas_deg()), "plant")
            out.append(f)
        if out: self.can.inject_rx(out)


def setup_mazda(a, stops):
    with open(a.seg, "rb") as segment:
        d = pickle.load(segment)
    if not d.get("can0"):
        raise ValueError("the segment contains no bus-0 CAN frames")
    a.tmap = TimeMap(a.start, a.boot)
    a.frames = build_mazda_frames(d, a.tmap, a.dur)
    if not a.no_gap_fill:
        a.frames, holes = fill_capture_gaps(a.frames, advance={addr: mazda_next_counted for addr in MAZDA_COUNTED_IDS})
        for lo, hi, n in holes:
            print(f"capture hole {a.tmap.log(lo):.2f}..{a.tmap.log(hi):.2f} s (log time): bridged with {n} repeated frames", flush=True)
    if not a.frames:
        raise ValueError("no bus-0 replay frames in the requested time window")
    if getattr(a, "lkas_request", None):
        import mazda_plant
        steps = parse_lkas_request(a.lkas_request)
        a.frames = [(f[0], f[1], f[2], f[3], mazda_plant.lkas_243(f[4], lkas_request_at(steps, a.tmap.log(f[0] / F))), f[5])
                    if f[1] == 0x243 and len(f[4]) == 8 else f for f in a.frames]
    if a.eeprom:
        periph.EEPROM_IMAGE = open(os.path.expanduser(a.eeprom), "rb").read(); periph.EEPROM_ERASED_READ = 0xFF
    motor_on = periph.MOTOR_ON
    try:
        periph.MOTOR_ON = False  # Clarity's phase-current model uses firmware-specific RAM cells.
        b = boot.Boot(a.img, stops=stops, target=a.target, sram_path=a.sram_init, sci1_snapshot=True)
    finally:
        periph.MOTOR_ON = motor_on
    sens = None
    plant = getattr(a, "plant", False)
    if plant:
        import mazda_plant
        # The plant's zero is straight ahead: 0x082 carries the hand angle itself (the firmware's return control
        # works on it, so a logged offset would be a standing return torque against the plant's aligning torque).
        sens = mazda_plant.ColumnPlant(b.m, b.cpu, a.tmap, F, mazda_speed_series(d), driver=a.driver,
                                       source=a.plant_input, motor=b.m.motor if a.plant_input == "current" else None,
                                       driver_log=mazda_sensor_series(d)[1] if a.driver == "log" else None,
                                       release=a.release)
    elif not a.no_sensors:
        angle, torque = mazda_sensor_series(d, smooth=not a.raw_sensors)
        angle = None if a.no_resolver else angle
        torque = None if a.no_torque else torque
        if angle is not None or torque is not None:
            sens = sensors.MazdaSensors(b.m, a.tmap, F, angle, torque, ke=a.ke)
    echo_torque = sens is not None and (plant or sens.torque is not None) and not a.no_spi_torque
    if a.no_companion:
        setup_mazda_sbi0(b.m, sens, echo_torque=echo_torque, fix_checksum=not a.no_spi_cksum_fix)
    else:
        import mazda_companion
        def scratch():
            try:
                periph.MOTOR_ON = False
                return boot.Boot(a.img, target=a.target, sram_path=a.sram_init)
            finally:
                periph.MOTOR_ON = motor_on
        adc = (lambda now: (sens.ad0(3, now) >> 8, sens.ad0(5, now) >> 8)) if echo_torque else None
        battery = mazda_battery(d, a.tmap)
        if battery is None and not a.no_power:
            print("no logged supply voltage (re-extract with rlog_extract.py): the power stage uses the AD1DR16 constant", flush=True)
        mazda_companion.install(b, scratch, sensors=sens, adc=adc, power=not a.no_power, motor=not a.no_motor, battery=battery)
    can = b.m.can[0]
    tx = []
    can.on_tx = lambda t, j, mb: tx.append((t, j, bytes(mb)))
    if plant:
        a.feeder = PlantFeeder(can, a.frames, sens)
    else:
        can.inject_rx(a.frames)
    a.standin = a.timing_info = None
    a.timing = "logged"
    return b, b.m, can, tx, sens, d


def setup(a, stops=()):
    """Build the machine for a replay: image, EEPROM, frames, sensors, SPI placeholders. Returns (b, m, can, tx, sens, d)."""
    if getattr(a, "target", "generic") == "mazda-cx5":
        return setup_mazda(a, stops)
    a.timing = a.timing or "m4b"
    periph.EEPROM_IMAGE = open(paths.env_path("SH2A_EEPROM", "your 32 KiB EEPROM data-MAT dump (variant key block included)"), "rb").read(); periph.EEPROM_ERASED_READ = 0xFF
    d = pickle.load(open(a.seg, "rb"))
    global TX_LAT
    if a.tx_lat is not None: TX_LAT = a.tx_lat * 1e-3
    if getattr(a, "no_motor", False): periph.MOTOR_ON = False
    b = boot.Boot(a.img, spi_master=True, stops=list(stops))
    m = b.m; can = m.can[0]
    if getattr(a, "supply_model", False):
        # CURRENT SUPPLY_MODEL (opt-in): periph.Supply drives AD1DR4 (battery/IGN: 2 ms ramp to the live value) and
        # AD1DR16 (bridge supply: follows the firmware's switch command word 0xFFF8891A b2 precharge / b3+b4 main, RC
        # placeholders) from t = 0, and the SBI0 partner reports switch B: frame word 0 bit 5 (-> 0xFFF889B9 b5 ->
        # 0xFFF88942 b5, FUN_391D2) = bit 3 of MCU TX frame word 2 (FUN_4D480: TX word 2 b3 = 0xFFF88634 b4 = switch-B
        # command echo), read from the MCU's TX buffer 0xFFF888BC that DMA5 shifts out. PLACEHOLDER partner behaviour.
        m.supply.on = True
        print("CURRENT: --supply-model ON (power-up supply profile + partner switch-B echo; placeholders)", flush=True)
    tx = []
    can.on_tx = lambda t, j, mb: tx.append((t, j, bytes(mb)))
    tmap = TimeMap(a.start, a.boot)
    sens = None
    sensors.AMAP = bool(getattr(a, "amap", False))
    if not a.no_sensors:
        sens = sensors.attach(m, d, seg_t0(d), a.start, a.boot, ke=a.ke, torque=not a.no_torque,
                              resolver=not a.no_resolver, tmap=tmap)
    if not a.no_spi_cksum_fix:
        # PLACEHOLDER (documented): the live SRAM SPI frame fails the firmware's own frame check (0x4D418: low byte of the
        # 28-word sum must be H'FF; live sum low byte = H'FE, a torn snapshot). Word 27 is assumed to be the check word
        # and is set so the frame passes; all other words stay the live capture.
        fr = m.sbi[0].master["data"]; fr[27] = (fr[27] + (0xFF - (sum(fr) & 0xFF))) & 0xFF
    if not a.no_pe0:
        # M4B MODEL (input side, running car): PE0 is a digital feedback input read by FUN_34BE2 (PER & 1). Monitor
        # FUN_D878 counts while the supply sequence is in run state ([0xFFF888F4] == 2), the switched supply
        # 0xFFF885A6 is inside (7.5 V, 19.2 V) and PE0 == 0; at 12 counts (FUN_D8F0) it latches fault byte
        # 0xFFF8637E = 0x80 -> 0xFFF889EE = 0xA9 -> supply state 11 and 87908 = 0. The live dump (car running) has the
        # counter 0xFFF86988 = 0 and no fault, so PE0 reads 1 on the running car. Unset, PE0 read its output latch (0).
        # PE4 (FUN_34BD4, PER & 0x10): monitor FUN_7DDC counts while PE4 == 0 and PE0 == 1 and after 6 counts
        # (FUN_7E2A) latches fault byte 0xFFF8638A = 0x29 (-> 0xFFF889EE). With PE0 = 1 established above, the
        # fault-free live state requires PE4 = 1 as well. (Both read as their output latch, 0, before.)
        # Only applied in replays (boot identity check m4_perf_check unchanged).
        m.ports.dynamic[("E", 0)] = periph.const_pin(1)     # SPEED: constant level, served by periph_core.c
        m.ports.dynamic[("E", 4)] = periph.const_pin(1)
    hooks = []
    if sens is not None and sens.use_torque and not a.no_spi_torque:
        # M4B MODEL FIX (input side): the SBI0 partner reports the column-torque sensor itself. Partner frame word 10 is
        # copied to 0xFFF88840 and word 11 to 0xFFF88841 (live dump: buffer w10/w11 = 0x82/0x7F, 88840/41 = 0x81/0x7F;
        # MCU torque ADC samples 88868/6A = 0x8130/0x8140 (main, AD0DR5) and 8886C/6E = 0x7EC0/0x7E80 (sub, AD1DR5), i.e.
        # the partner bytes are the high bytes of the same two signals). Monitors FUN_4D074/FUN_4D0EA count when the MCU
        # sample leaves partner<<8 +-0x1810; FUN_4D160 latches fault byte 0xFFF863B0 = 0x80 after 12 counts, which
        # FUN_740E/FUN_3A7F6 turn into 0xFFF889EE = 0xA9 (the bit 7 that forces the envelope term 87908 to 0). With the
        # frozen live frame any |driver torque| above ~6160/16*2 counts tripped it (seg 33 at log 18.9 s). Now w10/w11 =
        # high bytes of the modeled AD0DR5/AD1DR5 at the end of each frame; word 27 (check word) is re-balanced.
        def torque_echo(ms):
            now = m.now()
            ms["data"][10] = (sens.ad0(5, now) >> 8) & 0xFF
            ms["data"][11] = (sens.ad1(5, now) >> 8) & 0xFF
        hooks.append(torque_echo)
    if getattr(a, "supply_model", False):
        def partner_switch_echo(ms):
            w2 = b.cpu.read(0xFFF888BC, 2)
            ms["data"][0] = (ms["data"][0] & ~0x20) | (0x20 if w2 & 0x08 else 0)
        hooks.append(partner_switch_echo)
    if a.spi_qa:
        # FIRMWARE-ACCEPTANCE PLACEHOLDER for the unknown SBI0 partner (a question/answer safety companion): the app
        # copies frame word 7 to 0xFFF80007; its 4 ms monitor 0x4CCAA requires the high nibble to advance by +1 mod 15
        # between consecutive checks, and 0x4CCFC requires low nibble H'F (self-test request) within 7 checks.
        # Here every fully received frame advances the high nibble and keeps the low nibble at H'F; the check word 27 is
        # re-balanced. The partner's real answer checking (if any) is NOT modeled.
        def qa(ms):
            if ms.get("frame_rx", 0) < len(ms["data"]): return
            d_ = ms["data"]; hi = ((d_[7] >> 4) + 1) % 15
            ms["qa_n"] = ms.get("qa_n", 0) + 1
            d_[7] = (hi << 4) | (0x0F if ms["qa_n"] % QA_REQ_EVERY == 0 else 0)
        hooks.append(qa)
    if hooks:
        def on_frame(ms):
            for h in hooks: h(ms)
            d_ = ms["data"]; d_[27] = (d_[27] + (0xFF - (sum(d_) & 0xFF))) & 0xFF
        m.sbi[0].master["on_frame"] = on_frame
    a.timing_info = None
    if a.timing == "m4b":
        if stops: b.cpu.stops([])
        stops_saved = b.stops; b.stops = []
        new, lat, info = align(b, d, a, tx)
        b.stops = stops_saved
        tmap.V0, tmap.K = new.V0, new.K
        a.timing_info = info
        frames = build_frames(d, a.start, a.start + a.dur, a.boot, tmap, tx_lat=lat)
        print(f"M4B timing: real 0x1AB grid a={info['a']:.6f} (fit {info['a_fit']:.6f}, envelope ({info['a_lo']:.6f},"
              f"{info['a_hi']:.6f}]) period {info['b'] * 1e3:.6f} ms; V0={tmap.V0:.6f} K={tmap.K:.9f}; "
              f"E4 latency {lat * 1e3:.3f} ms ({info['e4_matched']}/{info['e4_sent']} echoes)", flush=True)
    else:
        frames = build_frames(d, a.start, a.start + a.dur, a.boot)
    can.inject_rx(frames)
    a.tmap = tmap; a.frames = frames
    a.standin = None
    if a.standin_supply or a.standin_angle:
        stops_saved = b.stops; b.stops = []
        if a.standin_supply:
            a.standin = apply_standin_supply(b, a)
        if a.standin_angle:
            print("!!! STAND-IN ACTIVE (--standin-angle): 0xFFF872A6 forced to 1 (0x18F/0x14A TX gate); 0x18F/0x14A "
                  "content and timing are STAND-IN-DEPENDENT", flush=True)
            t = int((a.boot - 0.05) * F)
            if b.m.now() < t: b.run(10**12, t)
            for k, (n, v) in STANDIN_ANGLE.items(): b.cpu.write(k, n, v)
            a.standin = dict(a.standin or {}, angle={hex(k): v for k, (n, v) in STANDIN_ANGLE.items()})
        if getattr(a, "amap", False) and sens is not None:
            a.amap_info = set_angle_ref(b, a, sens)
        b.stops = stops_saved
    return b, m, can, tx, sens, d


def mazda_plant_words():
    import mazda_plant
    return mazda_plant.TRACE_WORDS


def plant_word(cpu, word):
    name, addr, size, signed = word
    v = cpu.read(addr, size)
    return v - (1 << 8 * size) if signed and v >> (8 * size - 1) else v


def main():
    parser = make_parser()
    a = parser.parse_args()
    mazda = a.target == "mazda-cx5"
    if mazda and not a.sram_init: parser.error("--target mazda-cx5 requires --sram-init")
    if mazda and a.timing: parser.error("--timing applies to Clarity replays")
    if mazda and a.ke is not None and (not math.isfinite(a.ke) or a.ke <= 0):
        parser.error("Mazda resolver gain must be positive and finite")
    if mazda and (not all(math.isfinite(v) for v in (a.start, a.boot, a.dur, a.chunk)) or
                  a.boot < 0 or min(a.dur, a.chunk) <= 0):
        parser.error("replay times must be finite, boot must be nonnegative, and duration and chunk must be positive")
    probes = [int(x, 16) for x in a.probe.split(",") if x]
    try:
        b, m, can, tx, sens, d = setup(a, probes)
    except (OSError, ValueError) as e:
        parser.error(str(e))
    hits = collections.Counter()
    if a.wwatch: wlo, whi, wmask = (int(x, 16) for x in a.wwatch.split(",")); b.cpu.wwatch(wlo, whi, 8_000_000)
    def on_stop(bb, pc):
        hits[pc] += 1
        if hits[pc] <= a.probe_max:
            s = bb.cpu.s
            fw = [bb.cpu.read(0xFFF86000 + 2 * k, 2) for k in range(16)]
            print(f"PROBE {pc:#x} t={bb.m.now() / F:.4f} r0={s.r[0]:#x} r4={s.r[4]:#x} r5={s.r[5]:#x} r6={s.r[6]:#x} "
                  f"pr={s.pr:#x} faults={[hex(x) for x in fw]}", flush=True)
        return True
    end = int((a.boot + a.dur) * F)
    t_wall = time.time()
    feeder = getattr(a, "feeder", None)
    trace = []
    while m.now() < end:
        nxt = min(end, m.now() + int(a.chunk * F))
        if feeder is None:
            r = b.run(10**12, nxt, on_stop=on_stop)
        else:
            # --plant: 10 ms steps, so each 0x082 carries the hand angle of its own step
            while m.now() < nxt:
                stp = min(nxt, m.now() + int(0.01 * F))
                feeder.feed(stp)
                r = b.run(10**12, stp, on_stop=on_stop)
                if r != "virtual-time budget reached": break
                trace.append((m.now() / F,) + tuple(plant_word(b.cpu, w) for w in mazda_plant_words()))
        if r != "virtual-time budget reached":
            print("STOP:", r); break
        el = time.time() - t_wall
        print(f"t_virt={m.now() / F:7.3f}s wall={el:7.1f}s ratio={m.now() / F / el:.4f} tx={len(tx)} "
              f"rx_stored={sum(can.rx_stored.values())} irq={dict(m.intc.accepted)}", flush=True)
    if a.wwatch:
        c = collections.Counter((hex(pc), hex(ad), bool(v & wmask)) for pc, ad, n, v in b.cpu.wwatch_log())
        for k, v in sorted(c.items()): print("WWATCH", k, v)
    res = {"target": a.target, "standin_supply": a.standin, "timing": a.timing, "V0": a.tmap.V0, "K": a.tmap.K, "timing_info": a.timing_info,
           "tx_lat": None if mazda else TX_LAT, "seg": a.seg, "start": a.start, "dur": a.dur, "boot": a.boot, "tx": tx,
           "rx_scheduled": len(a.frames), "F": F, "reason": b.reason,
           "rx_stored": dict(can.rx_stored), "rx_unmatched": dict(can.rx_unmatched), "rx_lost": dict(can.rx_lost),
           "rx_dropped": dict(can.rx_dropped), "irq": dict(m.intc.accepted), "wall": time.time() - t_wall,
           "t_end": m.now(), "sensor_info": sens.info() if sens else None, "notes": m.notes[-50:],
           "ram": bytes(b.cpu.read(0xFFF80000 + i, 1) for i in range(0x10000))}
    if feeder is not None:
        res["plant_words"] = ("t",) + tuple(w[0] for w in mazda_plant_words())
        res["plant_fw"] = trace
        res["plant_cols"] = ("t", "kph", "hand_deg", "column_deg", "column_dps", "torsion_nm", "driver_nm", "motor_nm")
        res["plant_trace"] = sens.trace
    out = a.out or paths.out("replay_out", f"{os.path.basename(a.seg)[:-4]}_s{a.start:g}_d{a.dur:g}.pkl")
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    pickle.dump(res, open(out, "wb"))
    print("rx stored:", sorted((hex(k[0]), v) for k, v in can.rx_stored.items()))
    print("rx unmatched:", sorted((hex(k[0]), v) for k, v in can.rx_unmatched.items()))
    print("rx lost (overwritten):", sorted((hex(k[0]), v) for k, v in can.rx_lost.items()))
    print("tx by mailbox:", collections.Counter(j for t, j, mb in tx))
    print("wrote", out)
    if mazda and (m.now() < end or b.reason != "virtual-time budget reached"): return 1


if __name__ == "__main__":
    sys.exit(main())
