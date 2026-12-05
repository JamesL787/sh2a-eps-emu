"""M4 sensor inputs fed from logged data (see M4_RESULTS.md §4 for basis and uncertainty).

Firmware facts used (traced in this session on the CleanPTM image, DMA/ADC configuration read back at runtime):
  * Resolver: AD0 scans (6 ch) are started by TRG4BN once per 50 us MTU carrier period (20 kHz). DMA1 copies AD0DR3,
    AD0DR4 (rotation source, 2 operands/request) into 0xFFF885E8..EE, i.e. two consecutive scans. The excitation is the
    TIOC0A square wave (MT0 IOA=toggle on GRA, period 2 x 50 us = 10 kHz, PG10), so consecutive scans see opposite
    excitation polarity. Live SRAM 885E8..EE = 9000 2EC0 6F70 D0E0: DR3 swings +-~4130, DR4 +-~20900 around ~H'8000.
    Model: ADnDR = H'8000 + L(t) * A * {sin, cos}(theta_e), L = +1/-1 from the TIOC0A level at conversion end,
    A = 21300 (live magnitude), theta_e = K_E * steeringAngleDeg(t) + PHASE. K_E (electrical deg per steering-wheel deg)
    and its sign are NOT derivable from the manual or the logs alone: fitted once from emulated vs logged R6 (documented).
  * Torque sensor: DMA3 copies AD0DR5 into the 885C4.. ring; AD1DR5 is the complementary channel (8860E.. ring).
    Firmware torque word 0xFFF885D8 = (AD0DR5 - AD1DR5) >> 4 (measured: 0x8140/0x7E40 -> 48), and the 0x18F
    STEER_TORQUE_SENSOR word = 31/16 x 885D8 (measured 48 -> 0x5D). Model: drive main/sub symmetric around H'8000 so
    that 885D8 = round(W_18F * 16/31), W_18F = the logged 0x18F word (bytes 0-1, signed BE) interpolated in time.
  * Everything else (AD0DR0-2 phase-current/other channels, AD1 supply/temperature channels) stays at the M2 live-SRAM
    constants.
"""
import bisect, math, struct

A_RES = 21300
K_E = 1.0          # set by --ke (fitted); electrical degrees per steering-wheel degree
PHASE = 0.0

# ANGLE MAP (opt-in, replay --amap; 2026-11-18). FACTS: the firmware publishes 0x14A = A(raw - ref), A = the VGR table at
# 0x130A8 (X) / 0x1306C (Y): pub = r * 2^14 / Y(|r|) (0x1FE26); raw = the pre-table motor-position angle (0xFFF88508 hi
# word, 0.1 deg); ref = 0xFFF894A2 (poke test: +500 moved 0xFFF87280 by -436). On the CAR the 0x18F rate word equals
# 0.382 x d(A^-1(published))/dt in every |angle| band (0.381-0.386, all be_* replay logs), i.e. raw = A^-1(published) at
# 10 counts per degree. The legacy model fed theta_e = K_E * published (K_E 118.5 fitted on R6 in big turns), which gave
# raw = 11.27 x published everywhere, so the firmware applied A on top of an already-published angle.
# With AMAP the resolver gets theta_e = KE_AMAP * A^-1(theta) (theta = published deg, the plant / carState angle); KE_AMAP
# = 118.5 * 10 / 11.273 (measured raw slope at K_E 118.5, be_39 11.285 / be_16 11.261). replay.setup then sets ref once
# after boot so that 0xFFF87280 == -10 x theta (the boot neutral is otherwise arbitrary: -17 / -1079 raw on be_39 / be_16).
AMAP = False
KE_AMAP = 105.12
_AX = _AY = _INV_R = _INV_P = None


def _ay(r):
    if _AX is None: _load_table()
    r = abs(r)
    if r >= _AX[-1]: return float(_AY[-1])
    i = bisect.bisect_right(_AX, r) - 1
    return _AY[i] + (_AY[i + 1] - _AY[i]) * (r - _AX[i]) / (_AX[i + 1] - _AX[i])


def _load_table():
    """Steering-angle map table (firmware calibration, NOT shipped): env SH2A_ANGLE_TABLE = JSON {"x": [...], "y": [...]}"""
    global _AX, _AY, _INV_R, _INV_P
    import json, os
    p = os.environ.get("SH2A_ANGLE_TABLE")
    if not p: raise SystemExit("--amap needs SH2A_ANGLE_TABLE (JSON {x:[..], y:[..]} read from your image's own table)")
    d = json.load(open(os.path.expanduser(p))); _AX, _AY = d["x"], d["y"]
    _INV_R = [0.5 * k for k in range(0, 16001)]                     # pre-table raw 0..8000
    _INV_P = [r * 16384.0 / _ay(r) for r in _INV_R]                  # published raw (must be monotone)
    assert all(b > a for a, b in zip(_INV_P, _INV_P[1:]))


def pub_to_pre_raw(p):
    """published raw (0.1 deg) -> pre-table raw, the inverse of the firmware's A (odd)."""
    if _INV_P is None: _load_table()
    s = -1.0 if p < 0 else 1.0; p = abs(p)
    i = bisect.bisect_right(_INV_P, p)
    if i >= len(_INV_P): return s * _INV_R[-1]
    if i <= 0: return 0.0
    p0, p1 = _INV_P[i - 1], _INV_P[i]
    return s * (_INV_R[i - 1] + (_INV_R[i] - _INV_R[i - 1]) * (p - p0) / (p1 - p0))


def pre_to_pub_raw(r): return r * 16384.0 / _ay(r)


def res(th, ke):
    """published steering angle (deg) -> the angle (deg) to multiply by ke for the resolver's electrical angle."""
    if not AMAP: return th
    return 0.1 * pub_to_pre_raw(10.0 * th) * KE_AMAP / ke


def dres(th, ke):
    if not AMAP: return 1.0
    return (res(th + 0.01, ke) - res(th - 0.01, ke)) / 0.02


class Series:
    def __init__(self, ts, vs): self.ts, self.vs = ts, vs
    def at(self, t):
        ts = self.ts; i = bisect.bisect_right(ts, t)
        if i <= 0: return self.vs[0]
        if i >= len(ts): return self.vs[-1]
        t0, t1 = ts[i - 1], ts[i]; v0, v1 = self.vs[i - 1], self.vs[i]
        return v0 + (v1 - v0) * (t - t0) / (t1 - t0) if t1 > t0 else v1


class Sensors:
    c_export = True      # SPEED: periph_core.c evaluates ad0/ad1 (same arithmetic, see sens_ad) from the series below
    def __init__(self, m, d, t0_ns, start, boot, ke=None, torque=True, resolver=True, tmap=None):
        self.m, self.start, self.boot = m, start, boot
        self.tmap = tmap          # M4B: replay.TimeMap (virtual <-> log); None = M4 mapping
        self.ke = K_E if ke is None else ke
        F = m.clock and __import__("periph").F_SYS
        self.F = F
        # steering angle from carState (= the car's 0x14A STEER_ANGLE), 100 Hz
        cs = [(t, a) for t, a, *_ in d["carState"] if t >= t0_ns]
        self.angle = Series([(t - t0_ns) / 1e9 for t, a in cs], [a for t, a in cs])
        self.angle_log = self.angle                 # the published (logged) angle; .angle feeds the resolver
        if AMAP:                                    # resolver series in ke units (C export and motor read it directly)
            self.angle = Series(self.angle.ts, [res(a, self.ke) for a in self.angle.vs])
        # driver torque from the logged 0x18F word (bus 0, EPS-transmitted), batch-interpolated times
        tq = []
        for t, k, n, addr, b in d["can0"]:
            if addr == 0x18F and t >= t0_ns:
                tq.append(((t - t0_ns) / 1e9 - 0.010 + 0.010 * (k + 1) / n, struct.unpack_from(">h", b, 0)[0]))
        tq.sort()
        self.torque_timing = "batch-interp"
        if tmap is not None and "bus" in d:
            # M4B: the 0x18F word is the firmware's 885D8 x 31/16 taken when the 1 kHz task requests the frame (~0.5 ms
            # before its end of frame: 0x14A then 0x18F, 8 B each). Place each value on the envelope-bounded 0x18F grid
            # (timing.snapshot_grid, same estimator as the snapshot grid) minus 0.5 ms instead of the biased batch time.
            import timing
            g = timing.snapshot_grid(d, cid=0x18F, per=0.01)
            tq = [(g["a"] + g["b"] * round((t - g["a"]) / g["b"]) - 0.5e-3, v) for t, v in tq]
            tq.sort(); self.torque_timing = f"0x18F grid a={g['a']:.6f} b={g['b'] * 1e3:.6f} ms (fit {g['a_fit']:.6f})"
        self.torque = Series([x[0] for x in tq], [x[1] for x in tq])
        self.use_torque, self.use_resolver = torque, resolver
        m.adcs[0].value_fn = self.ad0
        m.adcs[1].value_fn = self.ad1
        self.n_res = 0
        mot = getattr(m, "motor", None)          # CURRENT: the motor model's electrical angle follows this resolver angle
        if mot is not None and not getattr(m, "c_periph", False):
            mot.sens = self; mot.ke = self.ke; mot.phase = PHASE
    def tlog(self, now):
        if self.tmap is not None: return self.tmap.log(now / self.F)
        return now / self.F - self.boot + self.start
    def theta(self, now): return math.radians(self.ke * self.angle.at(self.tlog(now)) + PHASE)
    def ad0(self, ch, now):
        if ch in (3, 4) and self.use_resolver:
            L = 1 if self.m.mtu.tioc0a() else -1
            th = self.theta(now); self.n_res += 1
            v = A_RES * (math.sin(th) if ch == 3 else math.cos(th))
            return max(0, min(0xFFF0, int(round(0x8000 + L * v))))
        if ch == 5 and self.use_torque:
            T = self.T(now); return 0x8000 + 16 * ((T + 1) // 2)
        return None
    def ad1(self, ch, now):
        if ch == 5 and self.use_torque:
            T = self.T(now); return 0x8000 - 16 * (T // 2)
        return None
    def T(self, now):
        return int(round(self.torque.at(self.tlog(now)) * 16 / 31))
    def info(self):
        return {"torque_timing": self.torque_timing, "ke": self.ke, "phase": PHASE, "A_res": A_RES, "torque": self.use_torque, "resolver": self.use_resolver,
                "resolver_samples": self.n_res}


def attach(m, d, t0_ns, start, boot, **kw): return Sensors(m, d, t0_ns, start, boot, **kw)


class MazdaSensors:
    """CX-5 log-driven inputs for the stock ADC and DMA paths."""

    # At 0x2928A..0x29336, 32768 electrical counts per turn become
    # 32768 * 1813 / 2**20 steering counts, at 16 counts per degree.
    ELECTRICAL_DEG_PER_STEERING_DEG = 360 * 16 * 2**20 / (32768 * 1813)
    RESOLVER_AMPLITUDE = 21500  # estimated from the two AD1 sample pairs at SRAM A5A8..A5AF
    # tq_from_adc (0x305DC): ((main - sub) >> 5) * 0x4E66 >> 12, and the 0x240 source (0xFFF8A18C) is half of that,
    # so one ADC count of symmetric delta is 0x4E66 / 2**17 internal counts. The 0x240 packing path converts 25.6
    # internal counts per CAN count.
    TORQUE_ADC_PER_COUNT = 25.6 * 2**17 / 0x4E66

    def __init__(self, machine, tmap, clock_hz, angle, torque, ke=None):
        self.machine = machine
        self.tmap = tmap
        self.clock_hz = clock_hz
        self.angle = angle
        self.torque = torque
        self.ke = self.ELECTRICAL_DEG_PER_STEERING_DEG if ke is None else ke
        self.angle_start = angle.at(tmap.start) if angle is not None else None
        if torque is not None:
            machine.adcs[0].value_fn = self.ad0
        if angle is not None:
            machine.adcs[1].value_fn = self.ad1

    def log_time(self, now):
        # Hold the starting sensor inputs while the firmware boots.
        return max(self.tmap.start, self.tmap.log(now / self.clock_hz))

    def ad0(self, channel, now):
        # The two torque signals reach the comparison monitors at 0x5C160
        # and 0x5C1E6 via the AD0DR3 and AD0DR5 sample buffers.
        if channel not in (3, 5):
            return None
        delta = 16 * round(self.torque.at(self.log_time(now)) * self.TORQUE_ADC_PER_COUNT / 16)
        return max(0, min(0xFFF0, 0x8000 + (delta if channel == 5 else -delta)))

    def ad1(self, channel, now):
        # DMA1 and the AD1 ISR collect opposite excitation samples of these
        # channels in A5A8..A5AF. The firmware integrates changes in phase.
        if channel not in (4, 5):
            return None
        angle = self.angle.at(self.log_time(now)) - self.angle_start
        # Sign fitted with the excitation half taken at each conversion's own end (boot.py enables that for this
        # target): logged and emulated 0x086 angle, 0x241 rate and 0x240 motor torque then move the same way.
        theta = math.radians(180 + self.ke * angle)
        signal = math.sin(theta) if channel == 4 else math.cos(theta)
        excitation = 1 if self.machine.mtu.tioc0a() else -1
        return round(0x8000 + excitation * self.RESOLVER_AMPLITUDE * signal)

    def info(self):
        return {
            "angle_source": "0x086" if self.angle is not None else None,
            "torque_source": "0x240" if self.torque is not None else None,
            "angle_samples": len(self.angle.ts) if self.angle is not None else 0,
            "torque_samples": len(self.torque.ts) if self.torque is not None else 0,
            "angle_start_deg": self.angle_start,
            "electrical_deg_per_steering_deg": self.ke,
        }
