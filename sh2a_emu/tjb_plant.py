"""TJB-family closed-loop steering plant for the sh2a_emu TJB bench.  OPT-IN: nothing here runs unless a runner calls
patch_attach() (or install_from_env() finds TJB_PLANT set).  Not imported by any default path.

Origin: lab/ptm-family/TJB_PLANT_20261123 (REPORT.md).  Physics = the Clarity two-mass plant (plant2.py: motor/rack Jm +
tanh friction Fc/ws + damping c + tyre aligning (k0 + k2 v^2) with lag sigma, torsion bar K, wheel Jw with column friction
memory Fw/wwidth + imbalance, resting hand kh/cw), stepped with plant2.simulate_batch's exact update (implicit Euler in
(wm, ww)), parameters fit on RDX logs (default tjb_plant_rdx.json).

Closed loop, every <= 1 ms of virtual time (b.run is chunked):
  read the final command (applied after the fit's command->torque delay d, 7 ms for the RDX fit) (TJB 0xFFF86AA8; THR/T5R 0xFFF830A8; override TJB_PLANT_CMD) -> u = SIGN * cmd -> integrate the
  plant (0.5 ms sub-steps) -> the firmware's sensors follow it: resolver/angle series (sens.angle.at) = theta_m,
  torque sensor (sens.torque.at) = -T_bar, the C motor-model angle (pm_motor_push), and CAN 0x156 (column angle,
  wheel side theta_w; the logged 0x156 frames after the closed-loop start are re-written from the plant).
  Before the closed loop starts (log time start + WARM) every sensor reads the log, exactly as without the plant.
Driver hand: Th = KH*(theta_log - theta_w) + BH*(w_log - w_w) [plant units]; KH = BH = 0 is hands off.
Sensor-side additives a runner installs AFTER setup (e.g. TQADD wrapping sens.torque.at, RES_FLIP / ANGOFF wrapping
sens.theta) still wrap on top of the plant, as they did on top of the log.

Env (all opt-in):
  TJB_PLANT      1 = packaged RDX fit (tjb_plant_rdx.json) | path to a fit json        (unset: module inert)
  TJB_PLANT_KH / TJB_PLANT_BH   hand stiffness / damping (default 0 = hands off)
  TJB_PLANT_WARM  s of log-driven warm-up after the window start before closing the loop (default 1.5)
  TJB_PLANT_SIGN  +1/-1 override of the fit's command sign (car ports with a negated command)
  TJB_PLANT_CMD   hex address of the final command word (default by CAR env: TJB 0xFFF86AA8, THR/T5R 0xFFF830A8)
  TJB_PLANT_RACKSTOP  1 (default) = rack end stop at the car's LOCK (RACK_STOP_PUB[CAR], published deg); 0 = off; a number = stop in
                 published deg.  At the stop theta_m is clamped and outward w_m zeroed; the wheel side stays on the torsion bar,
                 so a driver push at the stop reads as bar torque (as on a car, and as the SH-2A gate's RACKSTOP).
  TJB_VDYN       1 = BENCH STAND-IN for CAN 0x1EA VEHICLE_DYNAMICS (see patch_vdyn_standin); independent of TJB_PLANT
Runners: after `import replay, tjbsens` (and tjb_power if used), before setup:
    import tjb_plant; tjb_plant.install_from_env()
"""
import os, sys, math, json, struct, bisect, atexit

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_FIT = os.path.join(HERE, "tjb_plant_rdx.json")
CMD_ADDR = {"TJB": 0xFFF86AA8, "THR": 0xFFF830A8, "T5R": 0xFFF830A8}
# Rack end stop (default ON, like the SH-2A gate's RACKSTOP / prove_v3): the car's LOCK in 0x0C linear units converted to the plant's
# unit, published (carState / 0x156 SAS) degrees.  Source: THR_0x0C_PORTS_20261122/LOCK_TJB_THR_T5R_20261123.md.
#   TJB (RDX): LOCK 460 linear -> 401.4 deg published (K_E band map; logs plateau at 400.7-407.6 deg on 15 full-lock moments)
#   THR (Odyssey): LOCK 545 linear -> 533.4 deg SAS (lin/SAS 1.022, public routes)
#   T5R (Fit): LOCK 450 linear -> 451.6 deg SAS (constant-ratio rack)
LOCK_LINEAR = {"TJB": 460.0, "THR": 545.0, "T5R": 450.0}
RACK_STOP_PUB = {"TJB": 401.4, "THR": 533.4, "T5R": 451.6}
STATE = {}          # summary for runners: t_closed, max_abs_thw, max_abs_u, n_steps, nonfinite


class Stepper:
    """plant2.simulate_batch for one window, state carried across calls (identical update equations)."""
    def __init__(self, p, th0, w0, v0):
        self.p = dict(p); self.thm = th0; self.wm = w0; self.thw = th0; self.ww = w0
        self.mem = (w0 > 0) - (w0 < 0); self.Ta = (p["k0"] + p["k2"] * v0 * v0) * th0; self.Ts = 0.0

    def step(self, u, v, dt, Th=0.0):
        p = self.p; Jm, Jw, K, kh, cw, c, F, ws = (p[k] for k in ("Jm", "Jw", "K", "kh", "cw", "c", "Fc", "ws"))
        tgt = (p["k0"] + p["k2"] * v * v) * self.thm
        self.Ta = tgt + (self.Ta - tgt) * math.exp(-dt * max(v, 1.0) / p["sigma"]) if p["sigma"] > 0 else tgt
        x = self.wm / ws; th_ = math.tanh(x); f0 = F * th_; s = F * (1 - th_ * th_) / ws
        a11 = Jm / dt + K * dt + c + s; a12 = -K * dt; a22 = Jw / dt + K * dt + kh * dt + cw
        b1 = Jm * self.wm / dt + u + K * (self.thw - self.thm) - self.Ta - f0 + s * self.wm - p["b0"]
        b2 = (Jw * self.ww / dt - K * (self.thw - self.thm) - kh * self.thw - p["Fw"] * self.mem
              - p["imb"] * math.sin(math.radians(self.thw)) + Th)
        det = a11 * a22 - a12 * a12
        wm = (b1 * a22 - a12 * b2) / det; ww = (a11 * b2 - a12 * b1) / det
        self.wm, self.ww = wm, ww
        self.thm += dt * wm; d = dt * ww; self.thw += d
        sg = 1.0 if d > 0 else -1.0 if d < 0 else 0.0
        self.mem = min(1.0, max(-1.0, self.mem + d / p["wwidth"] * (1.0 - self.mem * sg)))
        self.Ts = K * (self.thw - self.thm) / p["g"]


def hcs(addr, dd):
    """Honda CAN checksum (4 bit) over id + payload, last nibble excluded."""
    x = 0; aa = addr
    while aa: x += aa & 0xF; aa >>= 4
    for k, y in enumerate(dd): x += (y >> 4) + ((y & 0xF) if k < len(dd) - 1 else 0)
    return (8 - x) & 0xF


def load_params(path):
    r = json.load(open(path)); return r["params"], r.get("sign", -1)


def _tlog(t_sys, tmap, lo, boot):
    import periph
    tv = t_sys / periph.F_SYS
    return tmap.log(tv) if tmap is not None else tv - boot + lo


class ClosedLoop:
    DROP = (0x156,)

    def __init__(self, params, sign=-1, kh=0.0, bh=0.0, warm=1.5, cmd=0xFFF86AA8, sub=0.0005, chunk=0.001, rack_stop=None):
        self.rack_stop = rack_stop; self.d = float(params.get("d", 0.0)); self.uh = []; self.p = params; self.S = sign; self.kh = kh; self.bh = bh; self.warm = warm; self.cmd = cmd
        self.sub = sub; self.chunk = chunk; self.dropped = []; self.di = 0; self.cl = False; self.t_cl = None; self.st = None

    # --- frames: the logged 0x156 after the closed-loop start become templates re-written from the plant
    def build_frames_hook(self, bf0):
        me = self
        def bf(d_, lo, hi, boot, *a, **kw):
            fr = bf0(d_, lo, hi, boot, *a, **kw); keep = []
            tmap = kw.get("tmap") or (a[0] if a else None)
            me.t_cl = lo + me.warm; me.dropped = []; me.di = 0
            for f in fr:
                if f[1] in me.DROP and _tlog(f[0], tmap, lo, boot) >= me.t_cl: me.dropped.append(f)
                else: keep.append(f)
            me.dropped.sort(key=lambda f: f[0]); return keep
        return bf

    # --- after replay.setup: sensors read the plant once closed, run() is chunked
    def attach(self, a, b, m, sens, d):
        import periph, replay, sensors, ctypes
        self.a, self.b, self.m, self.sens, self.F = a, b, m, sens, periph.F_SYS
        self.L = periph._L
        self.L.pm_motor_push.argtypes = [ctypes.c_void_p, ctypes.c_int64, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double]
        self.PHASE = sensors.PHASE
        t0 = replay.seg_t0(d)
        cs = [((x[0] - t0) / 1e9, x[2], x[5]) for x in d["carState"] if x[0] >= t0]
        self.log_rate = sensors.Series([c[0] for c in cs], [c[1] for c in cs])
        self.log_v = sensors.Series([c[0] for c in cs], [c[2] for c in cs])
        self.log_ang = getattr(sens, "angle_log", sens.angle)
        ang0, tq0 = sens.angle.at, sens.torque.at
        self.log_ang_at = self.log_ang.at if self.log_ang is not sens.angle else ang0
        self.log_tq_at = tq0
        sens.angle.at = lambda t: (self.st.thm + self.st.wm * (t - self.t_state)) if self.cl else ang0(t)
        sens.torque.at = lambda t: (-self.st.Ts) if self.cl else tq0(t)
        run0 = b.run
        def run(budget, until, *k, **kw):
            r = None
            while True:
                if not self.cl and self.tl() >= self.t_cl: self.begin()
                now = m.now()
                if now >= until: return r
                t_end = min(until, now + int(self.chunk * self.F))
                self.inject_156(t_end)
                r = run0(budget, t_end, *k, **kw)
                if self.cl: self.integrate()
                if r and "budget" not in str(r): return r
                if m.now() < t_end: return r
        b.run = run
        STATE.update(t_closed=None, max_abs_thw=0.0, max_abs_thm=0.0, max_abs_u=0, n_steps=0, nonfinite=False, cmd=hex(self.cmd), sign=self.S,
                     rack_stop_deg=self.rack_stop, rackstop_steps=0)

    def tl(self): return self.a.tmap.log(self.m.now() / self.F)

    def begin(self):
        tl = self.tl(); th = self.log_ang_at(tl); w = self.log_rate.at(tl)
        self.st = Stepper(self.p, th, w, self.log_v.at(tl)); self.t_state = tl; self.uh = []
        self.cl = True; STATE["t_closed"] = round(tl, 3); self.push()

    def push(self):
        self.L.pm_motor_push(self.m._p, int(self.m.now()), float(self.st.thm), float(self.st.wm), float(self.sens.ke), float(self.PHASE))

    def inject_156(self, t_end_sys):
        fr = []
        while self.di < len(self.dropped) and self.dropped[self.di][0] <= t_end_sys:
            f = self.dropped[self.di]; self.di += 1; bb = bytearray(f[4])
            if self.cl:
                bb[0:2] = struct.pack(">h", max(-32767, min(32767, int(round(-10.0 * self.st.thw)))))
                bb[2:4] = struct.pack(">h", max(-32767, min(32767, int(round(-self.st.ww)))))
                bb[-1] = (bb[-1] & 0xF0) | hcs(0x156, bb)
            fr.append((f[0], f[1], f[2], f[3], bytes(bb)) + tuple(f[5:]))
        if fr: self.m.can[0].inject_rx(fr)

    def u_at(self, t):
        """zero-order hold of the command history (each command applies from the chunk end it was read at)."""
        u = 0.0
        for ts, uv in self.uh:
            if ts <= t: u = uv
            else: break
        return u

    def hand(self, t):
        if not (self.kh or self.bh): return 0.0
        return self.kh * (self.log_ang_at(t) - self.st.thw) + self.bh * (self.log_rate.at(t) - self.st.ww)

    def integrate(self):
        tl1 = self.tl(); span = tl1 - self.t_state
        if span <= 0: return
        v = self.b.cpu.read(self.cmd, 2); v = v - 0x10000 if v & 0x8000 else v
        self.uh.append((tl1, self.S * v))                          # command history: the fit's delay d (command -> torque)
        while len(self.uh) > 2 and self.uh[1][0] <= tl1 - self.d - 0.01: self.uh.pop(0)
        n = max(1, int(round(span / self.sub))); dt = span / n
        for k in range(n):
            t = self.t_state + (k + 0.5) * dt
            self.st.step(self.u_at(t - self.d), self.log_v.at(t), dt, self.hand(t))
            rs = self.rack_stop
            if rs is not None and abs(self.st.thm) > rs:              # rack end stop (prove_v3 RACKSTOP semantics)
                self.st.thm = math.copysign(rs, self.st.thm)
                if self.st.wm * self.st.thm > 0: self.st.wm = 0.0
                STATE["rackstop_steps"] += 1
        self.t_state = tl1
        if not math.isfinite(self.st.thw): STATE["nonfinite"] = True; self.st.__init__(self.p, 0.0, 0.0, 0.0)
        STATE["max_abs_thw"] = max(STATE["max_abs_thw"], abs(self.st.thw)); STATE["max_abs_thm"] = max(STATE["max_abs_thm"], abs(self.st.thm)); STATE["max_abs_u"] = max(STATE["max_abs_u"], abs(v))
        STATE["n_steps"] += n
        self.push()


def patch_vdyn_standin(replay, period=0.02):
    """BENCH STAND-IN (opt-in, TJB_VDYN=1): synthesize CAN 0x1EA VEHICLE_DYNAMICS (opendbc honda: LAT_ACCEL 7|16 signed
    0.0015 m/s2, LONG_ACCEL 23|16 = 0, COUNTER 61|2, CHECKSUM 59|4) every `period` s; lat accel = v * yawRate when the
    segment carries 'yaw', else 0.  Why: TJB RX slot 14 (descriptor 0x3D900 row 14) supervises 0x1EA; absent, timer
    0xFFF8D1FA reaches 15000 ticks (~60 s) -> 0xFFF8D0C8 b2 -> latch 0xFFF86915 -> enable machine to state 1.  The RDX logs
    carry no 0x1EA on any bus while the car's EPS stays active 10+ min, so this is a bench-only gap."""
    bf0 = replay.build_frames
    def bf(d_, lo, hi, boot, *a, **kw):
        import periph
        fr = bf0(d_, lo, hi, boot, *a, **kw)
        tmap = kw.get("tmap") or (a[0] if a else None) or replay.TimeMap(lo, boot)
        t0 = replay.seg_t0(d_); cs = [((x[0] - t0) / 1e9, x[5]) for x in d_["carState"] if x[0] >= t0]
        yw = [((t - t0) / 1e9, y) for t, y in d_.get("yaw", []) if t >= t0]
        ts = [c[0] for c in cs]; tys = [c[0] for c in yw]; k = 0; t = lo
        while t < hi:
            v = cs[min(len(cs) - 1, bisect.bisect_left(ts, t))][1]
            y = yw[min(len(yw) - 1, bisect.bisect_left(tys, t))][1] if yw else 0.0
            b = bytearray(8); b[0:2] = struct.pack(">h", max(-32767, min(32767, int(round(v * y / 0.0015)))))
            b[7] = (k & 3) << 4; b[7] |= hcs(0x1EA, b); k += 1
            fr.append((int(tmap.virt(t) * periph.F_SYS), 0x1EA, False, False, bytes(b), "standin1EA")); t += period
        fr.sort(key=lambda f: f[0]); return fr
    replay.build_frames = bf


def patch_attach(replay, fit=None, kh=0.0, bh=0.0, warm=1.5, sign=None, cmd=None, rack_stop="car"):
    """Install the closed-loop plant on `replay` (the sh2a_emu replay module) before replay.setup().
    rack_stop: "car" (default) = RACK_STOP_PUB[CAR]; None = off; a float = stop in published deg."""
    p, S = load_params(fit or DEFAULT_FIT)
    if sign is not None: S = sign
    car = os.environ.get("CAR", "TJB")
    if rack_stop == "car": rack_stop = RACK_STOP_PUB[car]
    cl = ClosedLoop(p, S, kh, bh, warm, cmd if cmd is not None else CMD_ADDR.get(car, 0xFFF86AA8), rack_stop=rack_stop)
    replay.build_frames = cl.build_frames_hook(replay.build_frames)
    s0 = replay.setup
    def setup(a, *k, **kw):
        res = s0(a, *k, **kw); b, m, can, tx, sens, d = res[:6]
        cl.attach(a, b, m, sens, d); return res
    replay.setup = setup
    atexit.register(lambda: print("tjb_plant:", json.dumps(STATE), file=sys.stderr))
    return cl


def install_from_env():
    """Read the TJB_PLANT / TJB_VDYN env switches; with neither set this does nothing (bit-identical bench)."""
    import replay
    out = None
    if os.environ.get("TJB_VDYN") == "1": patch_vdyn_standin(replay)
    v = os.environ.get("TJB_PLANT")
    if v:
        g = lambda k, dflt: float(os.environ.get(k, dflt))
        sg = os.environ.get("TJB_PLANT_SIGN"); cm = os.environ.get("TJB_PLANT_CMD"); rs = os.environ.get("TJB_PLANT_RACKSTOP", "1")
        rs = "car" if rs == "1" else None if rs == "0" else float(rs)
        out = patch_attach(replay, None if v == "1" else v, g("TJB_PLANT_KH", 0), g("TJB_PLANT_BH", 0), g("TJB_PLANT_WARM", 1.5),
                           int(sg) if sg else None, int(cm, 16) if cm else None, rs)
    return out
