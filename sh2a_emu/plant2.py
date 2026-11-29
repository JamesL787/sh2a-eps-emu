"""Two-mass steering plant (PLANT_DF follow-up, 2026-11-16).

Why: the single-mass plant (plant.py) cannot match the car's command->rate gain at 2-3 Hz, which rises from 1 to 3 Hz
on the car (PLANT_DF_RESULTS.md). The steering wheel sits on the torsion bar above the motor; the EPS resolver (and
so 0x14A / carState.steeringAngleDeg) measures the MOTOR side, and the torque sensor measures the bar twist.

Conventions as plant.py: theta_m = carState.steeringAngleDeg (motor side, deg); U = -u_raw (final command counts, +theta);
torque-sensor reading T = carState.steeringTorque = -tq_raw. All torques in final-command counts.

  motor/rack side:  Jm*dwm/dt = U + tau - Ta - c*wm - F*tanh(wm/ws) - b0
                    Ta -> (k0 + k2*v^2)*theta_m through the tyre lag sigma/max(v, 1)          (as plant.py)
  wheel:            Jw*dww/dt = -tau - kh*theta_w - cw*ww - Fw*mem - imb*sin(theta_w) + Th      (Th = extra hand torque, 0 here)
                    mem: column friction memory above the bar, -1..1, reverses over wwidth deg of wheel travel (Dahl;
                    the learner's TorqueSensor model, a separate driver-yield learner:
                    reading = offset + inertia*accel + friction*memory + imbalance*sin(angle), Clarity
                    inertia -0.20 counts/(deg/s^2), friction -91, imbalance -127 counts, FRICTION_WIDTH 0.1 deg).
                    In motor counts: Jw = 0.20*g, Fw = 91*g, imb = 127*g.
  bar:              tau = K*(theta_w - theta_m);   sensor  T_sim = tau / g                    (g = counts of motor torque per
                                                                                               torque-sensor count, static 0.275)
  kh, cw: a resting hand (stiffness/damping to ground through the rim) plus the upper-column bearing damping.
The friction term defaults to a column-load fit ( friction 314, knee
2 deg/s, c 6.83, k0 7.0, k1 0.219), which matched the car's 0.4-1.5 Hz gain and its amplitude dependence.

Integration: implicit Euler in (wm, ww) with the tanh friction linearised about the current wm (a 2x2 solve per step,
vectorised over windows); exact exponential tyre lag. Stable at 1 ms with K up to ~1e4.
"""
import math
import numpy as np

DEFAULT = dict(Jm=0.05, Jw=0.06, K=60.0, kh=0.0, cw=0.1, Fw=27.3, wwidth=0.1, imb=38.1, c=6.83, Fc=314.0, ws=2.0, k0=7.0, k2=0.2186,
               sigma=0.3475, b0=0.0, g=0.3, d=0.003)


def simulate_batch(p, U, V, thm0, wm0, dt, Th=None):
    """U, V: (W, N) on a uniform grid (U already delayed). Starts at rest in the bar (theta_w = theta_m, ww = wm).
    Returns theta_m, wm, T_sim (W, N)."""
    W, N = U.shape
    Jm, Jw, K, kh, cw, c, F, ws = (p[k] for k in ("Jm", "Jw", "K", "kh", "cw", "c", "Fc", "ws"))
    thm = np.asarray(thm0, float).copy(); wm = np.asarray(wm0, float).copy()
    thw = thm.copy(); ww = wm.copy(); mem = np.sign(wm) * 1.0
    Fw, wwd, imb = p["Fw"], p["wwidth"], p["imb"]
    Ta = (p["k0"] + p["k2"] * V[:, 0] ** 2) * thm
    out_th = np.empty((W, N)); out_w = np.empty((W, N)); out_T = np.empty((W, N))
    out_th[:, 0] = thm; out_w[:, 0] = wm; out_T[:, 0] = 0.0
    a22 = Jw / dt + K * dt + kh * dt + cw
    for n in range(1, N):
        v = V[:, n - 1]; u = U[:, n - 1]
        tgt = (p["k0"] + p["k2"] * v * v) * thm
        if p["sigma"] > 0: Ta = tgt + (Ta - tgt) * np.exp(-dt * np.maximum(v, 1.0) / p["sigma"])
        else: Ta = tgt
        x = wm / ws; th_ = np.tanh(x); f0 = F * th_; s = F * (1 - th_ * th_) / ws
        a11 = Jm / dt + K * dt + c + s
        a12 = -K * dt
        b1 = Jm * wm / dt + u + K * (thw - thm) - Ta - f0 + s * wm - p["b0"]
        b2 = Jw * ww / dt - K * (thw - thm) - kh * thw - Fw * mem - imb * np.sin(np.radians(thw)) + (0.0 if Th is None else Th[:, n - 1])
        det = a11 * a22 - a12 * a12
        wm_n = (b1 * a22 - a12 * b2) / det
        ww_n = (a11 * b2 - a12 * b1) / det
        wm, ww = wm_n, ww_n
        thm = thm + dt * wm; dthw = dt * ww; thw = thw + dthw
        mem = np.clip(mem + dthw / wwd * (1.0 - mem * np.sign(dthw)), -1.0, 1.0)
        out_th[:, n] = thm; out_w[:, n] = wm; out_T[:, n] = K * (thw - thm) / p["g"]
    return out_th, out_w, out_T


def natural_freqs(p):
    """Small-signal (friction slope at rest, no tyre lag) undamped modes, Hz, for a sanity check."""
    s = p["Fc"] / p["ws"]
    k = p["k0"]
    M = np.diag([p["Jm"], p["Jw"]]); Kx = np.array([[k + p["K"], -p["K"]], [-p["K"], p["K"] + p["kh"]]])
    ev = np.linalg.eigvals(np.linalg.solve(M, Kx))
    return np.sort(np.sqrt(np.abs(ev)) / (2 * np.pi)), s


# ---- closed-loop use (oploop.py --plant2) -------------------------------------------------------------------------
# Torque-sensor passive model of the learner (learner TorqueSensor, Clarity), in sensor counts, used to
# split the LOGGED reading into the driver's part: driver = reading - (offset + inertia*accel + friction*mem + imb*sin).
TS_CLARITY = dict(offset=-54.0, inertia=-0.20, friction=-91.0, imbalance=-127.0, width=0.1)
DRIVER_DEADBAND = 150.0      # sensor counts: the learner's quiet residual is < 150 on 99 % of frames


class Plant2:
    """Scalar two-mass plant with the same arithmetic as simulate_batch. step(dt, u_raw, v, th_driver) where u_raw is the
    (delayed) 801B2 command and th_driver the driver's torque on the rim in sensor counts (carState.steeringTorque
    sign). reading() = the torque-sensor value the firmware sees, in carState.steeringTorque counts (incl. offset)."""
    def __init__(self, p, theta0, w0, v0=0.0, offset=TS_CLARITY["offset"]):
        self.p = dict(p); self.thm = float(theta0); self.wm = float(w0); self.thw = self.thm; self.ww = self.wm
        self.mem = math.copysign(1.0, w0) if w0 else 0.0; self.offset = offset
        self.Ta = (p["k0"] + p["k2"] * v0 ** 2) * self.thm
        # 2026-11-17 big-turn fix (optional, default off = old behaviour): the car's torque sensor does not grow with rim
        # rate (~-0.5 sensor counts per deg/s, 0-220 deg/s) or with angle beyond the imbalance sin, but cw*ww and kh*thw do.
        #   cw_ws > 0: rim damping saturates, cw*cw_ws*tanh(ww/cw_ws) (small-signal slope unchanged = cw)
        #   kh_tau > 0: rim stiffness acts on thw - anchor, the anchor following thw with time constant kh_tau (high-pass)
        self.anc = self.thw
    @property
    def th(self): return self.thm
    @property
    def w(self): return self.wm
    def reading(self):
        return self.p["K"] * (self.thw - self.thm) / self.p["g"] + self.offset
    def step(self, dt, u_raw, v, th_driver=0.0):
        p = self.p; Jm, Jw, K, kh, cw, c, F, ws = (p[k] for k in ("Jm", "Jw", "K", "kh", "cw", "c", "Fc", "ws"))
        u = -float(u_raw); thm, wm, thw, ww = self.thm, self.wm, self.thw, self.ww
        tgt = (p["k0"] + p["k2"] * v * v) * thm
        self.Ta = tgt + (self.Ta - tgt) * math.exp(-dt * max(v, 1.0) / p["sigma"]) if p["sigma"] > 0 else tgt
        th_ = math.tanh(wm / ws); f0 = F * th_; s = F * (1 - th_ * th_) / ws
        cws = p.get("cw_ws", 0.0); ktau = p.get("kh_tau", 0.0)
        if cws > 0:
            tw = math.tanh(ww / cws); fw0 = cw * cws * tw; sw = cw * (1 - tw * tw)
        else:
            fw0 = cw * ww; sw = cw
        anc = self.anc if ktau > 0 else 0.0
        a11 = Jm / dt + K * dt + c + s; a12 = -K * dt; a22 = Jw / dt + K * dt + kh * dt + sw
        b1 = Jm * wm / dt + u + K * (thw - thm) - self.Ta - f0 + s * wm - p["b0"]
        b2 = (Jw * ww / dt - K * (thw - thm) - kh * (thw - anc) - fw0 + sw * ww - p["Fw"] * self.mem
              - p["imb"] * math.sin(math.radians(thw)) + p["g"] * th_driver)
        det = a11 * a22 - a12 * a12
        wm = (b1 * a22 - a12 * b2) / det; ww = (a11 * b2 - a12 * b1) / det
        self.thm = thm + dt * wm; d = dt * ww; self.thw = thw + d; self.wm, self.ww = wm, ww
        if ktau > 0: self.anc += (self.thw - self.anc) * (1.0 - math.exp(-dt / ktau))
        if d: self.mem = min(1.0, max(-1.0, self.mem + d / p["wwidth"] * (1.0 - self.mem * math.copysign(1.0, d))))
        return self.thm, self.wm


class DriverFromLog:
    """Driver torque (sensor counts) from the logged reading minus the learner's passive model on the LOGGED angle,
    zeroed inside DRIVER_DEADBAND (quiet hands -> 0). th_log/rate_log: callables of log time."""
    def __init__(self, tq_log, th_log, rate_log, ts=TS_CLARITY, dead=DRIVER_DEADBAND):
        self.tq, self.th, self.rate, self.ts, self.dead = tq_log, th_log, rate_log, ts, dead
    def at(self, tl):
        ts = self.ts; h = 0.01
        acc = (self.rate(tl + h) - self.rate(tl - h)) / (2 * h)
        r1, r0 = self.rate(tl), self.rate(tl - 0.02)
        mem = math.copysign(1.0, r1) if abs(r1) > 0.5 else (math.copysign(1.0, r0) if r0 else 0.0)
        passive = ts["offset"] + ts["inertia"] * acc + ts["friction"] * mem + ts["imbalance"] * math.sin(math.radians(self.th(tl)))
        x = self.tq(tl) - passive
        return 0.0 if abs(x) < self.dead else x - math.copysign(self.dead, x)
