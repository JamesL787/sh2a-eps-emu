"""V5 steering plant (motor/pinion side of the torsion bar), fitted by plant_fit.py.

Conventions (FACT, plant_data.py / plant_fit.py checks on route be):
  theta  = carState.steeringAngleDeg = -0.1 * raw 0x14A word 0 (deg). This is the angle sensors.py feeds the resolver
           with (theta_e = K_E * theta), i.e. the motor-side angle (the EPS derives 0x14A from the motor resolver).
  u_raw  = 0x6A3 word 0 = 0xFFF801B2 (final motor setpoint, firmware counts, BE s16).
  tq_raw = raw 0x18F word 0 = the firmware torque word x31/16 (sensors.py convention); carState.steeringTorque = -tq_raw.
  Static check (hands-off, |rate| < 2 deg/s, v > 8 m/s): u_raw ~ -13.3*theta - 0.144*theta*v^2 - 0.275*tq_raw (R^2 0.51),
  i.e. the motor torque in the +theta direction is U = -u_raw and the driver torque is T = -tq_raw.

Model (torques in motor-command counts):
  J * dw/dt = U(t - d) + g * T(t) - Ta - c * w - Fc(v) * sgn(w) - b0          (Coulomb: stick/slip, implicit)
  Ta        = aligning/elastic load: target k(v)*theta, k(v) = k0 + k2*v^2 (k3*theta^3 optional), followed through
              a first-order lag with time constant sigma / max(v, v_min) (tyre relaxation length sigma; sigma = 0 -> none)
  Fc(v)     = Fc + Fs * exp(-v / 2 m/s)                                           (extra scrub friction near standstill)
              sgn(w) = Coulomb stick/slip if ws == 0, else tanh(w / ws) (smooth, linearised implicitly)
  b0        = global bias; plus an optional per-window bias b_w (unmeasured road bank/crown torque and friction
              hysteresis state) estimated from the window's first 0.25 s assuming equilibrium (init_bias); it is part
              of the initial state, computed from logged signals before the free run, never from the simulated output
  dtheta/dt = w
The torque sensor measures the torsion-bar twist, i.e. exactly the torque transmitted from the upper column/hand to the
pinion side, so T enters as an input with one scale g (no hand model needed for identification).
Integration: implicit Euler for damping and (sigma = 0) the spring, implicit Coulomb (stick if the friction can hold), exact exponential for
the relaxation lag; stable at the 5 ms fitting step and the 0.25 ms closed-loop step.
"""
import math
import numpy as np

PARAM_NAMES = ("J", "c", "Fc", "Fs", "ws", "k0", "k2", "k3", "g", "b0", "sigma", "d")
V_MIN = 1.0


def fc_of_v(p, v):
    return p["Fc"] + p["Fs"] * np.exp(-np.asarray(v) / 2.0)


def init_bias(p, U, T, V, th, w):
    """Per-window bias from the first samples (arrays (W, n0)): mean of U + g*T - k(v)*theta - c*w - F(w) - b0."""
    k = p["k0"] + p["k2"] * V ** 2
    fr = fc_of_v(p, V) * (np.tanh(w / p["ws"]) if p["ws"] > 0 else 0.0)
    return np.mean(U + p["g"] * T - k * th - p["k3"] * th ** 3 - p["c"] * w - fr - p["b0"], axis=-1)


def _step(p, dt, th, w, Ta, U, T, v, bias):
    """One step (numpy arrays or floats). Returns th, w, Ta."""
    J, c, k3, g, ws, sig = p["J"], p["c"], p["k3"], p["g"], p["ws"], p["sigma"]
    k = p["k0"] + p["k2"] * v * v
    tgt = k * th + k3 * th ** 3
    if sig > 0:
        Ta = tgt + (Ta - tgt) * np.exp(-dt * np.maximum(v, V_MIN) / sig)
        A = 1.0 + dt * c / J
    else:
        Ta = tgt                                       # spring implicit: k*(theta + dt*w_new)
        A = 1.0 + dt * c / J + dt * dt * (k + 3 * k3 * th * th) / J
    rhs = w + dt / J * (U + g * T - Ta - p["b0"] - bias)
    F = fc_of_v(p, v)
    if ws > 0:
        x = w / ws; tnh = np.tanh(x); sl = (1.0 - tnh * tnh) / ws
        w = (rhs - dt / J * F * (tnh - sl * w)) / (A + dt / J * F * sl)
    else:
        f = dt * F / J
        w = np.where(np.abs(rhs) <= f, 0.0, (rhs - np.sign(rhs) * f) / A)
    th = th + dt * w
    return th, w, Ta


def simulate_batch(p, U, T, V, th0, w0, dt, bias=None):
    """Vectorised over windows. U, T, V: (W, N) arrays on a uniform grid of step dt (U already delayed by d, in the
    +theta convention U = -u_raw; T = -tq_raw). bias: (W,) per-window bias or None. Returns theta, w (W, N)."""
    W, N = U.shape
    th = np.empty((W, N)); w = np.empty((W, N))
    th[:, 0] = th0; w[:, 0] = w0
    t_ = np.asarray(th0, float).copy(); w_ = np.asarray(w0, float).copy()
    Ta = (p["k0"] + p["k2"] * V[:, 0] ** 2) * t_ + p["k3"] * t_ ** 3
    b = np.zeros(W) if bias is None else bias
    for n in range(1, N):
        t_, w_, Ta = _step(p, dt, t_, w_, Ta, U[:, n - 1], T[:, n - 1], V[:, n - 1], b)
        th[:, n] = t_; w[:, n] = w_
    return th, w


class Plant:
    """Scalar plant for the closed loop. step(dt, u_raw, tq_raw, v) advances by dt (call at >= 1 kHz; the motor
    delay d is applied by the caller, see DelayLine). Same arithmetic as simulate_batch (shared _step)."""
    def __init__(self, p, theta0, w0, v0=0.0, bias=0.0):
        self.p = dict(p); self.th = float(theta0); self.w = float(w0); self.bias = float(bias)
        self.Ta = (p["k0"] + p["k2"] * v0 ** 2) * self.th + p["k3"] * self.th ** 3
    def step(self, dt, u_raw, tq_raw, v):
        th, w, Ta = _step(self.p, dt, np.float64(self.th), np.float64(self.w), np.float64(self.Ta),
                          -float(u_raw), -float(tq_raw), float(v), self.bias)
        self.th, self.w, self.Ta = float(th), float(w), float(Ta)
        return self.th, self.w


class DelayLine:
    """u(t - d) from a history of (t, u) samples (piecewise linear)."""
    def __init__(self, d, u0=0.0):
        self.d = d; self.ts = [-1e9]; self.us = [u0]
    def push(self, t, u):
        self.ts.append(t); self.us.append(u)
        if len(self.ts) > 8192: del self.ts[:4096]; del self.us[:4096]
    def at(self, t):
        import bisect
        tt = t - self.d; ts = self.ts
        i = bisect.bisect_right(ts, tt)
        if i >= len(ts): return self.us[-1]
        if i <= 0: return self.us[0]
        t0, t1 = ts[i - 1], ts[i]
        return self.us[i - 1] + (self.us[i] - self.us[i - 1]) * (tt - t0) / (t1 - t0) if t1 > t0 else self.us[i]
