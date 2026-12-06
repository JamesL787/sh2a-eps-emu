"""Mazda column-EPS steering plant for the sh2a_emu harness (12-05). Torque-level model, no inverter electrics.

Signals (found by perturbation, 12-05; see README "Motor plant"):
  input   0xFFF850DA  s16 summed motor command (assist + LKAS). LKAS REQ +300 -> -358; driver torque +156 fw -> +17
                      assist at 80 kph (same sign as the driver torque word).
  torque  AD0 ch3/ch5 complementary torque-sensor main/sub (sum = sensor supply = relay rail). Antisymmetric raw
                      offset d (ch3 + d, ch5 - d) -> fw driver-torque word 0xFFF84284 = 156 * d / 0x400, clamp +-2176;
                      0x240 STEER_TORQUE_SENSOR follows (0x7F -> 0x78 at d = +0x400).
  angle   AD1 ch4/ch5 motor resolver sin/cos (excitation TIOC0A). Amplitude 19810 raw around 0x7FA0 / 0x8040;
                      fw angle 0xFFF8A590 = 0x8000 - theta_r * 65536/360, magnitude 0xFFF8A58A (2340) constant.
                      The car dump sits at theta_r = 39.2 deg.
  SAS     0x082 STEER_ANGLE (opendbc), sent by mz_drive from the hand-side angle.

ASSUMPTIONS (no car data to fit yet, all overridable by env PLANT_<NAME>):
  * fw torque units = 1/256 Nm at the column for both the torque word and the motor command (+-2176 = +-8.5 Nm
    sensor range; LKAS clamp 485 = 1.9 Nm).
  * positive fw torque = positive plant angle; opendbc left-positive, so STEER_ANGLE = -hand angle (LKAS REQ > 0 -> left).
  * resolver electrical degrees per column degree G = 120, sign RES_SIGN = -1: CALIBRATED so the EPS's own 0x241
    STEER_ANGLE_RATE (derived from the resolver: unchanged with 0x082 frozen, doubles with G) equals the hand-wheel
    rate in opendbc units and sign (G=16 read 1/7.5 of it, opposite sign). G = pole pairs x motor/column ratio.
  * mechanics: hand wheel J_h, torsion bar k_tb, column+reflected motor J_p, aligning stiffness k0 + k2 v^2,
    viscous c_p, Coulomb Fc + Fs exp(-v/2) (implicit, as plant.py).
Driver (DRIVER env): "hold" = hand impedance holding angle 0 plus small tremor; "off" = hands off.
"""
import math, os

def _p(name, default): return float(os.environ.get("PLANT_" + name, default))

P = dict(J_h=_p("J_H", 0.035), k_tb=_p("K_TB", 115.0), c_tb=_p("C_TB", 0.05),
         J_p=_p("J_P", 0.045), c_p=_p("C_P", 0.4), k0=_p("K0", 1.0), k2=_p("K2", 0.016),
         Fc=_p("FC", 0.3), Fs=_p("FS", 2.5), ws=_p("WS", 0.02),
         k_d=_p("K_D", 8.0), c_d=_p("C_D", 0.6), noise=_p("NOISE", 0.08),
         G=_p("G", 120.0), res_sign=_p("RES_SIGN", -1.0), res_ofs=_p("RES_OFS", 39.2), res_amp=_p("RES_AMP", 19810.0))
FW_PER_NM = 256.0                 # fw torque counts per Nm (ASSUMPTION)
RAW_PER_FW = 0x400 / 156.0        # ch3/ch5 antisymmetric raw per fw torque count (measured)
U_ADDR = 0xFFF850DA
DT_S = 0.25e-3


class Plant:
    def __init__(self, m, v_mps, driver=None, F=None):
        import periph
        self.m, self.v, self.F = m, v_mps, F or periph.F_SYS
        self.driver = driver or os.environ.get("DRIVER", "hold")
        self.th_h = self.w_h = self.th_p = self.w_p = 0.0
        self.t = 0.0; self.u = 0.0; self.T_tb = 0.0; self.steps = 0
        self.dt = DT_S

    # ---- inputs/outputs
    def _u_nm(self):
        raw = self.m.cpu.read(U_ADDR, 2)
        if raw & 0x8000: raw -= 0x10000
        return raw / FW_PER_NM

    def driver_torque(self, t):
        if self.driver == "off": return 0.0
        n = P["noise"] * (0.6 * math.sin(2 * math.pi * 3.1 * t) + 0.3 * math.sin(2 * math.pi * 5.3 * t + 1.0)
                          + 0.25 * math.sin(2 * math.pi * 7.7 * t + 2.0))
        return -P["k_d"] * self.th_h - P["c_d"] * self.w_h + n

    def advance(self, now_sys):
        t_now = now_sys / self.F
        if t_now - self.t > 0.5: self.t = t_now - 0.5            # never integrate a huge backlog
        if self.t + self.dt > t_now: return
        self.u = self._u_nm()                                      # sample-and-hold per advance call
        while self.t + self.dt <= t_now:
            self._step(self.dt); self.t += self.dt

    def _step(self, dt):
        v = self.v
        self.T_tb = P["k_tb"] * (self.th_h - self.th_p) + P["c_tb"] * (self.w_h - self.w_p)
        a_h = (self.driver_torque(self.t) - self.T_tb) / P["J_h"]
        k = P["k0"] + P["k2"] * v * v
        F = P["Fc"] + P["Fs"] * math.exp(-v / 2.0)
        J, ws = P["J_p"], P["ws"]
        rhs = self.w_p + dt / J * (self.T_tb + self.u - k * self.th_p - P["c_p"] * self.w_p)
        x = self.w_p / ws; tn = math.tanh(x); sl = (1 - tn * tn) / ws
        self.w_p = (rhs - dt / J * F * (tn - sl * self.w_p)) / (1 + dt / J * F * sl)
        self.w_h += dt * a_h
        self.th_h += dt * self.w_h; self.th_p += dt * self.w_p
        self.steps += 1

    # ---- sensor views
    def torque_raw_offset(self, now):
        self.advance(now)
        return int(self.T_tb * FW_PER_NM * RAW_PER_FW)

    def resolver_pair(self, now):
        """(ch4 (TIOC0A=0, =1), ch5 (TIOC0A=0, =1)) raw for the current rotor angle."""
        self.advance(now)
        th = math.radians(P["res_ofs"] + P["res_sign"] * P["G"] * math.degrees(self.th_p))
        s, c = int(P["res_amp"] * math.sin(th)), int(P["res_amp"] * math.cos(th))
        return ((0x7FA0 - s) & 0xFFC0, (0x7FA0 + s) & 0xFFC0), ((0x8040 - c) & 0xFFC0, (0x8040 + c) & 0xFFC0)

    def sas_deg(self):
        return -math.degrees(self.th_h)        # opendbc STEER_ANGLE, left positive (ASSUMPTION, see docstring)

    def fw(self):
        rd = lambda a: (lambda r: r - 0x10000 if r & 0x8000 else r)(self.m.cpu.read(a, 2))
        return "fw tq %+5d lkas %+5d cmd %+5d res %04x" % (rd(0xFFF84284), rd(0xFFF85038), rd(U_ADDR), self.m.cpu.read(0xFFF8A590, 2))

    def rate_dps(self): return -math.degrees(self.w_h)

    def row(self):
        return self.fw() + " | " + "hand %+7.2f deg  col %+7.2f deg  rate %+7.1f deg/s  T_tb %+6.2f Nm  U %+6.2f Nm" % (
            math.degrees(self.th_h), math.degrees(self.th_p), math.degrees(self.w_p), self.T_tb, self.u)
