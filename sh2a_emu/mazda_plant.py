"""Closed-loop steering column for the Mazda CX-5 replay (`replay.py --target mazda-cx5 --plant`).

The mechanics are the column model of `mazda/mz_plant.py` (Mazda3 harness): hand wheel J_h, torsion bar k_tb,
column plus reflected motor J_p, aligning stiffness k0 + k2 v^2, viscous and Coulomb friction, same defaults and the
same `PLANT_<NAME>` overrides. What differs on this image is the I/O:

  torque sensor  AD0DR3 / AD0DR5, 0x8000 -+ delta, through the same scale as sensors.MazdaSensors: one 0x240
                 STEER_TORQUE_SENSOR count is 25.6 counts of the driver-torque word 0xFFF84284. ASSUMED 1/256 Nm per
                 0xFFF84284 count (as mz_plant), so one 0x240 count is 0.1 Nm.
  resolver       AD1DR4 / AD1DR5 at the column angle, 101.67 electrical degrees per steering degree
                 (sensors.MazdaSensors, from the firmware's own conversion at 0x2928A).
  motor torque   input "current" (default): the PMSM model's q current, T = -1.5 lambda ke iq (power balance of
                 periph_core.c motor_integrate: electrical angle = offset - ke x steering angle). Its rotor angle is
                 pushed from the column, so back-EMF and the current loop see the plant's motion.
                 input "command": the firmware's assist + LKAS word 0xFFF850DE (Mazda3: 0xFFF850DA), ASSUMED 1/256 Nm.
  0x082 STEER    rebuilt by replay.py from the hand-wheel angle (the logged frame keeps its counter and other bytes).

Angles and torques use the log's sign: positive 0x240 torque turns towards positive 0x086 / 0x082 angle (the driver
holds torque with the sign of the angle on every logged drive at speed, correlation +0.55..+0.66).

Driver models (`--driver`): hold (hand impedance at 0 + small tremor, as mz_plant), off, steps (torque steps
+-1, +-2, +-3 Nm, 1 s on and 1 s off, with hand damping only: the assist-only feel scenario), log (the logged 0x240
torque applied as hand torque, with hand damping, until `--release` log time, then hands off).
"""
import math, os

import periph


def _p(name, default): return float(os.environ.get("PLANT_" + name, default))


# mz_plant.py defaults, read at import like there
P = dict(J_h=_p("J_H", 0.035), k_tb=_p("K_TB", 115.0), c_tb=_p("C_TB", 0.05),
         J_p=_p("J_P", 0.045), c_p=_p("C_P", 0.4), k0=_p("K0", 1.0), k2=_p("K2", 0.016),
         Fc=_p("FC", 0.3), Fs=_p("FS", 2.5), ws=_p("WS", 0.02),
         k_d=_p("K_D", 8.0), c_d=_p("C_D", 0.6), noise=_p("NOISE", 0.08))
DT_S = 0.25e-3
FW_PER_NM = 256.0                              # ASSUMED, as mz_plant
FW_PER_CAN = 25.6                              # 0x240 byte 0 count per 0xFFF84284 count (0x23400)
TORQUE_ADC_PER_CAN = 25.6 * 2**17 / 0x4E66     # sensors.MazdaSensors.TORQUE_ADC_PER_COUNT
KE = 360 * 16 * 2**20 / (32768 * 1813)         # sensors.MazdaSensors.ELECTRICAL_DEG_PER_STEERING_DEG
RESOLVER_AMPLITUDE = 21500
COMMAND_WORD = 0xFFF850DE                      # assist + LKAS (0x4A800), before the 0x28558 limiters
STEP_LEVELS = (1.0, -1.0, 2.0, -2.0, 3.0, -3.0)
STEP_ON, STEP_OFF = 1.0, 1.0

# KSD5 RAM the plant runs record (see MERGE_NOTES.md for the Mazda3 equivalents)
TRACE_WORDS = (("state", 0xFFF85C20, 1, False), ("hands_off", 0xFFF85C38, 1, False),
               ("driver_tq", 0xFFF84284, 2, True), ("driver_tq_lpf", 0xFFF8500C, 2, True),
               ("assist", 0xFFF850DC, 2, True), ("assist_lkas", 0xFFF850DE, 2, True),
               ("lkas", 0xFFF85038, 2, True), ("lkas_final", 0xFFF8503C, 2, True),
               ("ho_a", 0xFFF85C54, 2, False), ("ho_b", 0xFFF85C56, 2, False), ("ho_c", 0xFFF85C58, 2, False))


class ColumnPlant:
    """Steering column closed around the emulated firmware. Same sensor interface as sensors.MazdaSensors."""

    def __init__(self, machine, cpu, tmap, clock_hz, speed, driver="hold", source="current", motor=None,
                 angle0=0.0, motor_lambda=None, driver_log=None, release=None):
        if driver not in ("hold", "off", "steps", "log"):
            raise ValueError(f"unknown driver model: {driver}")
        if source not in ("current", "command"):
            raise ValueError(f"unknown plant input: {source}")
        if driver == "log" and driver_log is None:
            raise ValueError("driver model 'log' needs the logged 0x240 torque")
        self.driver_log, self.release = driver_log, release   # sensors.Series of 0x240 counts; log time or None
        self.machine, self.cpu, self.tmap, self.clock_hz = machine, cpu, tmap, clock_hz
        self.speed = speed                     # sensors.Series of km/h over log time, or a constant
        self.driver, self.source = driver, source
        self.motor = motor                     # periph motor handle (set_push / _get), current input only
        self.ke = KE
        self.angle0 = angle0                   # 0x082 = angle0 + hand angle
        import mazda_power
        lam = mazda_power.MOTOR_LAMBDA if motor_lambda is None else motor_lambda
        self.ke_motor = mazda_power.DIRECTION * self.ke
        self.nm_per_amp = -1.5 * lam * self.ke_motor
        self.th_h = self.w_h = self.th_p = self.w_p = 0.0
        self.T_tb = self.T_drv = self.u = 0.0
        self.t = 0.0
        self.trace = []
        self._next_trace = 0.0
        # sensors.MazdaSensors attributes that replay / mazda_power read
        self.torque = self.angle = None
        self.angle_start = 0.0
        machine.adcs[0].value_fn = self.ad0
        machine.adcs[1].value_fn = self.ad1

    # ---- time
    def log_time(self, now):
        return max(self.tmap.start, self.tmap.log(now / self.clock_hz))

    def v_mps(self, now):
        s = self.speed
        kph = s.at(self.log_time(now)) if hasattr(s, "at") else float(s)
        return kph / 3.6

    # ---- inputs
    def driver_torque(self, t):
        if self.driver == "off":
            return 0.0
        if self.driver == "log":
            tl = max(self.tmap.start, self.tmap.log(t))
            if self.release is not None and tl >= self.release:
                return 0.0
            return self.driver_log.at(tl) * FW_PER_CAN / FW_PER_NM - P["c_d"] * self.w_h
        if self.driver == "steps":
            period = STEP_ON + STEP_OFF
            k = int(t // period)
            on = (t - k * period) < STEP_ON
            return (STEP_LEVELS[k % len(STEP_LEVELS)] if on else 0.0) - P["c_d"] * self.w_h
        n = P["noise"] * (0.6 * math.sin(2 * math.pi * 3.1 * t) + 0.3 * math.sin(2 * math.pi * 5.3 * t + 1.0)
                          + 0.25 * math.sin(2 * math.pi * 7.7 * t + 2.0))
        return -P["k_d"] * self.th_h - P["c_d"] * self.w_h + n

    def motor_nm(self):
        if self.source == "command":
            raw = self.cpu.read(COMMAND_WORD, 2)
            return (raw - 0x10000 if raw & 0x8000 else raw) / FW_PER_NM
        if self.motor is None:
            return 0.0
        return self.nm_per_amp * self.motor._get()[1]

    # ---- integration (implicit Coulomb friction, as mz_plant / plant.py)
    def advance(self, now):
        t_now = now / self.clock_hz
        if t_now - self.t > 0.5: self.t = t_now - 0.5
        if self.t + DT_S > t_now: return
        self.u = self.motor_nm()               # sample and hold per advance
        v = self.v_mps(now)
        while self.t + DT_S <= t_now:
            self._step(DT_S, v)
            self.t += DT_S
            if self.t >= self._next_trace:
                self._next_trace = self.t + 0.004
                self.trace.append((self.t, v * 3.6, math.degrees(self.th_h), math.degrees(self.th_p),
                                   math.degrees(self.w_p), self.T_tb, self.T_drv, self.u))
        self.push_motor(now)

    def _step(self, dt, v):
        self.T_tb = P["k_tb"] * (self.th_h - self.th_p) + P["c_tb"] * (self.w_h - self.w_p)
        self.T_drv = self.driver_torque(self.t)
        a_h = (self.T_drv - self.T_tb) / P["J_h"]
        k = P["k0"] + P["k2"] * v * v
        F = P["Fc"] + P["Fs"] * math.exp(-v / 2.0)
        J, ws = P["J_p"], P["ws"]
        rhs = self.w_p + dt / J * (self.T_tb + self.u - k * self.th_p - P["c_p"] * self.w_p)
        x = self.w_p / ws; tn = math.tanh(x); sl = (1 - tn * tn) / ws
        self.w_p = (rhs - dt / J * F * (tn - sl * self.w_p)) / (1 + dt / J * F * sl)
        self.w_h += dt * a_h
        self.th_h += dt * self.w_h
        self.th_p += dt * self.w_p

    def push_motor(self, now):
        if self.motor is not None:
            # electrical angle = 180 + ke x column angle, as ad1 below (mazda_power.MotorDrive.update convention)
            self.motor.set_push(now, math.degrees(self.th_p), math.degrees(self.w_p), self.ke_motor, 180.0)

    # ---- sensor views (sensors.MazdaSensors interface)
    def ad0(self, channel, now):
        if channel not in (3, 5):
            return None
        self.advance(now)
        delta = 16 * round(self.T_tb * FW_PER_NM / FW_PER_CAN * TORQUE_ADC_PER_CAN / 16)
        return max(0, min(0xFFF0, 0x8000 + (delta if channel == 5 else -delta)))

    def ad1(self, channel, now):
        if channel not in (4, 5):
            return None
        self.advance(now)
        theta = math.radians(180 + self.ke * math.degrees(self.th_p))
        signal = math.sin(theta) if channel == 4 else math.cos(theta)
        excitation = 1 if self.machine.mtu.tioc0a() else -1
        return round(0x8000 + excitation * RESOLVER_AMPLITUDE * signal)

    def sas_deg(self):
        return self.angle0 + math.degrees(self.th_h)

    def info(self):
        return {"plant": "mazda_plant.ColumnPlant", "driver": self.driver, "release": self.release, "input": self.source,
                "params": dict(P),
                "nm_per_amp": self.nm_per_amp, "electrical_deg_per_steering_deg": self.ke, "angle0": self.angle0}


def steer_082(data, angle_deg):
    """Logged 0x082 STEER frame with a new STEER_ANGLE (opendbc 23|16, 0.05 deg, -1600). Checksum byte 4 =
    ~(((W >> 8) & 0x7F) + (W & 0xFF) + CTR) with W = b2 << 7 | b3 >> 1, CTR = b5 >> 4: holds for all 4000 frames of
    a CX-5 drive (mz_drive.py's form, with b5 & 0xF, matches 6 %)."""
    raw = max(0, min(0xFFFF, int(round((angle_deg + 1600.0) / 0.05))))
    d = bytearray(data)
    d[2], d[3] = raw >> 8, (raw & 0xFE) | (d[3] & 1)
    W = (d[2] << 7) | (d[3] >> 1)
    d[4] = ~(((W >> 8) & 0x7F) + (W & 0xFF) + (d[5] >> 4)) & 0xFF
    return bytes(d)


def lkas_243(data, request):
    """0x243 CAM_LKAS with LKAS_REQUEST replaced (raw 12 bit, 0x800 = no torque). The firmware's checksum (byte 7) is
    the complement of a byte sum that holds the request's high nibble and low byte as plain terms (note 10 §3.3,
    mazda/README.md), so it moves by the opposite of their change."""
    d = bytearray(data)
    old = (d[0] & 0xF) + d[1]
    raw = max(0, min(0xFFF, int(request) + 0x800))
    d[0] = (d[0] & 0xF0) | (raw >> 8); d[1] = raw & 0xFF
    d[7] = (d[7] - ((d[0] & 0xF) + d[1] - old)) & 0xFF
    return bytes(d)
