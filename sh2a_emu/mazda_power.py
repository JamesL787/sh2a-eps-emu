"""Mazda CX-5 EPS power-stage model: bridge supply (PIG) and its two comparator inputs.

The firmware walks a power-up sequence (0x34B80) and faults when the bridge voltage does not follow its
switch commands. Read from the firmware:

  PA3   pre-charge switch (0x3084C); the firmware then needs PIG > 4 V (0x129C4) and > 7 V (0x12A98)
  PD7, PG12   relay drive (0x30734 / 0x307F6)
  companion TX byte 2 bit 3   relay enable request to the companion IC (0x5CAFA)
  AD1DR16   PIG, x 0x1E00 >> 16 = 1/256 V, 30 V full scale (0x30528)
  PE0, PE4  see below

Relay test (0x351B8): with only the port pins on, then with only the companion request on, PIG has to stay
below 5.5 V for 12 passes each (0x1292A). So the relay closes only with all three on.

Pre-charge, from the bench RAM snapshot. 0x3084C switches PA3 on at its second pass and copies PIG to
0xFFF8A5BA at its 50th, so 48 passes (192 ms) after switch-on: 11.89 V. With pre-charge still on and the relay
open, PIG had settled at 13.86 V. So pre-charge charges the bridge to the full supply with a time constant of
0.192 s / ln(13.86 / (13.86 - 11.89)) = 98 ms. The pre-test samples (0xFFF8A5B6/B8, everything off) read 0.03 V.

PE0, PE4: the firmware requires both high while PIG is 8..17.5 V (0x141D2 with the PWM pins on, 0x1487A while
the under-voltage flag is latched) and faults when PE4 is low with PE0 high (0x148E6). Below 8 V it only waits
for them (0x30528 clears the under-voltage flag after 2001 passes with both high). Any switching point at or
below 8 V therefore behaves identically; the model uses the 7 V level the firmware itself checks (0x12A98).

Battery: the replay passes the panda's measured supply voltage from the log (rlog_extract.py `vbat`). Without
it the live AD1DR16 constant is used.

Not measured: the relay and discharge time constants. Closing the relay moves PIG only from the pre-charged
level to the supply, and the bridge discharges only with every switch open, which in a replay happens
before pre-charge (PIG is already 0) or at shut-down.
"""
import math
import periph

PORT_A, PORT_D, PORT_G = 0xFF464000, 0xFF464006, 0xFF46400C
PRECHARGE_LEVEL = 1.0                 # of the supply: the snapshot's settled pre-charge PIG
TAU_PRECHARGE = 0.192 / math.log(13.86 / (13.86 - 11.89))         # s, 98 ms
TAU_RELAY, TAU_DISCHARGE = periph.SUPPLY_TAU[0], periph.SUPPLY_TAU[2]   # s, not measured (see above)
COMPARATOR_V = 7.0


class PowerStage:
    def __init__(self, machine, battery_v=None):
        """battery_v: volts, or callable(now) -> volts (the logged supply), or None for the live AD1DR16 constant"""
        self.m = machine
        constant = periph.ADC_LIVE[("AD1", 16)] * 30.0 / 65536.0 if battery_v is None else battery_v
        self.battery = constant if callable(constant) else (lambda now, v=constant: v)
        self.partner_relay = False          # set by the companion model from the MCU's TX frame
        self.v = 0.0
        self.t = 0
        self.level = None
        adc = machine.adcs[1]
        self._chained = adc.value_fn
        adc.value_fn = self.ad1
        self._set_comparators(0)

    def _latch(self, addr):
        return periph._L.pm_port_latch(self.m._p, addr, 0)

    def _set_comparators(self, level):
        # constant pins are served by periph_core.c, so only a crossing costs a call
        if level != self.level:
            self.level = level
            for bit in (0, 4):
                self.m.ports.dynamic[("E", bit)] = periph.const_pin(level)

    def relay_closed(self):
        return bool(self.partner_relay and self._latch(PORT_D) & 0x80 and self._latch(PORT_G) & 0x1000)

    def volts(self, now=None):
        now = self.m.now() if now is None else now
        if now > self.t:
            if self.relay_closed():
                target, tau = self.battery(now), TAU_RELAY
            elif self._latch(PORT_A) & 0x08:
                target, tau = self.battery(now) * PRECHARGE_LEVEL, TAU_PRECHARGE
            else:
                target, tau = 0.0, TAU_DISCHARGE
            if abs(self.v - target) < 1e-4:
                self.v = target
            else:
                self.v = target + (self.v - target) * math.exp(-((now - self.t) / periph.F_SYS) / tau)
            self.t = now
            self._set_comparators(1 if self.v > COMPARATOR_V else 0)
        return self.v

    def ad1(self, channel, now):
        # AD1 scans every 50 us, which also keeps the comparator pins current
        if channel == 16:
            return max(0, min(0xFFF0, int(round(self.volts(now) * 65536.0 / 30.0))))
        return self._chained(channel, now) if self._chained else None


STATUS_WORD = 0xFFF8A85C            # power status word 0: 0x0002 relay confirmed, 0x0080 PWM pins enabled
BRIDGE_MASK = 0x0082
CURRENT_CAL = 0xFFF8A7C8            # three static phase offsets from the data flash (0x301B4)
ADC_PER_COUNT = 65536.0 / 0x53B1    # raw ADC per firmware current count; mid-scale converts to 0 (0x2FE88)
COUNTS_PER_AMP = 256.0              # the conversion's +-10712 counts are +-41.8 A; clamp 0x3534 = 53.2 A
THETA_OFFSET = -152.4               # deg, FIT (coherence 0.99): the firmware's q current on the model's q axis.
                                    # The Honda images of this platform measure -151.3..-152.
DIRECTION = 1.0                     # FIT: rotor electrical direction relative to the resolver model
MOTOR_R = -(-144) / (8 * 237)          # ohm, 0.0760: observer 0x46348 (see MotorDrive)
MOTOR_L = 141e-6                       # H: observer 0x46348 and the current-PI zero agree (see MotorDrive)
MOTOR_LAMBDA = 0.0065                  # Wb peak per phase: FIT of 0x240 byte 1 (see MotorDrive)


class MotorDrive:
    """Runs the emulator's PMSM model (periph_core.c motor_*) on this image.

    The image drives MTU3/4 exactly like the Honda targets (carrier 0x7D0, dead time 0x1E, 50 % = 0x3F7,
    phase shunts on AD0DR0..2), so the model applies with three changes: the bridge conducts on this
    image's status word, the rotor angle comes from the replayed steering angle through the same
    resolver relation as sensors.MazdaSensors, and the shunt zero points follow the data-flash offsets.

    Motor constants. R and L come from the image's sensorless back-EMF observer (0x451FC -> 0x46348, ROM 0x55B36..
    0x55B44), run every second current interrupt (200 us). Per alpha/beta axis, with i and v in 1/256 A and V:
        z' = z + G*B/65536 z + [G*C/65536 v + (G*A/2**19 - G*B/2**14 * G/1024) i],   e = z - G/256 i
    with G = 165, A = -144, B = -237, C = 237. That is e = F(v - R i) - L s F(i) with a first-order filter F:
    pole a = G*C/65536 = 0.597 per step, L/tau = G/256 = 0.645 ohm, R = -A/(8 C) = 0.0760 ohm, and with
    tau = -T/ln(1 - a) = 220 us, L = 142 uH. The current PI agrees: its zero Ki/(Kp T) with Kp/Ki = 5146/1112
    (snapshot) and the integrator updated every 400 us is 540 /s = R/L for L = 141 uH.
    Flux FIT: 0x240 byte 1 is the firmware's supply-current estimate (0x30E04: sum of duty x phase current, 1/8 A),
    so it carries the back-EMF power. With the logged supply voltage both drives with steering load have zero
    mean error and least rms at 6.5 mWb (sweep 5.0..8.5). From 8 mWb the bridge saturates on fast steering, which
    the logged estimate does not show.
    """
    def __init__(self, machine, cpu, sensors=None, power=None):
        self.m, self.cpu, self.sens, self.power = machine, cpu, sensors, power
        self.cal = None
        self.vbus = None
        lib = periph._L
        lib.pm_motor_enaddr(machine._p, STATUS_WORD)
        lib.pm_motor_params(machine._p, 1, MOTOR_R, MOTOR_L, MOTOR_LAMBDA,
                            ADC_PER_COUNT * COUNTS_PER_AMP,
                            THETA_OFFSET, periph.MOTOR_DT_MAX, BRIDGE_MASK)
        self.update(0)

    def _s16(self, addr):
        v = self.cpu.read(addr, 2)
        return v - 0x10000 if v & 0x8000 else v

    def update(self, now):
        """Call once per main-loop pass (the companion model does)."""
        if self.cpu.read(STATUS_WORD, 2) & BRIDGE_MASK != BRIDGE_MASK:
            cal = tuple(self._s16(CURRENT_CAL + 2 * k) for k in range(3))
            if cal != self.cal and all(abs(c) < 2000 for c in cal):
                self.cal = cal
                # corrected[0] = conv[1] - cal[0], corrected[1] = conv[0] - cal[1], corrected[2] = conv[2] - cal[2]
                for ch, c in ((1, cal[0]), (0, cal[1]), (2, cal[2])):
                    periph._L.pm_adc_live(self.m._p, 0, ch, int(round(0x8000 - c * ADC_PER_COUNT)) & 0xFFF0)
        if self.power is not None:
            # The C motor model drives the bridge from the AD1DR16 live word; keep it on the PIG the firmware measures.
            raw = max(0, min(0xFFF0, int(round(self.power.volts(now) * 65536.0 / 30.0)))) & 0xFFF0
            if raw != self.vbus:
                self.vbus = raw
                periph._L.pm_adc_live(self.m._p, 1, 16, raw)
        s = self.sens
        if hasattr(s, "push_motor"):        # mazda_plant.ColumnPlant: the rotor follows the simulated column
            s.push_motor(now)
            return
        if s is None or s.angle is None:
            self.m.motor.set_push(now, 0.0, 0.0, 0.0, 0.0)
            return
        t = s.log_time(now)
        th = s.angle.at(t)
        rate = (s.angle.at(t + 0.004) - th) / 0.004 / s.tmap.K
        # resolver electrical angle = 180 - ke * (angle - angle_start), see sensors.MazdaSensors.ad1
        self.m.motor.set_push(now, th, rate, DIRECTION * s.ke, 180.0 - DIRECTION * s.ke * s.angle_start)
