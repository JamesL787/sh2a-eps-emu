"""Mazda CX-5 EPS power-stage model: bridge supply (PIG) and its two comparator inputs.

The firmware walks a power-up sequence (0x34B80) and faults when the bridge voltage does not follow its
switch commands. Read from the firmware:

  PA3   pre-charge switch (0x3084C); the firmware then needs PIG > 4 V (0x129C4) and > 7 V (0x12A98)
  PD7, PG12   relay drive (0x30734 / 0x307F6)
  companion TX byte 2 bit 3   relay enable request to the companion IC (0x5CAFA)
  AD1DR16   PIG, x 0x1E00 >> 16 = 1/256 V, 30 V full scale (0x30528)
  PE0, PE4  must both be high while PIG is 8..17.5 V (0x141D2, 0x1487A, 0x3059A)

Relay test (0x351B8): with only the port pins on, then with only the companion request on, PIG has to stay
below 5.5 V for 12 passes each (0x1292A). So the relay closes only with all three on.

PLACEHOLDERS (not measured): the time constants, the pre-charge level (a RAM snapshot logged 11.9 V at a
13.86 V battery), and PE0 / PE4 as "PIG above 7 V" comparators.
"""
import math
import periph

PORT_A, PORT_D, PORT_G = 0xFF464000, 0xFF464006, 0xFF46400C
PRECHARGE_LEVEL = 11.9 / 13.86
TAU_RELAY, TAU_PRECHARGE, TAU_DISCHARGE = periph.SUPPLY_TAU       # s, the generic supply model's placeholders
COMPARATOR_V = 7.0


class PowerStage:
    def __init__(self, machine, battery_v=None):
        self.m = machine
        self.battery_v = periph.ADC_LIVE[("AD1", 16)] * 30.0 / 65536.0 if battery_v is None else battery_v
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
                target, tau = self.battery_v, TAU_RELAY
            elif self._latch(PORT_A) & 0x08:
                target, tau = self.battery_v * PRECHARGE_LEVEL, TAU_PRECHARGE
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


class MotorDrive:
    """Runs the emulator's PMSM model (periph_core.c motor_*) on this image.

    The image drives MTU3/4 exactly like the Honda targets (carrier 0x7D0, dead time 0x1E, 50 % = 0x3F7,
    phase shunts on AD0DR0..2), so the model applies with three changes: the bridge conducts on this
    image's status word, the rotor angle comes from the replayed steering angle through the same
    resolver relation as sensors.MazdaSensors, and the shunt zero points follow the data-flash offsets.

    PLACEHOLDERS: R, L and flux are the Clarity values in periph.py. The firmware's current loop closes on
    them and its open-phase monitors stay quiet through a parking-speed turn, but the loop is noisier than
    a real one (Id about 3.5 A rms at 6 A), so voltage headroom and ripple are not this motor's.
    """
    def __init__(self, machine, cpu, sensors=None):
        self.m, self.cpu, self.sens = machine, cpu, sensors
        self.cal = None
        lib = periph._L
        lib.pm_motor_enaddr(machine._p, STATUS_WORD)
        lib.pm_motor_params(machine._p, 1, periph.MOTOR_R, periph.MOTOR_L, periph.MOTOR_LAMBDA,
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
        s = self.sens
        if s is None or s.angle is None:
            self.m.motor.set_push(now, 0.0, 0.0, 0.0, 0.0)
            return
        t = s.log_time(now)
        th = s.angle.at(t)
        rate = (s.angle.at(t + 0.004) - th) / 0.004 / s.tmap.K
        # resolver electrical angle = 180 - ke * (angle - angle_start), see sensors.MazdaSensors.ad1
        self.m.motor.set_push(now, th, rate, DIRECTION * s.ke, 180.0 - DIRECTION * s.ke * s.angle_start)
