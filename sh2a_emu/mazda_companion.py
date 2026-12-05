"""Mazda CX-5 EPS companion IC model for the SBI0 link (question/answer watchdog).

Protocol as read from the firmware (RX handler 0x5C6F8, checks 0x5C72C / 0x5C776 / 0x5C7B4, TX builder 0x5CAFA).
One 13-byte exchange per 4 ms main-loop pass, one byte in the low half of each word.

  companion -> MCU   [0] flags  [2] status (0 = no fault)  [3..6] expected answer  [7] question << 4 | sync
                     [10] [11] the companion's own 8-bit ADC readings  [12] checksum, byte sum of the frame = 0xFF
  MCU -> companion   [2] bit 3 relay enable request, bit 4 gate driver enable request
                     [3] question echo << 4 | program-flow nibble  [4..7] answer  [12] ~sum

Flags byte [0] (0x5CCEA): bit 7 gate driver ready, bit 6 relay enable feedback. A RAM snapshot with the relay
request set and the gate request clear shows 0x7F, so both are modeled as an echo of the request.

The MCU needs sync nibble 0xF once, then a question index that advances by one modulo 15 every frame, and
the expected answer for that question. The answer is a signature of 42 CPU instruction tests plus a ROM
offset, so it depends only on the image. This model does not compute it: `learn_answers` boots a scratch
instance, asks each question once and records what the firmware replies.
"""
import periph

REQUEST_PORT, REQUEST_BIT = 0xFF46400C, 1     # PG01, output
TX_FRAME = 0xFFF84C79          # 13 bytes, built by 0x5CAFA
QUESTIONS = 15
SYNC = 0xF
SYNC_FRAMES = 4
BASE = (0x7F, 0x55, 0x00, 0, 0, 0, 0, 0, 0x76, 0x00, 0x7F, 0x80, 0)   # idle values seen in a RAM snapshot


class Companion:
    def __init__(self, machine, cpu, answers=None, adc=None, power=None, motor=None):
        self.m, self.cpu = machine, cpu
        self.answers = dict(answers or {})
        self.learned = {}
        self.adc = adc                      # optional callable(now) -> (byte10, byte11)
        self.power = power                  # optional mazda_power.PowerStage
        self.motor = motor                  # optional mazda_power.MotorDrive
        self.request = 0                    # last TX byte 2
        self.q = QUESTIONS - 1
        self.frames = 0
        ms = machine.sbi[0].master
        if ms is None:
            raise ValueError("the companion model needs the SBI0 master stand-in")
        ms["on_frame"] = self.on_frame
        # The MCU arms SBI0, loads its first word and then pulls its request line low (0x5CDA0..0x5CE1A).
        # Only then does the companion clock a frame, and it keeps ready low until the line is released.
        if machine._p is not None:
            periph._L.pm_master_wait(machine._p, 0, 1, REQUEST_PORT, REQUEST_BIT)
        self._fill(ms)
        machine._push_master()

    def _fill(self, ms):
        f = list(BASE)
        self.q = (self.q + 1) % QUESTIONS     # the sequence check (0x5C72C) runs before sync as well
        f[0] = 0x3F | (0x40 if self.request & 0x08 else 0) | (0x80 if self.request & 0x10 else 0)
        f[3:7] = self.answers.get(self.q, b"\0\0\0\0")
        f[7] = self.q << 4 | (0 if self.synced else SYNC)
        if self.adc:
            f[10], f[11] = self.adc(self.m.now())
        f[12] = (~sum(f[:12])) & 0xFF
        ms["data"][:] = f

    @property
    def synced(self):
        # the firmware sets its sync bit on the first 0xF it checks (0x5C776)
        return self.frames >= SYNC_FRAMES

    def on_frame(self, ms):
        # Called with the master state already pulled. The question only advances when the MCU clocked a
        # whole frame in; otherwise the same frame is offered again.
        if ms.get("frame_rx", 0) < len(BASE):
            return
        self.frames += 1
        if self.motor is not None:
            self.motor.update(self.m.now())
        tx = bytes(self.cpu.read(TX_FRAME + i, 1) for i in range(13))
        if (sum(tx) & 0xFF) == 0xFF:
            self.request = tx[2]
            if self.power is not None:
                self.power.partner_relay = bool(tx[2] & 0x08)
            echo = tx[3] >> 4
            if self.synced and echo < QUESTIONS:
                self.learned[echo] = tx[4:8]
        self._fill(ms)


def learn_answers(make_boot, seconds=1.0, chunk=0.02):
    """make_boot() -> Boot. Returns {question: 4 answer bytes}. Stops as soon as all are known (about 0.3 s of
    emulated time). Faults latched in the scratch instance are discarded."""
    b = make_boot()
    comp = Companion(b.m, b.cpu)
    t = 0.0
    while len(comp.learned) < QUESTIONS and t < seconds:
        t += chunk
        b.run(max_steps=10**12, max_sys=int(t * periph.F_SYS))
    if len(comp.learned) != QUESTIONS:
        raise RuntimeError(f"learned {len(comp.learned)} of {QUESTIONS} answers")
    return comp.learned


def install(b, make_scratch, sensors=None, adc=None, power=True, motor=True, battery=None):
    """Attach the companion, power-stage and motor models to a mazda-cx5 Boot (C backend).
    make_scratch() -> a fresh Boot of the same image, used once to learn the answers.
    sensors: sensors.MazdaSensors or None; adc: callable(now) -> the companion's two ADC bytes;
    battery: supply volts or callable(now) -> volts for the power stage (None: the live AD1DR16 constant)."""
    import mazda_power
    b.power = mazda_power.PowerStage(b.m, battery) if power else None
    b.motor_drive = mazda_power.MotorDrive(b.m, b.cpu, sensors, b.power) if power and motor else None
    b.companion = Companion(b.m, b.cpu, learn_answers(make_scratch), adc=adc, power=b.power, motor=b.motor_drive)
    return b.companion
