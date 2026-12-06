"""Smoke test: needs NO firmware. Builds the C core, runs hand-written SH-2A code, loads the register DB and checks
the per-car layout helpers fail cleanly without user files.   python3 tests/test_smoke.py"""
import os, struct, sys
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sh2a_emu"))
import boot, sh2a, periph, paths, family, replay, sensors


def test_core_runs_handwritten_code():
    code = bytes.fromhex("E005" "7003" "0009") + b"\0" * 58          # mov #5,r0 ; add #3,r0 ; nop (big-endian halfwords)
    c = sh2a.CPU(flat=False, exceptions=False)
    c.add_region(0, code, readonly=True)
    c.add_region(0xFFF80000, b"", size=0x1000)
    c.s.pc = 0; c.s.r[15] = 0xFFF80800
    c.step(); c.step()
    assert c.s.r[0] == 8, c.s.r[0]
    assert c.s.pc == 4 and c.s.steps == 2


def test_ram_roundtrip():
    c = sh2a.CPU(flat=False, exceptions=False)
    c.add_region(0xFFF80000, b"", size=0x1000)
    c.write(0xFFF80010, 4, 0xDEADBEEF)
    assert c.read(0xFFF80010, 4) == 0xDEADBEEF and c.read(0xFFF80010, 1) == 0xDE      # big-endian


def test_mazda_cx5_boot_with_sram():
    # Synthetic reset vectors and a program that loads the first word of SRAM into R0.
    rom = bytearray(b"\xff" * 0x60000)
    struct.pack_into(">II", rom, 0, 8, 0xFFF8C000)
    rom[8:20] = bytes.fromhex("D101 6012 0009 0009 FFF80000")
    sram = bytearray(bytes.fromhex("12345678") + bytes(0xC000 - 4))
    frame = list(range(0x1100, 0x110D))
    generic_frame = list(range(0x1400, 0x141C))
    struct.pack_into(">13H", sram, 0xA826, *frame)
    struct.pack_into(">28H", sram, 0x8880, *generic_frame)
    with TemporaryDirectory() as directory:
        flash_path = Path(directory) / "flash.bin"
        sram_path = Path(directory) / "sram.bin"
        flash_path.write_bytes(rom)
        for dump in (sram, sram + b"\x5a" * 0x4000):
            sram_path.write_bytes(dump)
            b = boot.Boot(flash_path, target="mazda-cx5", sram_path=sram_path)
            assert len(b.img) == 0x60000
            assert b.cpu.s.pc == 8 and b.cpu.s.r[15] == 0xFFF8C000
            assert b.cpu.read(0xFFF8C000, 1) == 0
            assert b.run(max_steps=2) == "step budget reached"
            assert b.cpu.s.r[0] == 0x12345678
            assert b.m.sbi[0].master["data"] == frame
            assert ("G", 2) in b.m.ports.dynamic and ("G", 1) not in b.m.ports.dynamic

        cold = boot.Boot(flash_path, target="mazda-cx5")
        assert cold.cpu.read(0xFFF80000, 4) == 0
        assert cold.m.sbi[0].master["data"] == [0] * 13
        unclocked = boot.Boot(flash_path, target="mazda-cx5", spi_master=False, sram_path=sram_path)
        assert unclocked.m.sbi[0].master is None
        assert unclocked.cpu.read(0xFFF8A826, 2) == frame[0]
        generic = boot.Boot(flash_path, sram_path=sram_path)
        assert len(generic.img) == 0x80000 and generic.cpu.read(0x60000, 1) == 0xFF
        assert generic.cpu.read(0xFFF8C000, 1) == 0x5A
        assert generic.m.sbi[0].master is None
        with patch.dict(os.environ, {"SH2A_SRAM_DUMP": str(sram_path)}):
            generic = boot.Boot(flash_path, spi_master=True)
        assert generic.m.sbi[0].master["data"] == generic_frame
        assert ("G", 1) in generic.m.ports.dynamic and ("G", 2) not in generic.m.ports.dynamic


def test_sbi0_frame_clocking_and_pg02():
    frame = list(range(0x1200, 0x120D))
    for c_periph in (False, True):
        with patch.object(periph, "C_PERIPH", c_periph), patch.object(periph, "FAST_READS", False):
            cpu = sh2a.CPU()
            machine = periph.Machine(cpu, spi_master=True, sbi0_frame=frame, sbi0_ready_bit=2)
        pgr, control, status, data = 0xFF46400C, 0xFF620000, 0xFF620003, 0xFF620004
        assert cpu.write(control, 1, 0x40) == 0  # enable SBI0 as a slave
        machine.sync()
        assert cpu.read(pgr, 2) & 4
        assert not cpu.read(status, 1) & 0x80

        master = machine.sbi[0].master
        for i, expected in enumerate(frame):
            ticks = master["lead"] + i * master["word"]
            cpu.s.cycles = machine.clock.sys_to_cycles(ticks)
            machine.sync()
            assert cpu.read(status, 1) & 0x80
            assert cpu.read(data, 2) == expected
            assert bool(cpu.read(pgr, 2) & 4) == (i < len(frame) - 1)

        cpu.s.cycles = machine.clock.sys_to_cycles(master["period"])
        machine.sync()
        assert cpu.read(pgr, 2) & 4
        assert not cpu.read(status, 1) & 0x80


def test_mazda_cx5_rejects_invalid_inputs():
    with TemporaryDirectory() as directory:
        flash_path = Path(directory) / "flash.bin"
        sram_path = Path(directory) / "sram.bin"
        sram_path.write_bytes(bytes(0xBFFF))
        for image, expected in (
            (bytes(16), "flash dump must be 384 KiB"),
            (bytes(0x60000), "invalid Mazda CX-5 reset vectors"),
            (struct.pack(">II", 8, 0xFFF8C000) + bytes(0x60000 - 8), "SRAM dump must be 48 or 64 KiB"),
        ):
            flash_path.write_bytes(image)
            try:
                boot.Boot(flash_path, target="mazda-cx5", sram_path=sram_path)
            except ValueError as error:
                assert expected in str(error)
            else:
                raise AssertionError("invalid dump was accepted")


def test_can_control_and_status_byte_access():
    for c_periph in (False, True):
        with patch.object(periph, "C_PERIPH", c_periph):
            cpu = sh2a.CPU()
            machine = periph.Machine(cpu)
        ctlr, status = 0xFF600540, 0xFF600542
        assert cpu.read(ctlr, 1) == 0x05 and cpu.read(ctlr + 1, 1) == 0
        assert cpu.write(ctlr, 2, 0x010D) == 0
        assert cpu.write(ctlr, 1, 0x05) == 0
        assert cpu.read(ctlr, 2) == 0x050D and cpu.read(status, 1) == 0x05
        assert cpu.write(ctlr + 1, 1, 0x03) == 0
        assert cpu.read(ctlr, 2) == 0x0503
        assert cpu.read(status + 1, 1) == 0
        assert machine.stop_reason is None


def test_normal_can_mailbox_reception_in_fifo_mode():
    for c_periph in (False, True):
        with patch.object(periph, "C_PERIPH", c_periph):
            cpu = sh2a.CPU()
            machine = periph.Machine(cpu)
        base = 0xFF600000
        ident = 0x123
        reserved = 0x456
        for offset, width, value in (
            (0x540, 2, 0x0105),                     # reset, mixed ID format, FIFO mode
            (0, 2, ident << 2),                     # standard ID in the high halfword only
            (0x438, 4, 1), (0x500, 1, 0x40),       # exact match and receive enabled in MB0
            (16 * 60, 2, reserved << 2), (0x53C, 1, 0x40),
            (0x540, 2, 0x0805),                     # operation mode, receive FIFO disabled
        ):
            assert cpu.write(base + offset, width, value) == 0
        can = machine.can[0]
        can.inject_rx([
            (1, ident, True, False, b"wrong", None),
            (2, reserved, False, False, b"unused", None),
            (3, ident, False, False, b"data", None),
        ])
        cpu.s.cycles = 1
        machine.sync()
        assert can.rx_stored == {(ident, False): 1}
        assert can.rx_unmatched == {(ident, True): 1, (reserved, False): 1}
        assert cpu.read(base + 6, 2) == int.from_bytes(b"da", "big")


def test_sci_captured_reply_and_receive_flag():
    cpu = sh2a.CPU()
    machine = periph.CMachine(cpu)
    machine.set_sci_reply(1, b"\x57\x81")
    base = 0xFFFF6100
    assert cpu.write(base, 1, 0x80) == 0          # synchronous mode
    assert cpu.write(base + 1, 1, 4) == 0        # bit rate divisor used by Mazda
    assert cpu.write(base + 2, 1, 0x30) == 0      # transmit and receive enabled
    for expected in (0x57, 0x81, 0x57):
        assert cpu.write(base + 3, 1, 0x12) == 0
        assert not cpu.read(base + 4, 1) & 0x40
        cpu.s.cycles += 1000
        assert cpu.read(base + 4, 1) & 0x40
        assert cpu.read(base + 5, 1) == expected
        assert not cpu.read(base + 4, 1) & 0x40


def test_mazda_replay_uses_bus_frames_and_echoes_in_batch_order():
    first, next_event = 10**9, 10**9 + 20_000_000
    data = {
        "can0": [(first, 0, 1, 0x240, b"eps"), (next_event, 0, 1, 0x202, b"bus")],
        "echo128": [(next_event, 0, 1, 0x243, b"echo")],
        "bus": [(first, 0, 1, 0, 0x240), (next_event, 0, 2, 128, 0x243), (next_event, 1, 2, 0, 0x202)],
        "sendcan0": [(next_event, 0x243, b"planned")],
    }
    frames = replay.build_mazda_frames(data, replay.TimeMap(0, 1), 1)
    assert [(frame[1], frame[4], frame[5]) for frame in frames] == [
        (0x243, b"echo", "echo128"), (0x202, b"bus", "can0"),
    ]
    assert abs(frames[1][0] - frames[0][0] - round(0.005 * replay.F)) <= 1


def test_mazda_sensor_signals_and_sbi0_checksum():
    data = {"can0": [
        (0, 0, 1, 0x086, struct.pack(">H6x", 16000)),
        (0, 0, 1, 0x240, struct.pack(">B7x", 127)),
        (500_000_000, 0, 1, 0x086, b"\xff" * 8),
        (500_000_000, 0, 1, 0x240, b"\xff" * 8),
        (1_000_000_000, 0, 1, 0x086, struct.pack(">H6x", 16010)),
        (1_000_000_000, 0, 1, 0x240, struct.pack(">B7x", 135)),
    ]}
    angle, torque = replay.mazda_sensor_series(data)
    assert angle.at(0.5) == 0.5 and torque.at(0.5) == 4.5     # 0x240 byte 0 floors: midpoint of the count
    assert replay.mazda_sensor_series({"can0": [(0, 0, 1, 0x202, bytes(8))]}) == (None, None)

    frame = list(range(0x1200, 0x120D))
    machine = periph.CMachine(sh2a.CPU(), spi_master=True, sbi0_frame=frame)
    with patch.object(machine, "now", return_value=0):
        model = sensors.MazdaSensors(machine, replay.TimeMap(0, 1), replay.F, angle, torque, ke=90)
        replay.setup_mazda_sbi0(machine, model, echo_torque=True, fix_checksum=True)
    machine._pull_master()
    master = machine.sbi[0].master
    corrected = master["data"]
    assert corrected[:10] == frame[:10]
    assert corrected[10:12] == [0x127F, 0x1280]                   # logged count 0 means +0.5 count (0x240 floors)
    assert corrected[-1] & 0xFF00 == frame[-1] & 0xFF00
    assert sum(corrected) & 0xFF == 0xFF

    now = 2 * replay.F
    with patch.object(machine, "now", return_value=now):
        master["on_frame"](master)
    assert corrected[10] < 0x1280 < corrected[11]
    assert sum(corrected) & 0xFF == 0xFF
    with patch.object(machine.mtu, "tioc0a", return_value=1):
        sample = machine.adcs[1].value_fn(4, now)
        assert sample < 0x8000                                     # +1 deg at ke = 90: electrical 270 deg
        assert machine.adcs[1].value_fn(5, now) == 0x8000
    with patch.object(machine.mtu, "tioc0a", return_value=0):
        assert machine.adcs[1].value_fn(4, now) == 0x10000 - sample


def test_mtu2_synchronous_clear_and_adc_trigger():
    for c_periph in (False, True):
        # This test advances the clock directly, outside the run loop that clears cached reads.
        with patch.object(periph, "C_PERIPH", c_periph), patch.object(periph, "FAST_READS", False):
            cpu = sh2a.CPU()
            machine = periph.Machine(cpu)
        for addr, size, value in (
            (0xFFFF8300, 1, 0xC0), (0xFFFF830E, 2, 31),  # MT0 clears on GRD
            (0xFFFF8400, 1, 0x60), (0xFFFF8408, 2, 3),   # MT2 clears with MT0, compare A at 3
            (0xFFFF8404, 1, 0x80),                       # MT2 compare triggers ADC
            (0xFFFE7890, 1, 3), (0xFFFE7800, 1, 2),      # AD0 selects TRGA2N
            (0xFFFF8281, 1, 0x05), (0xFFFF8282, 1, 0xA0), # synchronize and start MT0/MT2
        ):
            assert cpu.write(addr, size, value) == 0
        cpu.s.cycles = 3
        machine.sync()
        assert cpu.read(0xFFFF8406, 2) == 3
        assert not cpu.read(0xFFFE7802, 1) & 0x80
        cpu.s.cycles = 4
        machine.sync()
        assert cpu.read(0xFFFE7802, 1) & 0x80
        cpu.s.cycles = 33
        machine.sync()
        assert cpu.read(0xFFFF8406, 2) == 1


def test_mtu_synchronous_clear_outside_carrier_group():
    for c_periph in (False, True):
        with patch.object(periph, "C_PERIPH", c_periph), patch.object(periph, "FAST_READS", False):
            cpu = sh2a.CPU()
            machine = periph.Machine(cpu)
        for addr, size, value in (
            (0xFFFF8380, 1, 0x20), (0xFFFF8388, 2, 9),   # MT1 clears on GRA = 9 (period 10)
            (0xFFFF8400, 1, 0x60),                       # MT2 CCLR=3: cleared with the sync group
            (0xFFFF8281, 1, 0x06), (0xFFFF8280, 1, 0x06), # synchronize and start MT1/MT2
        ):
            assert cpu.write(addr, size, value) == 0
        cpu.s.cycles = 12
        machine.sync()
        assert cpu.read(0xFFFF8386, 2) == 2 and cpu.read(0xFFFF8406, 2) == 2, c_periph
        assert cpu.write(0xFFFF8280, 1, 0) == 0                     # stop both (the CCP kernel does this)
        cpu.s.cycles = 20
        machine.sync()
        assert cpu.read(0xFFFF8406, 2) == 2, c_periph


def test_mtu_carrier_synced_channel_stops_with_mt0():
    """MT2 follows the MT0 carrier (CCLR=3, SYNC0+SYNC2, MT0 CCLR=6) in PWM mode 1, which the emulator models only
    through the carrier law; one TSTR write stops both (as the CCP kernel's timer init does). The stopped MT2 keeps
    the carrier-law count of the stop instant, in both backends, with no strict error."""
    for c_periph in (False, True):
        with patch.object(periph, "C_PERIPH", c_periph), patch.object(periph, "FAST_READS", False):
            cpu = sh2a.CPU()
            machine = periph.Machine(cpu)
        for addr, size, value in (
            (0xFFFF8300, 1, 0xC0), (0xFFFF830E, 2, 9),   # MT0 clears on TGRD = 9 (period 10)
            (0xFFFF8400, 1, 0x60), (0xFFFF8401, 1, 0x02), # MT2 CCLR=3, PWM mode 1
            (0xFFFF8281, 1, 0x05), (0xFFFF8280, 1, 0x05), # synchronize and start MT0/MT2
        ):
            assert cpu.write(addr, size, value) == 0
        cpu.s.cycles = 13
        machine.sync()
        assert cpu.read(0xFFFF8306, 2) == 3 and cpu.read(0xFFFF8406, 2) == 3, c_periph
        assert cpu.write(0xFFFF8280, 1, 0) == 0
        cpu.s.cycles = 40
        machine.sync()
        assert cpu.read(0xFFFF8306, 2) == 3 and cpu.read(0xFFFF8406, 2) == 3, c_periph


def test_register_db_loads():
    db = periph.load_regdb()
    assert len(db) > 1000 and all(0xFF000000 <= a for a in list(db)[:50])


def test_clock_default():
    assert periph.F_SYS == 8 * periph.XIN_HZ


def test_missing_files_give_clear_errors():
    for k in ("SH2A_IMG_C020", "SH2A_IMAGE"): os.environ.pop(k, None)
    for fn in (lambda: family.chip("C020"), lambda: paths.env_path("SH2A_IMAGE", "x")):
        try: fn()
        except SystemExit as e: assert "SH2A_" in str(e)
        else: raise AssertionError("expected SystemExit")


def test_layout_table_covers_requested_cars():
    fams = {v[0] for v in family.CARS.values()}
    assert fams == {"civic", "crv", "thr"} and family.KEY_OFF["thr"] == 0x6800


def test_mazda_companion_frames():
    import mazda_companion as mc
    tx = bytearray(13)
    ms = {"data": [0] * 13, "frame_rx": 13}
    machine = SimpleNamespace(sbi=[SimpleNamespace(master=ms)], _push_master=lambda: None, _p=None, now=lambda: 0)
    cpu = SimpleNamespace(read=lambda a, n: tx[a - mc.TX_FRAME])
    answers = {q: bytes([q, 1, 2, 3]) for q in range(mc.QUESTIONS)}
    comp = mc.Companion(machine, cpu, answers)
    seen = []
    for k in range(40):
        f = list(ms["data"]); seen.append(f)
        assert sum(f) & 0xFF == 0xFF                                # 0x5CC2C: byte sum of the frame
        q = f[7] >> 4
        assert bytes(f[3:7]) == answers[q] and f[2] == 0
        if k: assert q == (seen[-2][7] >> 4) + 1 or (q == 0 and seen[-2][7] >> 4 == mc.QUESTIONS - 1)
        tx[3] = q << 4; tx[4:8] = bytes([0xA0 + q, 0, 0, 0]); tx[12] = 0; tx[12] = (~sum(tx[:12])) & 0xFF
        comp.on_frame(ms)
    assert [f[7] & 0xF for f in seen[:5]] == [0xF] * 4 + [0]         # sync nibble, then questions
    assert comp.learned[5] == bytes([0xA5, 0, 0, 0])
    held = list(ms["data"]); ms["frame_rx"] = 5; comp.on_frame(ms)   # a frame the MCU did not clock in is offered again
    assert ms["data"] == held


def test_mazda_companion_echoes_power_requests():
    import mazda_companion as mc
    tx = bytearray(13)
    ms = {"data": [0] * 13, "frame_rx": 13}
    machine = SimpleNamespace(sbi=[SimpleNamespace(master=ms)], _push_master=lambda: None, _p=None, now=lambda: 0)
    power = SimpleNamespace(partner_relay=False)
    comp = mc.Companion(machine, SimpleNamespace(read=lambda a, n: tx[a - mc.TX_FRAME]), {}, power=power)
    for request, flags, relay in ((0x07, 0x3F, False), (0x0F, 0x7F, True), (0x1F, 0xFF, True), (0x07, 0x3F, False)):
        tx[2] = request; tx[12] = 0; tx[12] = (~sum(tx[:12])) & 0xFF
        comp.on_frame(ms)
        assert ms["data"][0] == flags and power.partner_relay is relay
    tx[2] = 0x1F                                                    # bad checksum: the request is ignored
    comp.on_frame(ms)
    assert ms["data"][0] == 0x3F and power.partner_relay is False


def test_mazda_power_stage_follows_the_switches():
    import mazda_power as mp
    clock = [0]
    adc = SimpleNamespace(value_fn=lambda ch, now: 0x1230 if ch == 4 else None)
    machine = SimpleNamespace(now=lambda: clock[0], adcs=[None, adc], ports=SimpleNamespace(dynamic={}))
    latch = {mp.PORT_A: 0, mp.PORT_D: 0, mp.PORT_G: 0}
    stage = mp.PowerStage(machine, battery_v=14.0)
    stage._latch = lambda addr: latch[addr]
    def settle(seconds=0.5):
        clock[0] += int(seconds * periph.F_SYS); return stage.volts()
    assert adc.value_fn(4, 0) == 0x1230 and adc.value_fn(7, 0) is None      # other channels keep their source
    latch[mp.PORT_D] = 0x80; latch[mp.PORT_G] = 0x1000
    assert settle() < 0.1                                                    # relay test step 1: port pins only
    latch[mp.PORT_D] = 0; latch[mp.PORT_G] = 0; stage.partner_relay = True
    assert settle() < 0.1                                                    # step 2: companion request only
    stage.partner_relay = False; latch[mp.PORT_A] = 0x08
    assert 4.0 < settle() < 14.0 and machine.ports.dynamic[("E", 0)]() == 1  # pre-charge: above both thresholds
    latch[mp.PORT_D] = 0x80; latch[mp.PORT_G] = 0x1000; stage.partner_relay = True
    assert abs(settle() - 14.0) < 0.01
    assert adc.value_fn(16, clock[0]) == int(round(stage.volts() * 65536 / 30))    # AD1DR16, 30 V full scale
    latch[mp.PORT_A] = 0; latch[mp.PORT_D] = 0
    assert settle() < 0.1 and machine.ports.dynamic[("E", 4)]() == 0


def test_mazda_precharge_reproduces_the_snapshot():
    # bench snapshot: 11.89 V at the pre-charge log point (192 ms after switch-on), settled at 13.86 V
    import mazda_power as mp
    clock = [0]
    adc = SimpleNamespace(value_fn=None)
    machine = SimpleNamespace(now=lambda: clock[0], adcs=[None, adc], ports=SimpleNamespace(dynamic={}))
    stage = mp.PowerStage(machine, battery_v=lambda now: 13.86)
    stage._latch = lambda addr: 0x08 if addr == mp.PORT_A else 0
    clock[0] = int(0.192 * periph.F_SYS)
    assert abs(stage.volts() - 11.89) < 0.02
    clock[0] = int(2.0 * periph.F_SYS)
    assert abs(stage.volts() - 13.86) < 0.01


def test_mazda_capture_holes_are_bridged():
    import replay
    F = replay.F
    def cam(t, count):
        return (int(t * F), 0x243, False, False, bytes([count << 4 | 8, 0, 8, 0x20, 2, 0, 0, (0xC7 - count) & 0xFF]), "can0")
    frames = []
    for k in range(300):
        t = k * 0.01
        if 1.0 <= t < 2.0: continue                                           # nothing at all for a second
        frames.append((int(t * F), 0x202, False, False, bytes([k & 0xFF] * 8), "can0"))
        if k % 5 == 0: frames.append(cam(t, (k // 5) & 0xF))
    frames.sort(key=lambda f: f[0])
    out, holes = replay.fill_capture_gaps(frames, advance={0x243: replay.mazda_next_counted})
    assert len(holes) == 1 and holes[0][2] > 100
    added = [f for f in out if f[5] == "gapfill"]
    assert all(1.0 * F <= f[0] < 2.0 * F for f in added)
    assert {f[4] for f in added if f[1] == 0x202} == {bytes([99] * 8)}        # other IDs repeat their last data
    last = cam(0.95, 19 & 0xF)
    for f in sorted((f for f in added if f[1] == 0x243), key=lambda f: f[0]):
        assert f[4][0] >> 4 == ((last[4][0] >> 4) + 1) & 0xF                  # counter moves
        assert sum(f[4][1:7]) == sum(last[4][1:7])
        assert (f[4][7] + (f[4][0] >> 4)) & 0xFF == (last[4][7] + (last[4][0] >> 4)) & 0xFF   # checksum follows it
        last = f
    assert replay.fill_capture_gaps(out)[1] == []


def test_mazda_sensor_smoothing_keeps_the_signal():
    import math, random, replay
    rng = random.Random(1)
    true = lambda t: 30.0 * math.sin(2 * math.pi * 0.5 * t)
    samples = [(0.012 * k + rng.uniform(-0.004, 0.004), round(true(0.012 * k), 1)) for k in range(500) if not 200 <= k < 260]
    out = replay.smooth_samples(samples)
    assert len(out) == len(samples) and all(b[0] > a[0] for a, b in zip(out, out[1:]))
    def roughness(rows):                                          # typical rate change between neighbouring samples
        rates = [(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(rows, rows[1:]) if b[0] - a[0] < 0.03]
        return sorted(abs(b - a) for a, b in zip(rates, rates[1:]))[len(rates) // 2]
    assert roughness(out) < roughness(sorted(samples)) / 5
    assert max(abs(v - true(t)) for t, v in out) < 0.15           # no lag, the hole is not smoothed across


def test_mazda_plant_frames_and_column():
    import mazda_plant
    # 0x082 frames captured on a CX-5 (angle -8.2 deg, counters 8 and 9): rebuilding them keeps the checksum
    for hexframe in ("00007c5c8b8400da", "00007c5a8b9400db"):
        data = bytes.fromhex(hexframe)
        angle = int.from_bytes(data[2:4], "big") * 0.05 - 1600
        assert mazda_plant.steer_082(data, angle) == data
    moved = mazda_plant.steer_082(bytes.fromhex("00007c5c8b8400da"), 12.5)
    assert abs(int.from_bytes(moved[2:4], "big") * 0.05 - 1600 - 12.5) < 1e-9 and moved[5:] == bytes.fromhex("8400da")
    W = (moved[2] << 7) | (moved[3] >> 1)
    assert moved[4] == ~(((W >> 8) & 0x7F) + (W & 0xFF) + (moved[5] >> 4)) & 0xFF

    def lkas_checksum(d):                                         # mazda/README.md, EPS checksum of 0x243
        W = ((d[3] & 0x3F) << 6) | (d[4] >> 2); ang = ((d[4] & 3) << 10) | (d[5] << 2) | (d[6] >> 6)
        return ~((d[0] >> 4) + (d[0] & 0xF) + d[1] + d[2] + (((d[3] >> 6) & 3) << 4) + W + ((W >> 8) & 0xF)
                 + (ang >> 6) + (((ang & 0x3F) << 2) | ((d[6] >> 4) & 3))) & 0xFF
    frame = bytearray([0x3A, 0x2C, 0, 0x60, 0x02, 0, 0, 0]); frame[7] = lkas_checksum(frame)
    for req in (0, 300, -700):
        out = mazda_plant.lkas_243(bytes(frame), req)
        assert (((out[0] & 0xF) << 8) | out[1]) - 0x800 == req and out[0] >> 4 == 3
        assert out[7] == lkas_checksum(out)
    assert replay.parse_lkas_request("25:300,40:0") == [(25.0, 300), (40.0, 0)]
    assert [replay.lkas_request_at([(25.0, 300), (40.0, 0)], t) for t in (10, 30, 50)] == [0, 300, 0]

    # Column alone, no firmware, standing still: a constant hand torque twists the torsion bar (the undamped hand
    # wheel rings around it) and the torque sensor reads it with the log's sign (positive count = towards positive
    # angle).
    machine = periph.CMachine(sh2a.CPU(), spi_master=True)
    plant = mazda_plant.ColumnPlant(machine, machine.cpu, replay.TimeMap(0, 0), replay.F, 0.0, driver="off")
    plant.driver_torque = lambda t: 0.5
    now = int(3.0 * replay.F)
    assert plant.ad0(5, now) > 0x8000 > plant.ad0(3, now)
    assert 0 < plant.T_tb < 1.0 and plant.th_h > plant.th_p > 0 and plant.sas_deg() > 0
    assert plant.ad0(5, now) + plant.ad0(3, now) == 0x10000 and len(plant.trace) > 100


def test_cpu_set_block_stops_fetch_and_data_access():
    code = bytes.fromhex("E005" "7003" "0009") + b"\0" * 58
    c = sh2a.CPU(flat=False, exceptions=False)
    c.add_region(0, code, readonly=True)
    c.add_region(0xFFF80000, b"", size=0x1000)
    c.s.pc = 0; c.s.r[15] = 0xFFF80800
    c.set_block(0, 0x40, "test block")
    c.step()
    assert c.status_name == "blocked", c.status_name
    c.set_block(0, 0)                                                 # disarm: the same code runs
    c2 = sh2a.CPU(flat=False, exceptions=False)
    c2.add_region(0, code, readonly=True); c2.add_region(0xFFF80000, b"", size=0x1000)
    c2.s.pc = 0; c2.s.r[15] = 0xFFF80800
    c2.set_block(0, 0x40, "x"); c2.set_block(0, 0)
    c2.step(); c2.step()
    assert c2.s.r[0] == 8


def test_rom_flash_model_erase_program_rules():
    import flash_model as fm
    img = bytes(range(256)) * (fm.ROM_SIZE // 256)
    r = fm.RomFlash(img, allow_boot_block=False)
    assert r.block_of(0x9000) == (0x8000, 0x2000) and r.block_of(0x5FFFF) == (0x50000, 0x10000)
    assert r.block_of(0x60000) is None                                # 384 KB part: no EB13/EB14
    try:
        r.begin("program", 0x8000); raise AssertionError("program of initial content accepted")
    except fm.FlashModelError:
        pass
    r = fm.RomFlash(img)
    r.begin("erase", 0x8100); r.finish_erase(0x8100)
    assert r.data[0x8000:0xA000] == b"\xff" * 0x2000 and r.data[0xA000] == 0
    r.begin("program", 0x8000); r.finish_program(0x8000, b"\x5a" * 256)
    assert r.data[0x8000:0x8100] == b"\x5a" * 256
    try:
        r.begin("program", 0x8000); raise AssertionError("second program of a page accepted")
    except fm.FlashModelError:
        pass
    r = fm.RomFlash(img)
    r.begin("erase", 0xA000)                                          # interrupted: never finished
    assert r.indeterminate_ranges() == [(0xA000, 0xC000)]
    try:
        r.resolve_indeterminate("strict"); raise AssertionError("indeterminate flash accepted")
    except fm.FlashModelError:
        pass
    r.resolve_indeterminate("erased")
    assert r.data[0xA000:0xC000] == b"\xff" * 0x2000
    r.begin("erase", 0x2000); r.finish_erase(0x2000)
    assert r.boot_block_touched


def test_emu_stub_driver_blob():
    import stub_driver
    blob = stub_driver.build(); stub_driver.check(blob)
    assert b"EMU-STUB-NOT-FOR-HARDWARE" in blob
    with open(os.path.join(os.path.dirname(stub_driver.__file__), "stub_driver.bin"), "rb") as f:
        assert f.read() == blob


if __name__ == "__main__":
    for n, f in sorted(globals().items()):
        if n.startswith("test_"): f(); print("ok", n)
    print("SMOKE PASS")
