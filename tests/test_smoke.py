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
    assert angle.at(0.5) == 0.5 and torque.at(0.5) == 4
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
    assert corrected[10:12] == [0x1280, 0x1280]
    assert corrected[-1] & 0xFF00 == frame[-1] & 0xFF00
    assert sum(corrected) & 0xFF == 0xFF

    now = 2 * replay.F
    with patch.object(machine, "now", return_value=now):
        master["on_frame"](master)
    assert corrected[10] < 0x1280 < corrected[11]
    assert sum(corrected) & 0xFF == 0xFF
    with patch.object(machine.mtu, "tioc0a", return_value=1):
        sample = machine.adcs[1].value_fn(4, now)
        assert sample > 0x8000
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


if __name__ == "__main__":
    for n, f in sorted(globals().items()):
        if n.startswith("test_"): f(); print("ok", n)
    print("SMOKE PASS")
