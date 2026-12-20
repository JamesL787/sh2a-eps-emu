"""family.setup_spi_gate: the SBI0 placeholder master becomes request-driven (periph_core.c pm_master_wait) for cars that
request each partner frame on a pin (A220: PG2). Needs NO firmware: a hand-written idle loop runs while the host plays
the slave app (SBI0 slave enable, first word loaded, request pin).   python3 tests/test_spi_gate.py"""
import os, struct, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sh2a_emu"))
import periph, boot, family

SB0CR0, SB0DR, PGR, PGDR = 0xFF620000, 0xFF620004, 0xFF46400C, 0xFF46402C
MS = periph.F_SYS // 1000


def _boot(car):
    img = struct.pack(">II", 0x100, 0xFFF81000).ljust(0x100, b"\xff") + bytes.fromhex("AFFE0009")   # bra . ; nop
    with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f: f.write(img)
    try: b = boot.Boot(f.name, spi_master=True)
    finally: os.unlink(f.name)
    c = b.cpu
    c.write(PGDR, 2, 0x0004); c.write(PGR, 2, 0x0004)        # PG2 output, high = no request
    c.write(SB0CR0, 1, 0x40); c.write(SB0DR, 2, 0x0000)       # SBI0 slave enabled, first word loaded
    return b, family.setup_spi_gate(b, car)


def _run_to(b, t):
    r = b.run(10**12, t)
    assert r == "virtual-time budget reached", r
    b.m._pull_master(); ms = b.m.sbi[0].master
    return ms["frames"], ms["words"]


def test_table_covers_only_a220():
    assert set(family.SPI_REQ_GATE) == {"A220"} and family.SPI_REQ_GATE["A220"] == (PGR, 2)


def test_request_driven_master_for_a220():
    b, on = _boot("A220"); assert on
    assert _run_to(b, 3 * MS) == (0, 0)                       # frame line up, no request: nothing clocked
    b.cpu.write(PGR, 2, 0x0000)                               # request (app: after arming SBI0 + DMA)
    assert _run_to(b, 3 * MS + MS // 5)[1] == 28              # one whole frame
    assert _run_to(b, 5 * MS)[1] == 28                        # request still held: no second frame
    b.cpu.write(PGR, 2, 0x0004)                               # release (app: DMA-complete ISR)
    _run_to(b, 5 * MS + MS // 2)                              # app's next 4 ms task comes later
    b.cpu.write(SB0DR, 2, 0x0000); b.cpu.write(PGR, 2, 0x0000)
    assert _run_to(b, 7 * MS)[1] == 56                        # next request -> next frame


def test_other_cars_keep_free_running_master():
    b, on = _boot("C020"); assert not on
    frames, words = _run_to(b, 3 * MS + MS // 2)
    assert frames == 4 and words == 4 * 28                    # frames at 0, 1, 2, 3 ms with no request at all


if __name__ == "__main__":
    for n, f in sorted(globals().items()):
        if n.startswith("test_"): f(); print("ok", n)
    print("SPI GATE PASS")
