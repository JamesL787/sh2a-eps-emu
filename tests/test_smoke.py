"""Smoke test: needs NO firmware. Builds the C core, runs hand-written SH-2A code, loads the register DB and checks
the per-car layout helpers fail cleanly without user files.   python3 tests/test_smoke.py"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sh2a_emu"))
import sh2a, periph, paths, family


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
