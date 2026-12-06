"""
Power cuts inside a data-flash command are not modelled by the emulator (the harness stops). This script covers
them by construction: for each such cut, the code flash is what the campaign shows at that instant and the flag
block 0x6000-0x67FF is given every outcome hardware could leave (erased, old content kept, random garbage, and
a half-programmed "Writ"). Each state is powered on with the real boot, then the flasher is re-run.
"""
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402
import campaign as K  # noqa: E402


def code_state(kind):
    s, t = C.stock(), C.patched()
    img = bytearray(s)
    if kind in ("SSE", "ESE"):
        img[0x50000:0x60000] = b"\xff" * 0x10000
    if kind == "ESE":
        img[0x10000:0x20000] = b"\xff" * 0x10000
    if kind == "TTT":
        img = bytearray(t)
    return bytes(img)


def flag(variant, base):
    eep = bytearray(base)
    rnd = random.Random(7)
    if variant == "erased":
        eep[0x6000:0x6800] = b"\xff" * 0x800
    elif variant == "Writ kept":
        eep[0x6000:0x6800] = b"\xff" * 0x800
        eep[0x6008:0x6010] = b"Writ\0\0\0\0"
    elif variant == "garbage":
        eep[0x6000:0x6800] = bytes(rnd.randrange(256) for _ in range(0x800))
    elif variant == "half Writ":
        eep[0x6000:0x6800] = b"\xff" * 0x800
        eep[0x6008:0x600C] = b"Wr\xff\xff"
    return bytes(eep)


CASES = [("app 10 02 hand-off / boot request erase", "SSS"), ("FF00#1 Writ program", "SSS"),
         ("FF00#2 blank check / flag erase", "SSE"), ("FF00#3 flag erase", "ESE"), ("0304 flag erase", "TTT")]


def main():
    base = open(C.DATAFLASH, "rb").read()
    src, tgt = C.stock(), C.patched()
    drv = C.real_driver_vbf()
    bad = 0
    for name, cs in CASES:
        for v in ("erased", "Writ kept", "garbage", "half Writ"):
            h = C.harness(code_state(cs), stub=False, eeprom=flag(v, base), lock_bits=C.lock_bits("unlocked"))
            st, pn, d100, ids = K.who_runs(h)
            blocks = K.classify(h.code_flash(), src, tgt)
            crit = st == "app" and blocks not in ("SSS", "TTT")
            if h.code_flash() == tgt and st == "app":
                rec, ok = "not needed (target runs)", True
            else:
                err, _ = K.run_flasher(h, C.EmuTransport(h), src, tgt, drv, True, C.U)
                ok = h.code_flash() == tgt and not C.writ(h)
                rec = err or "ok"
            bad += crit or not ok
            print(f"{name:42s} code={cs} flag={v:10s} -> runs {st:4s} {pn or '':16s} {'CRITICAL ' if crit else ''}"
                  f"reflash: {rec[:70]} reached target: {ok}", flush=True)
    print(f"{bad} bad")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
