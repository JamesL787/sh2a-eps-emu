"""
Step 2b: edge-case probes, each run on boot_model.BootModel and on the real KJ01 boot (emulator, stub driver).
Prints one line per probe step: model answer | real answer.
"""
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402
import boot_model  # noqa: E402
from probe import Raw, hx  # noqa: E402

ST = C.stock()
DRV = C.stub_vbf()


def model():
    m = boot_model.BootModel(ST)
    return m


def emu():
    return C.harness(ST, stub=True)


def where(r):
    """Ask F188 + D100: who answers and in which session."""
    f = r.final(b"\x22\xF1\x88", timeout=0.3)
    d = r.final(b"\x22\xD1\x00", timeout=0.3)
    who = "none" if f is None else ("boot" if f[3:7] == b"KJ01" else "app" if f[:3] == b"\x62\xF1\x88" else hx(f))
    return f"{who} D100={hx(d)}"


def p_wrong_key(r, out):
    r.enter_from_app()
    s = r.final(b"\x27\x01"); out.append(("27 01", hx(s)))
    out.append(("27 02 wrong key", hx(r.final(b"\x27\x02\x00\x00\x00"))))
    out.append(("27 02 again (no new seed)", hx(r.final(b"\x27\x02\x00\x00\x00"))))
    s = r.final(b"\x27\x01"); out.append(("27 01 again", hx(s)))
    if s and s[0] == 0x67:
        out.append(("27 02 right key", hx(r.final(b"\x27\x02" + C.V.use_image(ST).key(bytes(s[2:5]))))))
    out.append(("27 01 when unlocked", hx(r.final(b"\x27\x01"))))
    for k in range(3):
        s = r.final(b"\x10\x02")
        s = r.final(b"\x27\x01")
        out.append((f"wrong key #{k + 2} after 10 02", hx(r.final(b"\x27\x02\x00\x00\x01"))))


def p_s3(r, out):
    r.enter_from_app(); r.unlock()
    r.tr.sleep(4.8); out.append(("3E 00 after 4.8 s idle", hx(r.final(b"\x3E\x00"))))
    r.tr.sleep(5.3); out.append(("after 5.3 s idle (no Writ)", where(r)))


def p_s3_writ(r, out):
    r.enter_from_app(); r.unlock(); r.driver(DRV)
    out.append(("FF00 0x50000", hx(r.ff00(0x50000, 0x10000))))
    r.tr.sleep(6.0); out.append(("after 6 s idle (Writ set)", where(r)))
    r.tr.sleep(10.0); out.append(("10 s later", where(r)))
    out.append(("10 02 in boot default session", hx(r.final(b"\x10\x02", timeout=2.0))))
    out.append(("then", where(r)))
    out.append(("11 01 with Writ set", hx(r.final(b"\x11\x01"))))
    r.tr.sleep(1.0); out.append(("1 s after 11 01", where(r)))


def p_seq(r, out):
    r.enter_from_app(); r.unlock(); r.driver(DRV)
    out.append(("FF00 0x50000", hx(r.ff00(0x50000, 0x10000))))
    d = C.V.to_file_form(0x50000, ST[0x50000:0x60000])
    out.append(("34 0x50000", hx(r.final(b"\x34\x00\x44" + struct.pack(">II", 0x50000, 0x10000)))))
    out.append(("34 again while active", hx(r.final(b"\x34\x00\x44" + struct.pack(">II", 0x50000, 0x10000)))))
    out.append(("37 before any data", hx(r.final(b"\x37"))))
    out.append(("36 seq 02 (expect 01)", hx(r.final(b"\x36\x02" + d[:0x400], timeout=2.0))))
    out.append(("36 seq 01", hx(r.final(b"\x36\x01" + d[:0x400], timeout=2.0))))
    out.append(("36 seq 01 repeated", hx(r.final(b"\x36\x01" + d[:0x400], timeout=2.0))))
    out.append(("36 seq 01 repeated, other data", hx(r.final(b"\x36\x01" + d[0x400:0x800], timeout=2.0))))
    out.append(("36 seq 02 0x80 bytes (not page multiple)", hx(r.final(b"\x36\x02" + d[0x400:0x480], timeout=2.0))))
    out.append(("36 seq 03 0x401 bytes", hx(r.final(b"\x36\x03" + d[0x500:0x901], timeout=2.0))))
    out.append(("37 early", hx(r.final(b"\x37", timeout=2.0))))
    out.append(("state", where(r)))


def p_segs(r, out):
    r.enter_from_app(); r.unlock(); r.driver(DRV)
    out.append(("FF00 0x8000", hx(r.ff00(0x8000, 0x2000))))
    n = 1
    for p in range(0x8000, 0x9000, 0x100):
        x = r.download(p, ST[p:p + 0x100])
        n += 1
        if x[0] != "37" or not x[1] or x[1][0] != 0x77:
            out.append((f"download #{n}", repr(x[0]) + " " + hx(x[-1])))
            break
    out.append(("0304", hx(r.final(b"\x31\x01\x03\x04"))))


def p_misc(r, out):
    r.enter_from_app()
    out.append(("31 FF00 before unlock", hx(r.ff00(0x50000, 0x10000))))
    r.unlock()
    out.append(("31 FF00 before driver", hx(r.ff00(0x50000, 0x10000))))
    out.append(("31 FF01 before driver", hx(r.ff01(0x50000, 0x10000))))
    out.append(("34 data before 0301", hx(r.final(b"\x34\x00\x44" + struct.pack(">II", 0x50000, 0x10000)))))
    r.driver(DRV)
    out.append(("34 outside table 0x4000", hx(r.final(b"\x34\x00\x44" + struct.pack(">II", 0x4000, 0x100)))))
    out.append(("34 0x60000", hx(r.final(b"\x34\x00\x44" + struct.pack(">II", 0x60000, 0x100)))))
    out.append(("FF00 0x0", hx(r.ff00(0x0, 0x2000))))
    out.append(("FF00 0x60000", hx(r.ff00(0x60000, 0x10000))))
    out.append(("FF01 0x50000 spanning 2 entries", hx(r.ff01(0x40000, 0x20000))))
    out.append(("34 spanning 2 entries", hx(r.final(b"\x34\x00\x44" + struct.pack(">II", 0x40000, 0x20000)))))
    out.append(("functional 3E 80 (no answer expected)", "sent"))
    r.tr.send(0x7DF, bytes([2, 0x3E, 0x80, 0, 0, 0, 0, 0]))
    out.append(("  answer", hx(r.tp.recv(0.2))))
    out.append(("10 03 in boot", hx(r.final(b"\x10\x03"))))
    out.append(("22 F18C", hx(r.final(b"\x22\xF1\x8C"))))
    out.append(("22 F162", hx(r.final(b"\x22\xF1\x62"))))
    out.append(("10 01 in boot", hx(r.final(b"\x10\x01"))))
    r.tr.sleep(1.0); out.append(("1 s after 10 01", where(r)))


def p_window(r, out):
    """Start-up window: how many ms after power-on does 02 10 02 get answered (sent every 1 ms)."""
    if hasattr(r.h, "power_cycle"):
        r.h.power_cycle()
    else:
        r.h.power_off(); r.h.power_on()
    t0 = r.tr.now()
    first = None; last_ok = None
    while r.tr.now() - t0 < 0.1:
        r.tr.send(0x730, bytes([2, 0x10, 0x02, 0, 0, 0, 0, 0]))
        x = r.tr.recv(0.001)
        if x and x[1][:3] == b"\x06\x50\x02":
            first = r.tr.now() - t0
            break
    out.append(("window answer after power-on (ms)", "none" if first is None else f"{first * 1e3:.2f}"))


PROBES = [p_wrong_key, p_s3, p_s3_writ, p_seq, p_segs, p_misc, p_window]


def main():
    for p in PROBES:
        res = {}
        for name, mk in (("model", model), ("real", emu)):
            out = []
            try:
                p(Raw(mk()), out)
            except Exception as e:
                out.append(("EXCEPTION", f"{type(e).__name__}: {str(e)[:200]}"))
            res[name] = out
        print(f"== {p.__name__}")
        n = max(len(res["model"]), len(res["real"]))
        for i in range(n):
            a = res["model"][i] if i < len(res["model"]) else ("", "")
            b = res["real"][i] if i < len(res["real"]) else ("", "")
            k = a[0] if a[0] == b[0] else f"{a[0]} / {b[0]}"
            flag = "" if a[1] == b[1] else "   <-- DIFF"
            print(f"  {k:42s} model: {a[1]:28s} real: {b[1]}{flag}")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
