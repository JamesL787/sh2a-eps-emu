"""
flash/driver/DESIGN.md section 10 checks for the real flashdrv.bin, downloaded over UDS to the real KJ01 boot in the
emulator (harness stub_driver=False, strict FCU model). Prints one block per check.
  python3 driver_checks.py [--only Dn]
"""
import argparse
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402
from probe import Raw, hx  # noqa: E402

DRV = C.real_driver_vbf()
ST = C.stock()
PARAM_ERR = 0xFFF80D98
DRV_LO, DRV_HI = 0xFFF80000, 0xFFF80800


def new(**kw):
    kw.setdefault("lock_bits", C.lock_bits("unlocked"))
    h = C.harness(ST, stub=False, **kw)
    r = Raw(h)
    r.enter_from_app(); r.unlock()
    return h, r


def drv_cmds(h, i0=0):
    f = h.b.m.fcu
    return [(f.cmd_t[i], hex(a), n, hex(v)) for i, (st, pc, a, n, v) in enumerate(f.cmd_log) if i >= i0 and DRV_LO <= pc < DRV_HI]


def ev(h, kinds=("enter_pe", "exit_pe", "erase_start", "erase_done", "program_start", "freset", "ABORT", "error")):
    return [e for e in h.rom.events if e[1] in kinds]


def perr(h):
    return hex(int.from_bytes(h.ram(PARAM_ERR, 2), "big"))


def fcu_state(h):
    f = h.b.m.fcu
    return dict(FENTRYR=f.fentry, FSTATR0=hex(f._fstatr0()), FASTAT=hex(f.fastat_err), FPROTCN=f.fprotcn, notified=f.notified)


def complete_cycle(h, r):
    """FF00 + download stock 0x50000 + 0304 + 11 01: the boot still sets/clears Writ and resets into the app."""
    x = r.ff00(0x50000, 0x10000)
    w1 = C.writ(h)
    d = r.download(0x50000, C.V.to_file_form(0x50000, ST[0x50000:0x60000]))
    z = r.final(b"\x31\x01\x03\x04")
    w2 = C.writ(h)
    e = r.final(b"\x11\x01")
    h.run_for(1.2)
    ids = {i for t, i, dd in h.tx_log if t > h.now() - 0.5}
    return f"FF00 {hx(x)} Writ={w1}; 37 {hx(d[-1])}; 0304 {hx(z)} Writ={w2}; 11 01 {hx(e)}; app cyclic 0x241: {0x241 in ids}"


def D1():
    h, r = new()
    d = C.V.parse_vbf(DRV).blocks[0]
    x = r.download(d[0], d[1])
    i0 = len(h.b.m.fcu.cmd_log)
    e0 = len(h.rom.events)
    z = r.final(b"\x31\x01\x03\x01\x00\x00\x00\x00")
    print("31 01 0301 ->", hx(z), " param err", perr(h))
    print("driver FCU command writes during init:", drv_cmds(h, i0))
    print("rom events during init:", h.rom.events[e0:])
    print("FCU after init:", fcu_state(h))


def D2():
    h, r = new()
    r.driver(DRV)
    for a, n in ((0x10000, 0x10000), (0xC000, 0x2000)):
        i0 = len(h.b.m.fcu.cmd_log); e0 = len(h.rom.events); t0 = h.now(); x0 = len([e for e in h.events if "WDT" in e[1]])
        rsp = r.req(b"\x31\x01\xFF\x00" + struct.pack(">II", a, n), timeout=3.0)
        cmds = [c for c in drv_cmds(h, i0) if c[3] in ("0x20", "0xd0")]
        print(f"FF00 {a:#x}+{n:#x}: responses {[hx(y) for y in rsp]} in {h.now() - t0:.4f} s; erase cmds {cmds}; "
              f"rom events {[e[1:] for e in h.rom.events[e0:] if e[1] in ('erase_start', 'erase_done')]}; "
              f"block all FF: {h.code_flash()[a:a + n] == b'\xff' * n}; watchdog resets during erase: "
              f"{len([e for e in h.events if 'WDT' in e[1]]) - x0}; param err {perr(h)}; FCU {fcu_state(h)}")


def D3():
    h, r = new()
    r.driver(DRV)
    r.ff00(0x50000, 0x10000)
    e0 = len(h.rom.events)
    d = r.download(0x50000, C.V.to_file_form(0x50000, ST[0x50000:0x60000]))
    progs = [e for e in h.rom.events[e0:] if e[1] == "program_start"]
    nonff = [a for a in range(0x50000, 0x60000, 0x100) if ST[a:a + 0x100] != b"\xff" * 0x100]
    print(f"download 0x50000: 37 {hx(d[-1])}; program commands {len(progs)}, non-FF pages {len(nonff)}, "
          f"programmed set == non-FF set: {sorted(int(e[2], 16) for e in progs) == nonff}; read back == stock: "
          f"{h.code_flash()[0x50000:0x60000] == ST[0x50000:0x60000]}")


def D4():
    cases = [("FF00 0x0+0x2000", lambda r: r.ff00(0x0, 0x2000)),
             ("FF00 0x6000+0x2000", lambda r: r.ff00(0x6000, 0x2000)),
             ("FF00 0x7F00+0x200 (straddle)", lambda r: r.ff00(0x7F00, 0x200)),
             ("FF00 0x8000+0x2000", lambda r: r.ff00(0x8000, 0x2000)),
             ("FF00 0xA000+0x2000", lambda r: r.ff00(0xA000, 0x2000)),
             ("FF00 0x60000+0x10000", lambda r: r.ff00(0x60000, 0x10000)),
             ("FF00 0x10000+0x8000 (partial block)", lambda r: r.ff00(0x10000, 0x8000)),
             ("FF00 0x18000+0x8000 (partial, second half)", lambda r: r.ff00(0x18000, 0x8000)),
             ("34/36 0x30000 without erase (non-blank pages)", None)]
    for name, fn in cases:
        h, r = new()
        r.driver(DRV)
        i0 = len(h.b.m.fcu.cmd_log); e0 = len(h.rom.events)
        try:
            if fn:
                x = hx(fn(r))
            else:
                y = r.final(b"\x34\x00\x44" + struct.pack(">II", 0x30000, 0x10000))
                x = "34 " + hx(y) + "; 36 " + hx(r.final(b"\x36\x01" + C.V.to_file_form(0x30000, ST[0x30000:0x30400]), timeout=2.0))
            fcu = drv_cmds(h, i0)
            evs = [e[1:] for e in h.rom.events[e0:]]
            print(f"{name:48s} -> {x}; param err {perr(h)}; driver FCU writes {len(fcu)}; rom events {evs[:4]}; "
                  f"Writ={C.writ(h)}; code unchanged={h.code_flash() == ST}")
            print("   then:", complete_cycle(h, r))
        except Exception as e:
            print(f"{name:48s} -> EXCEPTION {type(e).__name__}: {str(e)[:300]}")


def D6():
    # (a) FRDY never set during an erase
    for kind in ("erase", "program"):
        h, r = new(indeterminate="erased")
        r.driver(DRV)
        orig = h.rom.duration
        if kind == "program":
            r.ff00(0x50000, 0x10000)
        h.rom.duration = lambda k, size=None, f_pba=None, _o=orig, _k=kind: 1e6 if k == _k else _o(k, size, f_pba)
        e0 = len(h.rom.events); t0 = h.now()
        try:
            if kind == "erase":
                rsp = r.req(b"\x31\x01\xFF\x00" + struct.pack(">II", 0x50000, 0x10000), timeout=10.0, p2star=10.0)
            else:
                r.final(b"\x34\x00\x44" + struct.pack(">II", 0x50000, 0x10000))
                rsp = r.req(b"\x36\x01" + C.V.to_file_form(0x50000, ST[0x50000:0x50400]), timeout=10.0, p2star=10.0)
            print(f"FRDY never set during {kind}: responses {[hx(y) for y in rsp]} after {h.now() - t0:.3f} s; param err "
                  f"{perr(h)}; rom events {[e[1:] for e in h.rom.events[e0:]]}; FCU {fcu_state(h)}; "
                  f"harness events {[e for e in h.events if e[0] >= t0][:5]}")
            h.rom.duration = orig
            print("   then:", complete_cycle(h, r))
        except Exception as e:
            print(f"FRDY never set during {kind}: EXCEPTION {type(e).__name__}: {str(e)[:400]}")
    # (b) lock bit set on the target block, non-strict FCU: ERSERR / PRGERR latch like hardware
    h, r = new(lock_bits=C.lock_bits("locked:0x50000"), strict=False)
    r.driver(DRV)
    e0 = len(h.rom.events)
    try:
        rsp = r.req(b"\x31\x01\xFF\x00" + struct.pack(">II", 0x50000, 0x10000), timeout=3.0)
        print(f"lock bit on 0x50000, erase: responses {[hx(y) for y in rsp]}; param err {perr(h)}; rom errors "
              f"{h.rom.errors[-2:]}; FCU {fcu_state(h)}; block intact {h.code_flash()[0x50000:0x60000] == ST[0x50000:0x60000]}")
        rsp = r.req(b"\x31\x01\xFF\x00" + struct.pack(">II", 0x10000, 0x10000), timeout=3.0)
        print(f"   next erase 0x10000 (unlocked) in the same session: {[hx(y) for y in rsp]}; param err {perr(h)}")
    except Exception as e:
        print(f"lock bit on 0x50000: EXCEPTION {type(e).__name__}: {str(e)[:400]}")


CHECKS = {"D1": D1, "D2": D2, "D3": D3, "D4": D4, "D6": D6}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default=None)
    a = ap.parse_args()
    for k, fn in CHECKS.items():
        if a.only and k not in a.only.split(","):
            continue
        print(f"== {k}", flush=True)
        try:
            fn()
        except Exception as e:
            print(f"{k} EXCEPTION {type(e).__name__}: {str(e)[:400]}")
        sys.stdout.flush()
