"""
Step 1 / 4: EpsFlasher over the emulator harness, real KJ01 boot code.
  python3 step1_flash.py --dir patch   [--driver stub|real] [--timing typ|max]   stock -> patched
  python3 step1_flash.py --dir restore ...                                        patched -> stock
Exit 0 only if every requirement holds.
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", choices=("patch", "restore"), default="patch")
    ap.add_argument("--driver", choices=("stub", "real"), default="stub")
    ap.add_argument("--timing", default="typ")
    ap.add_argument("--src-img", help="start from this image instead of stock/patched (e.g. a flashed dump)")
    ap.add_argument("--src-df", help="start with this data flash (e.g. the one left by the previous flash)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--frames", action="store_true")
    ap.add_argument("--lock-bits", default=None, help="harness lock_bits (real driver only), e.g. 'unlocked'")
    a = ap.parse_args(argv)
    st, pa = C.stock(), C.patched()
    src, dst = (st, pa) if a.dir == "patch" else (pa, st)
    if a.src_img:
        src = open(a.src_img, "rb").read()
    want = C.PATCHED_SHA if a.dir == "patch" else C.STOCK_SHA
    out = a.out or os.path.join(C.WORK, f"{a.dir}_{a.driver}_{a.timing}")
    os.makedirs(out, exist_ok=True)
    drv = C.stub_vbf() if a.driver == "stub" else C.real_driver_vbf()
    kw = {}
    if a.lock_bits is not None:
        kw["lock_bits"] = C.lock_bits(a.lock_bits)
    t0 = time.time()
    if a.src_df:
        kw["eeprom"] = open(a.src_df, "rb").read()
    h = C.harness(src, stub=(a.driver == "stub"), timing=a.timing, **kw)
    df0 = h.data_flash()
    log = []
    ok = True
    err = None
    try:
        f, tr = C.flash(h, src, dst, drv, log=log.append, frames=a.frames)
        f.check_after(f"KSD5-3210X-{C.TARGET_PN if a.dir == 'patch' else C.stock()[0x37F17:0x37F18].decode()}-00", wait_s=10.0)
    except Exception as e:  # report, then fail
        err = f"{type(e).__name__}: {e}"
        ok = False
    cf = h.code_flash()
    df = h.data_flash()
    h.dump_code_flash(os.path.join(out, "code_flash.bin"))
    h.dump_data_flash(os.path.join(out, "data_flash.bin"))
    open(os.path.join(out, "flasher.log"), "w").write("\n".join(log) + "\n")
    changed = C.blocks_changed(src, cf)
    expect_changed = [e for e in C.V.MEM_TABLE if src[e[0]:e[1]] != dst[e[0]:e[1]]]
    res = {
        "error": err,
        "code_flash_sha256": C.sha(cf),
        "sha_ok": C.sha(cf) == want,
        "boot_block_touched": h.rom.boot_block_touched,
        "writ_after": df[0x6008:0x6010].hex(),
        "writ_cleared": df[0x6008:0x600C] != b"Writ",
        "data_flash_changed_ranges": _ranges(df0, df),
        "blocks_changed": [(hex(x), hex(y)) for x, y in changed],
        "blocks_expected": [(hex(x), hex(y)) for x, y in expect_changed],
        "emulated_s": round(h.now(), 3),
        "wall_s": round(time.time() - t0, 1),
        "events": [e for e in h.events if e[1] not in ("companion",)][-30:],
        "rom_errors": list(getattr(h.rom, "errors", []))[:20],
        "stub_calls": len(h.stub_calls),
    }
    ok = ok and res["sha_ok"] and not res["boot_block_touched"] and res["writ_cleared"] and \
        [tuple(x) for x in res["blocks_changed"]] == [tuple(x) for x in res["blocks_expected"]]
    res["PASS"] = ok
    json.dump(res, open(os.path.join(out, "result.json"), "w"), indent=1, default=str)
    for l in log:
        if "==" in l or "NEGATIVE" in l or "ABORT" in l:
            print(l)
    print(json.dumps({k: v for k, v in res.items() if k != "events"}, indent=1, default=str))
    print("events:", *res["events"], sep="\n  ")
    return 0 if ok else 1


def _ranges(a, b):
    out, i = [], 0
    while i < len(a):
        if a[i] != b[i]:
            j = i
            while j < len(a) and a[j] != b[j]:
                j += 1
            out.append((hex(i), hex(j), a[i:j][:16].hex(), b[i:j][:16].hex()))
            i = j
        else:
            i += 1
    return out


if __name__ == "__main__":
    sys.exit(main())
