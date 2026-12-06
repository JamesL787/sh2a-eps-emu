"""
Step 5: interruption campaign against the real KJ01 boot code (emulator).

Every scenario starts from stock with the application running, runs EpsFlasher (stock -> patched) and injects one
fault: a power cut at an emulated instant (harness schedule_power_cycle), CAN frame loss / corruption, a tester
stall past S3, a wrong key, or a tester crash. Then it records what the ECU runs at the next power-on and with
what content, and re-runs the flasher from scratch (allow_resume=True) to see whether the target is reached.
An application running with content that is neither the source nor the target image is CRITICAL.

  python3 campaign.py --driver real|stub [--subset small|full] [--jobs N] [--flasher orig|patched] [--only NAME]
"""
import argparse
import concurrent.futures as cf
import json
import os
import random
import sys
import time
import traceback

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402

DIFF = [(0x10000, 0x20000), (0x30000, 0x40000), (0x50000, 0x60000)]
DF_WINDOW_ERR = "data-flash command is in progress"


class TesterCrash(Exception):
    pass


class FaultTr(C.EmuTransport):
    """EmuTransport with send-side faults. fault = dict(kind=drop|corrupt|stall|crash|resume_cut, at=frame index or
    'first FF00', ...)."""

    def __init__(self, h, fault=None):
        super().__init__(h)
        self.fault = fault or {}
        self.n = 0
        self.fired = False

    def recv(self, timeout_s):
        f = self.fault
        while True:
            r = super().recv(timeout_s)
            if r and f.get("kind") == "drop_rx" and not self.fired and bytes(r[1][:len(f["match"])]) == f["match"]:
                f["seen"] = f.get("seen", 0) + 1
                if f["seen"] - 1 == f["nth"]:
                    self.fired = True
                    continue
            return r

    def send(self, arb_id, data):
        data = bytearray(data)
        f = self.fault
        k = f.get("kind")
        hit = (not self.fired) and ((isinstance(f.get("at"), int) and self.n == f["at"]) or
                                    (f.get("at") == "first FF00" and bytes(data[:6]) == b"\x10\x0C\x31\x01\xFF\x00"))
        self.n += 1
        if hit:
            self.fired = True
            if k == "drop":
                return
            if k == "corrupt":
                data[f.get("byte", 3)] ^= f.get("mask", 0x01)
            if k == "stall":
                self.h.run_for(f["s"])
            if k == "crash":
                raise TesterCrash(f"tester crashed at frame {self.n - 1}")
        super().send(arb_id, bytes(data))
        if hit and k == "resume_cut":
            self.h.schedule_power_cycle(self.h.now() + f["dt"], off_s=0.2)


def classify(img, src, tgt):
    out = []
    for a, b in DIFF:
        x = img[a:b]
        out.append("S" if x == src[a:b] else "T" if x == tgt[a:b] else "E" if x == b"\xff" * (b - a) else "M")
    return "".join(out)


def who_runs(h, settle=1.2):
    """'app' if the application's cyclic frames appear, else ask the boot. Also F188 text."""
    from probe import Raw
    n0 = len(h.tx_log)
    t0 = h.now()
    h.run_for(settle)
    ids = {i for t, i, d in h.tx_log[n0:] if t > t0 + 0.2}
    r = Raw(h)
    f = r.final(b"\x22\xF1\x88", timeout=0.3)
    d = r.final(b"\x22\xD1\x00", timeout=0.3)
    pn = bytes(f[3:18]).decode("latin1") if f and f[:3] == b"\x62\xF1\x88" else (f.hex() if f else None)
    state = "app" if (0x241 in ids or 0x240 in ids) else "boot" if pn and pn.startswith("KJ01") else "none"
    return state, pn, (d.hex() if d else None), sorted(hex(i) for i in ids)


def snapshot(h, src, tgt):
    img = h.code_flash()
    df = h.data_flash()
    return {"blocks": classify(img, src, tgt), "writ": df[0x6008:0x600C] == b"Writ",
            "w5FFFE": img[0x5FFFE:0x60000].hex(), "wC000": img[0xC000:0xC002].hex(),
            "indet": [(hex(a), hex(b)) for a, b in h.rom.indeterminate_ranges()] if hasattr(h.rom, "indeterminate_ranges") else None}


def patched_flasher():
    """The retry fix is in container/eps_uds_flash.py now; "orig" and "patched" run the same flasher."""
    return C.U


def run_flasher(h, tr, src, tgt, drv, allow_resume, flasher_mod, recovered=False):
    log = []
    f = flasher_mod.EpsFlasher(tr, log_sink=log.append, allow_test_driver=True)
    err = None
    try:
        f.flash(C.app_vbf(src, tgt), drv, src, src, allow_resume=allow_resume, recovered=recovered,
                guard_driver_vbf=C.variant_vbf("flashdrv_guard"))
        f.check_after(f"KSD5-3210X-{C.TARGET_PN}-00", wait_s=5.0)
    except Exception as e:
        err = f"{type(e).__name__}: {str(e)[:300]}"
    return err, log


def scenario(sc, driver="real", flasher="orig", timing="typ"):
    t_wall = time.time()
    U = C.U
    if flasher == "patched":
        U = patched_flasher()
    src, tgt = C.stock(), C.patched()
    drv = C.stub_vbf() if driver == "stub" else C.real_driver_vbf()
    kw = {"timing": timing, "indeterminate": sc.get("policy", "strict")}
    if driver == "real":
        kw["lock_bits"] = C.lock_bits("unlocked")
    res = {"name": sc["name"], "policy": sc.get("policy"), "driver": driver, "flasher": flasher}
    try:
        if sc.get("construct"):
            h, info = sc["construct"](src, tgt, driver, kw)
            res["constructed"] = info
            err1 = None
        else:
            h = C.harness(src, stub=(driver == "stub"), **kw)
            h.run_for(1.5)
            if sc.get("cut") is not None:
                h.schedule_power_cycle(sc["cut"], off_s=0.2)
            if sc.get("key") == "wrong":
                sec = C.V.use_image(src)
                sec.key = (lambda k: lambda s: bytes(b ^ 0x5A for b in k(s)))(type(sec).key.__get__(sec))
            tr = FaultTr(h, sc.get("fault"))
            try:
                err1, log1 = run_flasher(h, tr, src, tgt, drv, sc.get("resume", False), U)
            finally:
                if sc.get("key") == "wrong":
                    del sec.key
            res["first_run_error"] = err1
            res["first_run_ok"] = err1 is None and h.code_flash() == tgt
            if err1 and DF_WINDOW_ERR in err1:
                # power cut inside a data-flash command: not modelled; continue with explicit what-if outcomes
                res["df_indeterminate"] = True
                return res
            if sc.get("then_crash_restart") is not None:
                h.run_for(sc["then_crash_restart"])
        # power-on state
        if h.b is None:
            h.power_cycle(off_s=0.0, why="campaign: ensure powered")
        res["after_cut"] = snapshot(h, src, tgt)
        st, pn, d100, ids = who_runs(h)
        res["runs"], res["F188"], res["D100"] = st, pn, d100
        blocks = res["after_cut"]["blocks"]
        res["CRITICAL"] = st == "app" and blocks not in ("SSS", "TTT")
        # recovery: re-run the flasher from scratch
        if h.code_flash() == tgt and not res["after_cut"]["writ"] and st == "app":
            res["recovery"] = "not needed: target running"
            res["final_ok"] = True
        else:
            if st == "none":
                res["recover_window"] = _window_entry(h)
            tr2 = C.EmuTransport(h)
            err2, log2 = run_flasher(h, tr2, src, tgt, drv, True, U)
            res["recovery_error"] = err2
            res["final_ok"] = (h.code_flash() == tgt) and not C.writ(h)
            if res["final_ok"]:
                st2, pn2, _, _ = who_runs(h, settle=0.5)
                res["final_runs"] = (st2, pn2)
                res["final_ok"] = st2 == "app" and pn2 == f"KSD5-3210X-{C.TARGET_PN}-00"
        res["boot_block_touched"] = h.rom.boot_block_touched
        res["events"] = [e for e in h.events if e[1] in ("ABORT", "indeterminate", "WDT_RESET", "STOP")][:12]
    except Exception as e:
        res["exception"] = f"{type(e).__name__}: {str(e)[:400]}"
        res["tb"] = traceback.format_exc()[-1500:]
    res["wall_s"] = round(time.time() - t_wall, 1)
    return res


def _window_entry(h):
    """Power-cycle and spam 02 10 02 every 1 ms (EpsFlasher's recover() does the same on the real bus)."""
    import mazda_flash_harness as M
    r, dt = M.enter_via_window(h, h.transport(), period=1e-3, max_s=1.0)
    return (r is not None, round(dt * 1e3, 2))


# ------------------------------------------------------------------------------------------------ scenario list
def constructed_half_erased_guard(src, tgt, driver, kw):
    """Double fault, constructed: guard block erase interrupted with the first half erased and 0x5FFFE still
    reading B7C8 (possible on hardware: erase is not atomic), then 'Writ' lost in a later FF00's data-flash
    erase window. The emulator's 'keep'/'erased' policies cannot produce this partial state, so it is built."""
    img = bytearray(src)
    img[0x50000:0x58000] = b"\xff" * 0x8000
    eep = bytearray(open(C.DATAFLASH, "rb").read())
    eep[0x6000:0x6800] = b"\xff" * 0x800
    # companion=False: the harness learns the companion IC's answers by a scratch boot of each new image, and that
    # scratch boot does not finish on this damaged image (observed: > 15 min wall without output).
    h = C.harness(bytes(img), stub=(driver == "stub"), eeprom=bytes(eep), companion=False, **kw)
    return h, "code: stock with 0x50000-0x57FFF erased, 0x5FFFE=B7C8; data flash 0x6000-0x67FF erased (no Writ)"


def scenarios(tl, subset):
    R = tl["requests"]
    reqs = [(t, s) for t, k, s in R if k == "REQ"]
    rsps = [(t, s) for t, k, s in R if k == "RSP"]

    def req_t(prefix, n=0):
        return [t for t, s in reqs if s.startswith(prefix)][n]

    def rsp_after(t0, prefix):
        return next(t for t, s in rsps if t > t0 and s.startswith(prefix))

    df = tl["df_ops"]
    dferase = [t for t, op, a in df if op == "erase"]
    dfprog = [t for t, op, a in df if op.startswith("program")]
    ff00 = [req_t("31 01 FF 00", k) for k in range(3)]
    blk34 = [req_t("34 00 44 00 0%d" % d) for d in (1, 3, 5)]
    t37 = [t for t, s in reqs if s == "37"][1:]
    t0304, t1101 = req_t("31 01 03 04"), req_t("11 01")
    S = []

    def add(name, cut, policies=("keep",), **kw):
        for p in policies:
            S.append(dict(name=name + ("" if len(policies) == 1 else f" [{p}]"), cut=round(cut, 6), policy=p, **kw))

    P3 = ("erased", "keep", "zero")
    add("during app 10 02 hand-off", req_t("10 02") + 0.08)
    add("driver download", req_t("34 00 44 FF") + 0.1)
    add("pre-flight FF01", req_t("31 01 FF 01 00 03") + 0.3)
    add("before first erase (FF00#1 sent)", ff00[0] - 0.0003)
    add("FF00#1 Writ program (data flash)", dfprog[0] + 0.0001)
    add("FF00#1 after Writ, before code erase", dfprog[0] + 0.0012)
    add("during erase 0x50000 (guard)", ff00[0] + 0.2, P3)
    add("between erases (FF00#2 sent, before flag erase)", dferase[1] - 0.0005)
    add("FF00#2 flag-block erase (data flash)", dferase[1] + 0.03)
    add("FF00#2 Writ-less window (flag erased, Writ not yet programmed)", (dferase[1] + 0.0701 + dfprog[1]) / 2)
    add("during erase 0x10000", ff00[1] + 0.25, P3)
    add("FF00#3 Writ-less window", (dferase[2] + 0.0701 + dfprog[2]) / 2)
    add("during erase 0x30000", ff00[2] + 0.25, P3)
    for i, b in enumerate((0x10000, 0x30000, 0x50000)):
        mid36 = [t for t, s in reqs if s.startswith("36 ") and blk34[i] < t < t37[i]]
        tm = mid36[len(mid36) // 2]
        r = rsp_after(tm, "76")
        add(f"mid-download 0x{b:05X}, 36 reception", tm + 0.06)
        add(f"mid-download 0x{b:05X}, page program", r - 0.004, P3)
    last36 = [t for t, s in reqs if s.startswith("36 ") and blk34[2] < t < t37[2]][-1]
    add("last 36 of 0x50000, last pages programming", rsp_after(last36, "76") - 0.0015, P3)
    add("after last 36 response, 37 on the bus", t37[2] + 0.0001)
    add("post-verify FF01", req_t("31 01 FF 01 00 03", 1) + 0.3)
    add("before 0304 (all verified)", t0304 - 0.0003)
    add("0304 flag-block erase (data flash)", dferase[3] + 0.03)
    add("0304 after flag erase, before response", dferase[3] + 0.0705)
    add("before 11 01", t1101 - 0.0003)            # lands in 0304's final data-flash blank check (what-if covers it)
    add("11 01 on the bus, not yet processed", t1101 + 0.0001)
    add("just after 51 01", t1101 + 0.004)
    # non-power faults
    S.append(dict(name="CAN frame lost (CF of a 36, block 0x30000)", fault=dict(kind="drop", at=None, after_t=blk34[1] + 2.0)))
    S.append(dict(name="CAN frame corrupted (data byte of a 36 CF, block 0x10000)", fault=dict(kind="corrupt", at=None, after_t=blk34[0] + 3.0, byte=4)))
    S.append(dict(name="tester stall 6 s mid-download (S3 expiry)", fault=dict(kind="stall", at=None, after_t=blk34[0] + 1.0, s=6.0)))
    S.append(dict(name="wrong key", key="wrong"))
    S.append(dict(name="lost 76 response (block 0x10000, 20th 36)", fault=dict(kind="drop_rx", match=bytes([2, 0x76]), nth=21)))
    S.append(dict(name="lost 77 response (block 0x30000)", fault=dict(kind="drop_rx", match=bytes([3, 0x77]), nth=2)))
    S.append(dict(name="tester crash mid-download, restart after 1 s", fault=dict(kind="crash", at=None, after_t=blk34[1] + 1.0), then_crash_restart=1.0))
    S.append(dict(name="tester crash mid-download, restart after 8 s (S3 expired)", fault=dict(kind="crash", at=None, after_t=blk34[1] + 1.0), then_crash_restart=8.0))
    S.append(dict(name="double fault: guard erase cut [keep] then resume cut in resume FF00#1 Writ-less window",
                  cut=round(ff00[0] + 0.2, 6), policy="keep", double=True))
    S.append(dict(name="constructed: half-erased guard with 0x5FFFE intact, no Writ", construct=constructed_half_erased_guard))
    if subset == "small":
        keep = {"before first erase (FF00#1 sent)", "FF00#2 Writ-less window (flag erased, Writ not yet programmed)",
                "mid-download 0x10000, page program [zero]", "mid-download 0x30000, 36 reception",
                "before 0304 (all verified)", "before 11 01", "during erase 0x50000 (guard) [erased]",
                "CAN frame lost (CF of a 36, block 0x30000)"}
        S = [s for s in S if s["name"] in keep]
    return S


def _frame_index_for(tl_frames_t, after_t):
    return next(i for i, (t, b0) in enumerate(tl_frames_t) if t >= after_t)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--driver", choices=("stub", "real"), default="real")
    ap.add_argument("--subset", choices=("small", "full"), default="full")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--flasher", choices=("orig", "patched"), default="orig")
    ap.add_argument("--timing", default="typ")
    ap.add_argument("--only", default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    tl = json.load(open(os.path.join(C.WORK, f"timeline_{a.driver}_typ.json")))
    S = scenarios(tl, a.subset)
    # frame-indexed faults: map emulated time -> frame index with a reference run's send times
    fr_t = tl.get("frame_t")
    if fr_t is None:
        fr_t = frame_times(a.driver)
        tl["frame_t"] = fr_t
        json.dump(tl, open(os.path.join(C.WORK, f"timeline_{a.driver}_typ.json"), "w"))
    for s in S:
        f = s.get("fault")
        if f and f.get("at") is None and "after_t" in f:
            i = _frame_index_for(fr_t, f["after_t"])
            if f["kind"] in ("drop", "corrupt"):     # make it a consecutive frame (first byte 0x2x)
                while fr_t[i][1] >> 4 != 2:
                    i += 1
            f["at"] = i
        if s.get("double"):
            s["fault2"] = True
    if a.only:
        S = [s for s in S if a.only in s["name"]]
    out = a.out or os.path.join(C.WORK, f"campaign_{a.driver}_{a.flasher}_{a.subset}.json")
    results = []
    with cf.ProcessPoolExecutor(max_workers=a.jobs) as ex:
        futs = {ex.submit(run_one, s, a.driver, a.flasher, a.timing): s for s in S}
        for fu in cf.as_completed(futs):
            r = fu.result()
            results.append(r)
            print(summary_line(r), flush=True)
            json.dump(results, open(out, "w"), indent=1, default=str)
    order = [s["name"] for s in S]
    results.sort(key=lambda r: order.index(r["name"]) if r["name"] in order else 999)
    json.dump(results, open(out, "w"), indent=1, default=str)
    print("\n== summary (in flash order)")
    bad = 0
    for r in results:
        print(summary_line(r))
        if r.get("CRITICAL") or r.get("exception") or (not r.get("final_ok") and not r.get("df_indeterminate")):
            bad += 1
    print(f"{len(results)} scenarios, {bad} not OK (critical / exception / target not reached); written {out}")
    return 1 if bad else 0


def run_one(s, driver, flasher, timing):
    s = dict(s)
    if s.pop("fault2", False):
        return double_fault(s, driver, flasher, timing)
    if s.get("fault") and s["fault"]["kind"] in ("drop", "corrupt", "stall", "crash"):
        s["fault"] = {k: v for k, v in s["fault"].items() if k != "after_t"}
    return scenario(s, driver, flasher, timing)


def double_fault(s, driver, flasher, timing):
    """First session: power cut during the guard erase. Resume session: power cut right after the flag-block erase
    of the resume's FF00#1 (Writ was set by the first session, so this FF00 erases the flag block first)."""
    src, tgt = C.stock(), C.patched()
    drv = C.stub_vbf() if driver == "stub" else C.real_driver_vbf()
    kw = {"timing": timing, "indeterminate": s["policy"]}
    if driver == "real":
        kw["lock_bits"] = C.lock_bits("unlocked")
    res = {"name": s["name"], "policy": s["policy"], "driver": driver, "flasher": flasher}
    t_wall = time.time()
    try:
        h = C.harness(src, stub=(driver == "stub"), **kw)
        h.run_for(1.5)
        h.schedule_power_cycle(s["cut"], off_s=0.2)
        err1, _ = run_flasher(h, FaultTr(h), src, tgt, drv, False, C.U)
        res["first_run_error"] = err1
        h.run_for(0.5)
        res["after_cut1"] = snapshot(h, src, tgt)
        tr = FaultTr(h, dict(kind="resume_cut", at="first FF00", dt=0.0745))
        err2, _ = run_flasher(h, tr, src, tgt, drv, True, C.U)
        res["second_run_error"] = err2
        if err2 and DF_WINDOW_ERR in err2:
            res["df_indeterminate"] = True
            return res
        res["after_cut"] = snapshot(h, src, tgt)
        st, pn, d100, ids = who_runs(h)
        res["runs"], res["F188"], res["D100"] = st, pn, d100
        res["CRITICAL"] = st == "app" and res["after_cut"]["blocks"] not in ("SSS", "TTT")
        err3, _ = run_flasher(h, C.EmuTransport(h), src, tgt, drv, True, C.U)
        res["recovery_error"] = err3
        res["final_ok"] = h.code_flash() == tgt and not C.writ(h)
    except Exception as e:
        res["exception"] = f"{type(e).__name__}: {str(e)[:400]}"
        res["tb"] = traceback.format_exc()[-1500:]
    res["wall_s"] = round(time.time() - t_wall, 1)
    return res


def frame_times(driver):
    """Send time and first byte of every frame the flasher sends in an undisturbed reference run."""
    src, tgt = C.stock(), C.patched()
    drv = C.stub_vbf() if driver == "stub" else C.real_driver_vbf()
    kw = {} if driver == "stub" else {"lock_bits": C.lock_bits("unlocked")}
    h = C.harness(src, stub=(driver == "stub"), **kw)
    h.run_for(1.5)
    out = []

    class T(C.EmuTransport):
        def send(self, arb_id, data):
            out.append((round(h.now(), 6), data[0]))
            super().send(arb_id, data)
    C.U.EpsFlasher(T(h), log_sink=None, allow_test_driver=True).flash(C.app_vbf(src, tgt), drv, src, src)
    return out


def summary_line(r):
    ac = r.get("after_cut") or {}
    s = f"{r['name'][:70]:70s} "
    if r.get("exception"):
        return s + "EXCEPTION " + r["exception"][:200]
    if r.get("df_indeterminate"):
        return s + "cut inside a data-flash command: not modelled (see what-if)"
    s += (f"err1={(r.get('first_run_error') or r.get('second_run_error') or '-')[:48]:48s} "
          f"blocks={ac.get('blocks')} Writ={int(bool(ac.get('writ')))} 5FFFE={ac.get('w5FFFE')} runs={r.get('runs')} "
          f"{'CRITICAL ' if r.get('CRITICAL') else ''}recovered={r.get('final_ok')}"
          f"{' (' + r['recovery_error'][:80] + ')' if r.get('recovery_error') else ''}")
    return s


if __name__ == "__main__":
    sys.exit(main())
