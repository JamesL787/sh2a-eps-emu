"""Chip-level stress (2026-11-18): run a logged window with the CPU slowed by SLOW/1024 (every instruction costs
cyc*(1+SLOW/1024), sh2a_core.c STRESS) from BOOT on, optionally plus BURN extra cycles per instruction in [LO,HI).
Reports, per 4 ms background pass (scheduler 0x44AAC, pacing spin 0x44C7A..0x44C8C): idle-spin min/p1, passes whose
period exceeds 4.05 ms, pass period max; fault bytes 0xFFF889EE / 8637E / 8638A / 86386 / 86387 (first nonzero);
app re-init (0x4DE88 hit after boot = reset); 801B2 per ms.
  python3 stress_run.py IMG SEG START DUR SLOW [BURN_LO BURN_HI BURN_CYC] OUT.pkl"""
import sys, os, pickle
import _env, paths  # noqa: F401
import replay, periph
F = periph.F_SYS
img, seg, st, du, slow = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]), int(sys.argv[5])
burn = tuple(int(x, 0) for x in sys.argv[6:9]) if len(sys.argv) > 7 else (0, 0, 0)
out = sys.argv[-1]
if os.environ.get("SPI_LEAD"): periph.SPI_LEAD = float(os.environ["SPI_LEAD"])      # placeholder partner timing override
if os.environ.get("SPI_TRAIL"): periph.SPI_TRAIL = float(os.environ["SPI_TRAIL"])
pa = replay.make_parser().parse_args([os.path.join(paths.DATA, f"{seg}.pkl"), "--start", st, "--dur", str(du), "--img", img, "--ke", "118.5",
                                      "--spi-qa", "--standin-supply", "--standin-angle", "--amap"])
b, m, can, tx, sens, d = replay.setup(pa, stops=[0x44AAC, 0x44C7A, 0x44C8C, 0x4DE88])
b.cpu.set_stress(slow, *burn)
if os.environ.get("SPTRACK"): b.cpu.sp_track(1)
W = {}; idle = []; per = []; reinit = []; trace = []; first_fault = None
FA = (0xFFF889EE, 0xFFF8637E, 0xFFF8638A, 0xFFF86386, 0xFFF86387)
def on_stop(bb, pc):
    t = m.now()
    if pc == 0x44C7A: W["w"] = t
    elif pc == 0x44C8C and "w" in W: idle.append((t - W.pop("w")) / F * 1e6)
    elif pc == 0x44AAC:
        if "p" in W: per.append((t - W["p"]) / F * 1e3)
        W["p"] = t
    elif pc == 0x4DE88: reinit.append(t / F)
    return True
end = int((pa.boot + du) * F); step = int(1e-3 * F); rd = b.cpu.read
while m.now() < end:
    r = b.run(10**12, min(end, m.now() + step), on_stop=on_stop)
    if r != "virtual-time budget reached": print("STOP", r); break
    u = rd(0xFFF801B2, 2); u = u - 65536 if u >= 32768 else u
    fb = tuple(rd(a, 1) for a in FA); trace.append((pa.tmap.log(m.now() / F), u) + fb)
    if first_fault is None and any(fb): first_fault = (round(pa.tmap.log(m.now() / F), 3), tuple(hex(x) for x in fb))
idle_s = sorted(idle[25:]) or [float("nan")]; per_s = per[25:] or [float("nan")]
spm = b.cpu.sp_min() if os.environ.get("SPTRACK") else (0, 0)
res = dict(sp_min=hex(spm[0]), sp_min_pc=hex(spm[1]), spi=(periph.SPI_LEAD, periph.SPI_TRAIL), img=os.path.basename(img), seg=seg, start=st, slow=slow, burn=burn, passes=len(per_s),
           idle_min=idle_s[0], idle_p1=idle_s[len(idle_s) // 100], over=sum(p > 4.05 for p in per_s), per_max=max(per_s),
           first_fault=first_fault, reinit=len(reinit), stop=b.reason, trace=trace, tx=len(tx))
pickle.dump(res, open(out, "wb"))
print("STRESS " + " ".join(f"{k}={v if not isinstance(v, float) else round(v, 1)}" for k, v in res.items() if k != "trace"), flush=True)
