"""Boot-only probe (no CAN input, no stand-ins): boot CAR's chip image with its keyed donor EEPROM for MS virtual ms and
report: stop reason, watchdog refreshes, interrupt rates per vector (window 0.5 s .. end), CAN TX per (channel, ID) rate,
RAM copies of the variant key, ROM-write count (thr).
  python3 boot_probe.py CAR [--ms 1500] [--key KEY] [--out out/boot_CAR.json]
"""
import os, sys, json, struct, time, argparse, collections
import _env, paths  # noqa: F401
import family as FA
import periph, boot as bootmod
F = periph.F_SYS


def make(car, key=None, spi_qa=True):
    img, src = FA.chip(car)
    eep = FA.keyed_eeprom(car, key)
    periph.EEPROM_IMAGE = open(eep, "rb").read(); periph.EEPROM_ERASED_READ = 0xFF
    b = bootmod.Boot(img, spi_master=True)
    m = b.m; fam = FA.CARS[car][0]
    if fam == "thr": FA.setup_thr(b)
    else:
        m.ports.dynamic[("E", 0)] = periph.const_pin(1); m.ports.dynamic[("E", 4)] = periph.const_pin(1)   # as replay.py
    fr = m.sbi[0].master["data"]; fr[27] = (fr[27] + (0xFF - (sum(fr) & 0xFF))) & 0xFF                  # as replay.py
    if spi_qa:                                                                                          # as replay.py --spi-qa
        def on_frame(ms):
            if ms.get("frame_rx", 0) >= len(ms["data"]):
                d_ = ms["data"]; hi = ((d_[7] >> 4) + 1) % 15; ms["qa_n"] = ms.get("qa_n", 0) + 1
                d_[7] = (hi << 4) | (0x0F if ms["qa_n"] % 4 == 0 else 0)
            d_ = ms["data"]; d_[27] = (d_[27] + (0xFF - (sum(d_) & 0xFF))) & 0xFF
        m.sbi[0].master["on_frame"] = on_frame
    FA.setup_spi_gate(b, car)                                                                           # A220: PG2 request
    return b, img, src, eep


def can_id(mb):
    w = struct.unpack_from(">I", bytes(mb[0:4]))[0]
    return (w & 0x1FFFFFFF) if w & 0x80000000 else (w >> 18) & 0x7FF


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("car"); ap.add_argument("--ms", type=float, default=1500)
    ap.add_argument("--key"); ap.add_argument("--out"); ap.add_argument("--no-qa", action="store_true")
    a = ap.parse_args()
    car = a.car; key = a.key or FA.CARS[car][2]
    b, img, src, eep = make(car, key, not a.no_qa); m = b.m
    TX = []
    for k, ch in enumerate(m.can): ch.on_tx = (lambda t, j, mb, k=k: TX.append((t, k, j, can_id(mb))))
    t0w = time.time(); w0 = int(0.5 * F); irq0 = None; reason = None; marks = []
    end = int(a.ms * 1e-3 * F)
    while m.now() < end:
        r = b.run(10**12, min(end, m.now() + int(0.1 * F)))
        if irq0 is None and m.now() >= w0: irq0 = dict(m.intc.accepted); tw0 = m.now()
        marks.append((round(m.now() / F * 1e3), b.cpu.s.pc))
        if r != "virtual-time budget reached": reason = r; break
    t_end = m.now(); dt = (t_end - tw0) / F if irq0 is not None else None
    irq1 = dict(m.intc.accepted)
    rates = {str(v): round((irq1[v] - irq0.get(v, 0)) / dt, 1) for v in irq1} if dt else {}
    txr = collections.Counter((k, f"{i:#x}") for t, k, j, i in TX if irq0 is not None and t >= tw0)
    txrate = {f"can{k}:{i}": round(n / dt, 1) for (k, i), n in sorted(txr.items())} if dt else {}
    ram = bytes(b.cpu.read(0xFFF80000 + i, 1) for i in range(0x10000))
    kb = key.encode(); kloc = [hex(0xFFF80000 + i) for i in range(len(ram)) if ram[i:i + 5] == kb][:8]
    res = {"car": car, "img": img, "loader": src, "eeprom": eep, "key": key, "ms": a.ms, "stop": reason or "budget (ok)",
           "t_end_ms": round(t_end / F * 1e3, 1), "pc_end": hex(b.cpu.s.pc), "in_app": None,
           "wdt_refreshes": b.m.wdt.refreshes, "wdt_fired": b.m.wdt.fired,
           "irq_rate_hz": rates, "irq_total": {str(k): v for k, v in irq1.items()}, "tx_rate_hz": txrate,
           "key_in_ram": kloc, "wall_s": round(time.time() - t0w, 1)}
    if FA.CARS[car][0] == "thr": res["romw"] = FA.romw_count(b)
    out = a.out or paths.out(f"boot_{car}_{key}.json")
    os.makedirs(os.path.dirname(out), exist_ok=True); json.dump(res, open(out, "w"), indent=1)
    print(json.dumps(res))


if __name__ == "__main__":
    main()
