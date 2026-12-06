"""Step 3: CLEAR_MEMORY -> kernel hand-over on the real code, traced at 0.1 ms."""
import sys, time, collections
from ccp_emu import *
import probe_harness as P
import eps_ccp_flash as C
T_CM = float(sys.argv[1]) if len(sys.argv) > 1 else 8.0
t0w = time.time()
h = P.new(IMG)
h.run_for(T_CM)
c = Raw(h); c.connect()
for m in (1, 0x40): c.unlock(m)
c.set_mta(0x10000); assert c.mta0() == 0x10000
S = P.Sampler(h, step=0.1e-3, ram_watch=(0xFFF8A85C, 0xFFF8A85D, 0xFFF8A88E, 0xFFF80000))
S.sample()
n_tx0 = len(h.tx_log); n_ev0 = len(h.rom.events)
pa5_before = len(S.pa5_edges)
# measure the pre-entry PA5 rhythm for 0.2 s
S.run(0.2)
t_send = h.now()
c.tp.send(CRO, bytes([0x10, 0x77, 0, 1, 0, 0, 0, 0]))
t_frame = h.rx_log[-1][0]
print(f"CLEAR_MEMORY sent at {t_send:.6f}, on the bus (complete) {t_frame:.6f}")
S.run(4.0)
dto = [(t, d) for t, i, d in h.tx_log[n_tx0:] if i == 0x6B1]
print("DTOs after CLEAR_MEMORY:", [(round(t - t_frame, 6), d.hex(' ')) for t, d in dto])
print("probe hits (first, relative to CLEAR_MEMORY on the bus, ms):")
for name in sorted(h.hits, key=lambda n: h.hits[n][0]):
    ts = [t for t in h.hits[name] if t >= t_frame]
    if ts: print(f"   {name:22s} first {1e3*(ts[0]-t_frame):9.3f}  count {h.count(name)}")
print("loud probe regs:", [(round(1e3*(t - t_frame), 3), n, hex(r4), hex(r5)) for t, n, r4, r5 in h.hit_regs if t >= t_frame][:30])
txids = collections.Counter(i for t, i, d in h.tx_log[n_tx0:] if t < t_frame)
txa = collections.defaultdict(list)
for t, i, d in h.tx_log[n_tx0:]:
    if t >= t_frame: txa[i].append(t)
print("TX before (0.2 s):", dict(txids))
print("TX after, per id: last time (ms after CM), count:", {hex(i): (round(1e3*(v[-1]-t_frame), 2), len(v)) for i, v in txa.items()})
print("FCU/ROM events:")
for e in h.rom.events[n_ev0:]: print("   ", (round(1e3*(e[0]-t_frame), 3),) + tuple(e[1:]))
print("FENTRYR changes (ms):", [(round(1e3*(t - t_frame), 3), hex(v)) for t, v in S.fentry if t >= t_frame - 0.05][:40])
for a, lst in S.ram.items():
    print(f"RAM {a:#x}:", [(round(1e3*(t - t_frame), 2), hex(v)) for t, v in lst if t >= t_frame - 0.01][:12])
# watchdogs
def gaps(ts, lo, hi, label):
    ts2 = [t for t in ts if lo <= t <= hi]
    if len(ts2) < 2: print(f"   {label}: <2 events in window"); return None
    g, at = P.max_gap(ts2)
    print(f"   {label}: {len(ts2)} events, max gap {g*1e3:.2f} ms ending at {1e3*(at + g - t_frame):.2f} ms")
    return g
print("watchdogs:")
ke = h.first('k_entry')
gaps(S.pa5_edges, t_frame - 0.2, t_frame, "PA5 edges, app before CM")
gaps(S.pa5_edges, t_frame, h.now(), "PA5 edges, whole window after CM")
gaps(S.wdt_reloads, t_frame, h.now(), "internal WDT reloads after CM")
if ke:
    gaps(S.pa5_edges + [ke], ke, h.now(), "PA5 edges from kernel entry")
print("harness events:", [e for e in h.events if e[0] >= t_frame - 0.01])
print(f"PA5 edge times around the hand-over (ms):", [round(1e3*(t - t_frame), 2) for t in S.pa5_edges if t_frame - 0.01 <= t <= t_frame + 0.15])
print(f"WDT period {h.b.m.wdt.period()/M.F*1e3:.1f} ms, WDTCR0 {h.b.m.wdt.cr0:#x}, pba_div {h.b.m.clock.pba_div}")
img = open(IMG, 'rb').read(); cf = h.code_flash()
print("flash changed blocks:", [hex(a) for a in range(0, 0x60000, 0x2000) if cf[a:a+0x2000] != img[a:a+0x2000]],
      "boot_block_touched", h.rom.boot_block_touched)
print("data flash 0x7000 (FlashReq):", h.data_flash()[0x7000:0x7010].hex())
print(f"wall {time.time()-t0w:.1f}s")
import pickle
pickle.dump(dict(pa5=S.pa5_edges, wdt=S.wdt_reloads, t_frame=t_frame, hits=dict(h.hits), fentry=S.fentry,
                 events=h.rom.events, tx=h.tx_log[n_tx0:]), open(f"step3_trace_{T_CM:g}.pkl", "wb"))
