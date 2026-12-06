"""PROGRAM size 0 (end of session) in the real kernel: DTOs, PA5 gap, data-flash erase, under several ext-WDT timeouts."""
import sys, json
from ccp_emu import *
import probe_harness as P
import eps_ccp_flash as C
wdt = float(sys.argv[1]); timing = sys.argv[2] if len(sys.argv) > 2 else 'typ'
stock = open(IMG, 'rb').read(); dst = target('neutral')
PR = {k: v for k, v in P.PROBES.items() if v in ('k_entry', 'k_dfl_erase_flashreq')}
h = P.new(IMG, probes=PR, quiet_probes=(), ext_wdt_timeout=wdt, timing=timing)
h.run_for(8.0)
df0 = h.data_flash()
tp = transport(h)
fl = C.Flasher(tp, stock, dst, stock, C.Options(race_entry=True, race_only=True), log=None)
fl.run()
h.run_for(0.05)
df1 = h.data_flash()
S = P.Sampler(h, step=0.1e-3); S.sample()
c = Raw(h)
t0 = h.now(); n0 = len(h.tx_log)
c.ctr += 1; c.tp.send(CRO, bytes([0x18, c.ctr, 0, 0, 0, 0, 0, 0]))
out = dict(wdt=wdt, timing=timing)
try:
    S.run(0.5)
except Exception as e:
    out['exception'] = f'{type(e).__name__}: {str(e)[:200]}'
out['dtos_ms'] = [(round(1e3 * (t - t0), 3), d.hex(' ')) for t, i, d in h.tx_log[n0:] if i == 0x6B1]
g, at = P.max_gap(S.pa5_edges + [t0])
out['pa5_max_gap_ms'] = round(g * 1e3, 2) if g else None
out['pa5_gap_start_ms'] = round(1e3 * (at - t0), 2) if at else None
out['events'] = [e for e in h.events if e[0] >= t0]
out['fentry'] = [(round(1e3 * (t - t0), 3), hex(v)) for t, v in S.fentry]
out['dfl_cmds'] = [(round(1e3 * (h._t_base + x / M.F - t0), 3)) for x in h.b.m.fcu.cmd_t[-4:]] if h.b else None
try:
    df2 = h.data_flash()
    blocks = lambda a, b: [hex(k) for k in range(0, 0x8000, 0x800) if a[k:k + 0x800] != b[k:k + 0x800]]
    out['dflash_blocks_changed_by_app_flashreq'] = blocks(df0, df1)
    out['dflash_blocks_changed_by_program0'] = blocks(df1, df2)
    out['df_7000_before_cm'] = df0[0x7000:0x7010].hex(); out['df_7000_after_cm'] = df1[0x7000:0x7010].hex()
    out['df_7000_after_p0'] = df2[0x7000:0x7010].hex()
    out['block_7000_nonFF_bytes_before_cm'] = sum(1 for b in df0[0x7000:0x7800] if b != 0xFF)
    out['block_7000_nonFF_after_cm'] = sum(1 for b in df1[0x7000:0x7800] if b != 0xFF)
except Exception as e:
    out['dflash'] = str(e)
print(json.dumps(out, indent=1, default=str))
