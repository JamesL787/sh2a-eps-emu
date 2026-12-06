"""Step 3b: hand-over race (CCP_ROUTE.md section 6 step 7) on the real code, through the client."""
import sys, time, json
from ccp_emu import *
import probe_harness as P
import eps_ccp_flash as C
delay = float(sys.argv[1]) if len(sys.argv) > 1 else C.RACE_DELAY
C.RACE_DELAY = delay
stock = open(IMG, 'rb').read(); dst = target('neutral')
PR = {k: v for k, v in P.PROBES.items() if v in ('k_entry', 'k_erase', 'app_handover', 'k_dispatch')}
h = P.new(IMG, probes=PR, quiet_probes=())
h.run_for(8.0)
tp = transport(h); rec = C.RecordingTransport(tp)
L = []
fl = C.Flasher(rec, stock, dst, stock, C.Options(race_entry=True, race_only=True), log=L.append)
err = None
try: fl.run()
except Exception as e: err = f'{type(e).__name__}: {e}'
out = dict(delay=delay, err=err, entered_by=fl.rep.entered_kernel_by, erased=fl.rep.erased,
           erase_events=[e for e in h.rom.events if e[1].startswith('erase')], k_entry=h.first('k_entry'),
           k_erase=h.first('k_erase'), loud=[(t, n, hex(r4)) for t, n, r4, r5 in h.hit_regs], log=L[-4:])
# after the race: kernel alive? EXCHANGE_ID + BUILD_CHKSUM of 0x10000 against stock
cc = C.Ccp(C.GuardedTransport(tp), log=None)
try:
    cc.test(); ex = cc.exchange_id(); s = cc.chksum(0x10000, 0x10000)
    out['kernel_after'] = dict(ex=ex, chk_10000=hex(s), want=hex(C.byte_sum(stock, 0x10000, 0x10000)))
except Exception as e:
    out['kernel_after'] = f'{type(e).__name__}: {e}'
out['flash_unchanged'] = h.code_flash() == stock
tl = [(round(t, 4), d, hex(i), f.hex(' ')) for d, t, i, f in rec.frames[-8:]]
out['last_frames'] = tl
print(json.dumps(out, indent=1, default=str))
