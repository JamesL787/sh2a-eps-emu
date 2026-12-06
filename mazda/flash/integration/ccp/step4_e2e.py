"""Step 4: eps_ccp_flash.Flasher end to end against the real app + real kernel in the strict emulator.
usage: step4_e2e.py neutral|plain [--timing typ|max] [--wdt 0.05]"""
import sys, time, argparse, hashlib, collections, json
from ccp_emu import *
import probe_harness as P
import eps_ccp_flash as C
ap = argparse.ArgumentParser(); ap.add_argument('which'); ap.add_argument('--timing', default='typ')
ap.add_argument('--wdt', type=float, default=0.05); ap.add_argument('--no-end-session', action='store_true'); ap.add_argument('--t0', type=float, default=8.0)
a = ap.parse_args()
stock = open(IMG, 'rb').read()
dst = target(a.which)
PR = {k: v for k, v in P.PROBES.items() if v in ('k_entry', 'k_erase', 'k_flush', 'rk_main', 'app_handover', 'k_dfl_erase_flashreq')}
t0w = time.time()
h = P.new(IMG, probes=PR, quiet_probes=('k_flush',), timing=a.timing, ext_wdt_timeout=a.wdt)
h.run_for(a.t0)
tp = transport(h)
rec = C.RecordingTransport(tp)
tag = f"{a.which}_{a.timing}_w{int(a.wdt*1000)}{'_noend' if a.no_end_session else ''}"
logf = open(f'step4_{tag}.log', 'w')
def log(s):
    print(f'[{h.now():9.4f}] {s}', file=logf, flush=True)
fl = C.Flasher(rec, stock, dst, stock, C.Options(end_session=not a.no_end_session), log=log)
t_start = h.now()
err = None
try:
    rep = fl.run()
except Exception as e:
    err = f'{type(e).__name__}: {e}'
    rep = fl.rep
t_end = h.now()
cf = h.code_flash()
cro = collections.Counter(f[3][0] for f in rec.frames if f[0] == '>')
res = dict(which=a.which, timing=a.timing, ext_wdt=a.wdt, error=err, done=rep.done, erased=[hex(x) for x in rep.erased],
           pages=rep.pages_programmed, emu_s=round(t_end - t_start, 3), cro_total=sum(cro.values()),
           cro={hex(k): v for k, v in sorted(cro.items())}, flash_eq_target=cf == dst,
           sha=hashlib.sha256(cf).hexdigest(), boot_block_touched=h.rom.boot_block_touched,
           harness_events=[e for e in h.events if e[1] not in ('power_on',)],
           rom_erase_events=[e for e in h.rom.events if e[1] in ('erase_start', 'erase_done', 'abort')],
           erase_counts={hex(k): v for k, v in h.rom.erase_count.items()},
           kernel_entry=h.first('k_entry'), flushes=h.count('k_flush'), dfl_flashreq_erase=h.first('k_dfl_erase_flashreq'),
           flashreq_after=h.data_flash()[0x7000:0x7008].hex(), wall_s=round(time.time() - t0w, 1))
print(json.dumps(res, indent=1)); json.dump(res, open(f'step4_{tag}.json', 'w'), indent=1)
h.dump_code_flash(f'work/result_{tag}.bin')
# leave the kernel: wait for any data-flash command, then power cycle; the app must come back
tw = h.now()
while h.b.m.fcu.busy_until is not None and h.now() - tw < 2.0: h.run_for(1e-3)
res['dflash_wait_before_power_off_s'] = round(h.now() - tw, 4)
h.power_cycle(why='end of session')
n0 = len(h.tx_log); h.run_for(3.0)
ids = collections.Counter(i for t, i, d in h.tx_log[n0:])
c = Raw(h); r = c.connect(); ex = c.x([0x17, 0, 0, 0, 0, 0, 0, 0])
res['after_reboot'] = dict(tx_ids={hex(k): v for k, v in ids.items()}, ccp_connect=r and r.hex(' '), exchange_id=ex and ex.hex(' '),
                           check=C.check_image(h.code_flash()))
res['wall_s_total'] = round(time.time() - t0w, 1)
print(json.dumps(res, indent=1))
json.dump(res, open(f'step4_{tag}.json', 'w'), indent=1)
