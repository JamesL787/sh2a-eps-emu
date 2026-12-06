"""
Step 7: CCP_ROUTE.md kernel quirks on the real kernel (strict emulator), and the client's guards through its public API.
Kernel entered by the race (nothing erased), then raw CROs.
"""
import json

from ccp_emu import IMG, M, transport, Raw, target
import probe_harness as P
import eps_ccp_flash as C

stock = open(IMG, 'rb').read()
dst = target('neutral')
out = {}


def enter_kernel(**kw):
  h = P.new(IMG, probes={}, **kw)
  h.run_for(8.0)
  C.Flasher(transport(h), stock, dst, stock, C.Options(race_entry=True, race_only=True), log=None).run()
  return h, Raw(h)


h, c = enter_kernel()
ex = c.x([0x17, 0, 0, 0, 0, 0, 0, 0])
gs = c.x([0x12, 0, 0x40])
out['kernel_id'] = dict(exchange_id=ex.hex(' '), get_seed_pgm=gs.hex(' '), version=c.x([0x1B, 0, 2, 1]).hex(' '))
out['kernel_fcu_status_FFFFA900'] = c.short_up(0xFFFFA900, 1).hex()
d = c.seq_read(0x80100000, 0x40)
out['kernel_dflash_read_eq_live'] = d == h.data_flash()[:0x40]


def ev_since(n):
  return [e for e in h.rom.events[n:] if e[1] in ('erase_start', 'erase_done', 'program_done')]


# Q1 CLEAR_MEMORY ignores size: 0x20000 with size 0x30000 (would reach 0x4FFFF if honoured)
n = len(h.rom.events)
c.set_mta(0x20000)
r = c.x([0x10, 0, 0, 3, 0, 0], timeout=2.0)
cf = h.code_flash()
out['Q1_clear_memory_size_ignored'] = dict(reply=r and r.hex(' '), events=ev_since(n), mta0_after=hex(c.mta0()),
                                           blk_20000_blank=set(cf[0x20000:0x30000]) == {0xFF},
                                           blk_30000_unchanged=cf[0x30000:0x40000] == stock[0x30000:0x40000])

# Q2 BUILD_CHKSUM 128-byte strides, MTA0 not moved, stops past 0x5FFEF
def chk(a, size):
  c.set_mta(a)
  r = c.x([0x0E, 0, *size.to_bytes(4, 'big')], timeout=1.0)
  return (r[4] << 8) | r[5], c.mta0()


img = h.code_flash()
s1, m1 = chk(0x30000, 1)
s2, m2 = chk(0x30000, 0x81)
s3, _ = chk(0x5FF80, 0x1000)
out['Q2_chksum'] = dict(size1=hex(s1), want128=hex(sum(img[0x30000:0x30080]) & 0xFFFF), mta0_after=hex(m1),
                        size0x81=hex(s2), want256=hex(sum(img[0x30000:0x30100]) & 0xFFFF),
                        from_5FF80_size_0x1000=hex(s3), want_to_5FFFF_only=hex(sum(img[0x5FF80:0x60000]) & 0xFFFF))


def prog(addr, data, step=6):
  c.set_mta(addr)
  for o in range(0, len(data), step):
    ch = data[o:o + step]
    r = c.x([0x22, 0, *ch]) if len(ch) == 6 else c.x([0x18, 0, len(ch), *ch])
    if r is None or r[1]:
      return r
  return r


def buf():
  return int.from_bytes(c.short_up(0xFFF87100, 2), 'big'), hex(int.from_bytes(c.short_up(0xFFF87104, 4), 'big'))


pat = bytes((i * 7 + 3) & 0xFF for i in range(256))
# Q3a partial page flushed early by a byte for another page (padded with FF)
n = len(h.rom.events)
prog(0x20000, pat[:126])
b_before = buf()
prog(0x20100, pat[:6])
cf = h.code_flash()
out['Q3a_partial_page_flush'] = dict(buffer_after_126=b_before, events=ev_since(n), buffer_after=buf(),
                                     page_20000_first126_ok=cf[0x20000:0x2007E] == pat[:126],
                                     page_20000_rest_ff=set(cf[0x2007E:0x20100]) == {0xFF})
# Q3b a resent PROGRAM_6 (lost-reply retry without MTA0 check) completes the page early and spills into the next page
n = len(h.rom.events)
prog(0x20200, pat[:252])
c.x([0x22, 0, *pat[246:252]])                     # the "resend"
cf = h.code_flash()
out['Q3b_resend'] = dict(events=ev_since(n), buffer_after=buf(), mta0=hex(c.mta0()),
                         page_20200_tail=cf[0x202F8:0x20300].hex(), intended_tail=pat[248:256].hex())
# Q3c exactly 256 bytes, in order: programmed once, buffer empty, page alias left in RAM_PAGE
n = len(h.rom.events)
r = prog(0x20400, pat)
cf = h.code_flash()
out['Q3c_exact_page'] = dict(reply=r and r.hex(' '), events=ev_since(n), buffer_after=buf(), page_ok=cf[0x20400:0x20500] == pat)
# Q4 PROGRAM into an already programmed page: strict model refuses (hardware undefined); [read] MTA0 += n on failure
n = len(h.rom.events)
try:
  r = prog(0x20400, pat[:6])
  out['Q4_reprogram'] = dict(reply=r and r.hex(' '), mta0=hex(c.mta0()), buffer=buf(), events=ev_since(n))
except M.HarnessStop as e:
  out['Q4_reprogram'] = f'not executable on the strict model: {str(e)[:160]}'
out['boot_block_touched'] = h.rom.boot_block_touched

# Q5 kernel has no address check: CLEAR_MEMORY at MTA0 0x6000 reaches the boot block (fresh kernel)
h2, c2 = enter_kernel()
c2.set_mta(0x6000)
try:
  r = c2.x([0x10, 0, 0, 0, 0, 1], timeout=1.0)
  out['Q5_kernel_erase_0x6000'] = f'reply {r and r.hex(" ")}, boot_block_touched={h2.rom.boot_block_touched}'
except M.BootBlockTouched as e:
  out['Q5_kernel_erase_0x6000'] = f'kernel accepted it: BootBlockTouched ({str(e)[:120]})'

# Q6 client guards, public API, against a live kernel: nothing may reach the bus
h3, c3 = enter_kernel()
tp = transport(h3)
g = C.GuardedTransport(tp)
cc = C.Ccp(g, log=None)
res = {}
n_rx = len(h3.rx_log)
for name, fn in [
  ('erase 0xA000 via Flasher._erase', lambda: C.Flasher(g, stock, dst, stock, log=None)._erase(0xA000)),
  ('program page 0xB000 via Flasher._program_page', lambda: C.Flasher(g, stock, dst, stock, log=None)._program_page(0xB000)),
  ('raw CLEAR_MEMORY after SET_MTA 0x6000 (with read-back)', lambda: (cc.set_mta(0x6000), cc.read_mta0(),
                                                                      g.send(C.CRO_ID, bytes([0x10, 0x55, 0, 1, 0, 0, 0, 0])))),
  ('PROGRAM_6 after SET_MTA 0x8000', lambda: (cc.set_mta(0x8000), g.send(C.CRO_ID, bytes([0x22, 0x56, 1, 2, 3, 4, 5, 6])))),
  ('DNLOAD', lambda: g.send(C.CRO_ID, bytes([0x03, 0x57, 5, 1, 2, 3, 4, 5]))),
  ('Flasher with a target that differs at 0x9000', lambda: C.Flasher(g, stock, stock[:0x9000] + b'\x00' + stock[0x9001:],
                                                                     stock, log=None)),
]:
  before = len(h3.rx_log)
  try:
    fn()
    res[name] = 'NOT REFUSED'
  except (C.GuardError, C.RefuseError) as e:
    sent = [f[2].hex(' ') for f in h3.rx_log[before:]]
    res[name] = f'refused ({type(e).__name__}); frames sent during the attempt: {sent}'
out['Q6_client_guards'] = res
out['Q6_boot_block_touched'] = h3.rom.boot_block_touched
out['Q6_flash_unchanged'] = h3.code_flash() == stock
print(json.dumps(out, indent=1, default=str))
json.dump(out, open('step7_quirks.json', 'w'), indent=1, default=str)
