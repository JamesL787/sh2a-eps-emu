"""Step 1b: data-flash reads over app CCP vs the emulator's live data flash, and when the app's NVM is busy."""
from ccp_emu import *
eep = open(M.DEFAULT_EEPROM, 'rb').read()
h = make_harness(t_settle=0.0)
f = h.b.m.fcu
# NVM activity profile: fraction of 1 ms samples with FENTRYR != 0 (EEPROM P/E mode: CPU reads give FSTATR0, not data)
busy = []; t = 0
while h.now() < 20.0:
    h.run_for(1e-3); busy.append((round(h.now(), 3), f.fentry))
segs = []; cur = None
for t, v in busy:
    if v and cur is None: cur = t
    if not v and cur is not None: segs.append((cur, t)); cur = None
print(f"EEPROM P/E-mode intervals in the first 20 s (1 ms samples): {len(segs)}")
for a, b in segs[:20]: print(f"   {a:7.3f}-{b:7.3f} s ({(b - a) * 1e3:.0f} ms)")
print(f"   last interval ends {segs[-1][1] if segs else None}")
c = Raw(h); c.connect()
for pss in (1, 2):
    for a in (0x0, 0x800, 0x6000, 0x7000, 0x7800):
        d = c.seq_read(0x80100000 + a, 0x100)
        live = h.data_flash()
        print(f"  pass {pss} t={h.now():6.2f} {0x80100000 + a:#x}+0x100: ==live {d == live[a:a+0x100]}  ==file {d == eep[a:a+0x100]}")
