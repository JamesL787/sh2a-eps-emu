"""Step 3c: CLEAR_MEMORY gate 0xFFF8A85D bit1 on the real app code (bit forced in RAM, pinned each 0.1 ms)."""
from ccp_emu import *
import eps_ccp_flash as C
import probe_harness as P
h = P.new(IMG, probes={})
h.run_for(8.0)
c = Raw(h); c.connect(); c.unlock(1); c.unlock(0x40)
c.set_mta(0x10000); print("MTA0", hex(c.mta0()))
v0 = h.ram(0xFFF8A85D, 1)[0]
def pin():
    h.b.cpu.write(0xFFF8A85D, 1, h.b.cpu.read(0xFFF8A85D, 1) | 0x02)
c.ctr += 1; f = bytes([0x10, c.ctr, 0, 1, 0, 0, 0, 0]); c.tp.send(CRO, f)
rep = None; t_end = h.now() + 0.05
while h.now() < t_end and rep is None:
    pin(); r = c.tp.recv(1e-4)
    if r and r[1][2] == c.ctr: rep = r[1]
print(f"0xFFF8A85D was {v0:#04x}; with bit1 forced: CLEAR_MEMORY -> {rep and rep.hex(' ')}")
# client refusal path
cc = C.Ccp(transport(h), log=None)
pin(); print("client reads", cc.short_up(C.RAM_PWR, 1).hex())
h.run_for(0.5); print("after 0.5 s unforced, 0xFFF8A85D =", h.ram(0xFFF8A85D, 1).hex(), "flash untouched", h.code_flash() == open(IMG,'rb').read())
