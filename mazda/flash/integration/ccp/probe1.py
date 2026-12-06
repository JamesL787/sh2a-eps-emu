import sys, time
from ccp_emu import M
t0=time.time()
h = M.FlashHarness()
tp = h.transport(rx_ids=(0x6B1,))
h.run_for(1.0)
print("t", h.now(), "wall", time.time()-t0)
def x(b):
    tp.send(0x6B0, bytes(b)); r = tp.recv(0.05); print(bytes(b).hex(' '), '->', r and r[1].hex(' '), f"{h.now():.4f}")
    return r
x([1,1,0x11,0x17,0,0,0,0])
x([0x1B,2,2,1,0,0,0,0])
x([0x17,3,0,0,0,0,0,0])
x([4,4,5,0,0,0,0,0]); x([4,5,1,0,0,0,0,0])
print("wall", time.time()-t0)
