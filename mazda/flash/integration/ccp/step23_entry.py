"""Steps 2+3: seed/key, power-status gate, CLEAR_MEMORY hand-over observed on the real code (emulator)."""
import sys, time
from ccp_emu import *
import probe_harness as P
import eps_ccp_flash as C
t0w = time.time()
img = open(IMG, 'rb').read()
h = P.new(IMG)
S = P.Sampler(h, step=0.1e-3, ram_watch=(0xFFF8A85C, 0xFFF8A85D, 0xFFF8A88E))
print("== power-status word 0xFFF8A85C over the first 8 s")
S.step = 1e-3
S.run(8.0)
for a in (0xFFF8A85C, 0xFFF8A85D):
    print(f"   {a:#x}: " + ", ".join(f"{t:.3f}:{v:#04x}" for t, v in S.ram[a][:12]))
print(f"   relay_closed (model) = {h.b.power.relay_closed() if h.b.power else None}; PIG = {h.b.power.volts():.2f} V")
L = lambda s: print("   ", s)
c = Raw(h, log=L)
print("== step 2: seed/key")
c.connect()
C.use_image(open(IMG, "rb").read())
r = c.x([0x12, 0, 0x01]); print(f"   CAL seed status {r[3]}, seed {r[4:8].hex()}, key {C.ccp_key(r[4:8]).hex()}")
bad = c.x([0x13, 0, 0, 0, 0, 0]); print(f"   wrong key -> err {bad[1]:#x}")
r2 = c.x([0x12, 0, 0x01]); print(f"   seed after wrong key {r2[4:8].hex()} (changed: {r2[4:8] != r[4:8]})")
u = c.x([0x13, 0, *C.ccp_key(r2[4:8])]); print(f"   UNLOCK CAL -> err {u[1]:#x} mask {u[3]:#x}")
r3 = c.x([0x12, 0, 0x01]); print(f"   GET_SEED CAL again -> status {r3[3]}")
r = c.x([0x12, 0, 0x40]); u = c.x([0x13, 0, *C.ccp_key(r[4:8])]); print(f"   UNLOCK PGM -> err {u[1]:#x} mask {u[3]:#x}")
print(f"   RAM 0xFFF8029D = {h.ram(0xFFF8029D, 1).hex()}  0xFFF84C5A = {h.ram(0xFFF84C5A, 2).hex()}")
# client path, fresh session: Ccp.unlock
cc = C.Ccp(transport(h), log=None); cc.connect()
print(f"   client Ccp.unlock(0x01) -> {cc.unlock(0x01)}, unlock(0x40) -> {cc.unlock(0x40)}")
print("== step 3: CLEAR_MEMORY gate")
pw = c.short_up(0xFFF8A85C, 4); print(f"   0xFFF8A85C..5F = {pw.hex()}")
c.set_mta(0x10000); print(f"   MTA0 read back {c.mta0():#x}")
r = c.x([0x10, 0, 0, 1, 0, 0], timeout=0.1)
print(f"   CLEAR_MEMORY with relay state above -> {r and r.hex(' ')}")
print(f"   wall {time.time()-t0w:.1f}s")
