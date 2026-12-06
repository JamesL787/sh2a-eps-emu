"""Step 7: does the client's frame firewall stop CLEAR_MEMORY after an aliased SET_MTA (CAL locked)? Real app code."""
from ccp_emu import *
import probe_harness as P
import eps_ccp_flash as C
h = P.new(IMG, probes={k: v for k, v in P.PROBES.items() if v in ('k_entry', 'k_erase')}, quiet_probes=())
h.run_for(8.0)
g = C.GuardedTransport(transport(h)); cc = C.Ccp(g, log=None)
cc.connect(); cc.unlock(0x40)            # PGM only, CAL stays locked (the alias trap)
cc.set_mta(0x10000); rb = cc.read_mta0()
print(f"SET_MTA 0x10000 with CAL locked -> read back {rb:#x}; guard mta0={g.mta0:#x} verified={g.verified:#x}")
try:
    cc.ctr += 1; g.send(C.CRO_ID, bytes([C.CLEAR_MEMORY, cc.ctr, 0, 1, 0, 0, 0, 0]))
    print("GUARD LET CLEAR_MEMORY THROUGH")
    h.run_for(0.7)
    print("kernel entered at", h.first('k_entry'), "erase at", [hex(r4) for t, n, r4, r5 in h.hit_regs if n == 'k_erase'],
          "erase events", [e for e in h.rom.events if e[1].startswith('erase')])
except C.GuardError as e:
    print("guard refused:", e)
