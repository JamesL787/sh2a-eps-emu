"""
Constructed double-fault state: guard block 0x50000 half erased (0x50000-0x57FFF = FF) with 0x5FFFE still B7C8
and no "Writ". What does the real boot do with it, what does the application do, and does recover() + a full
reflash get out of it?
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu_common as C  # noqa: E402
import campaign as K  # noqa: E402

t0 = time.time()
src, tgt = C.stock(), C.patched()
h, info = K.constructed_half_erased_guard(src, tgt, "real", {"lock_bits": C.lock_bits("unlocked")})
print(info, flush=True)
n0 = len(h.tx_log)
h.run_for(1.0)
ev = [e for e in h.events if e[1] in ("reset", "WDT_RESET", "EXT_WDT_RESET", "STOP", "companion")]
ids = {}
for t, i, d in h.tx_log[n0:]:
    ids[i] = ids.get(i, 0) + 1
print(f"1 s after power-on: harness events {ev[:8]} (total {len(ev)}); EPS TX ids/counts {sorted((hex(k), v) for k, v in ids.items())}",
      flush=True)
from probe import Raw, hx  # noqa: E402
r = Raw(h)
print("22 F188 ->", hx(r.final(b"\x22\xF1\x88", timeout=0.3)), flush=True)
print(f"wall {time.time() - t0:.0f} s", flush=True)
tr = C.EmuTransport(h)
lines = []
ok = C.U.recover(tr, timeout_s=3.0, log_sink=lines.append)
print("recover():", ok, lines[-1] if lines else "", flush=True)
h.use_companion = True          # the target image boots normally after 11 01; learn its companion answers then
err, log = K.run_flasher(h, tr, src, tgt, C.real_driver_vbf(), True, C.U)
print("reflash:", err or "ok", "| sha == patched:", h.code_flash() == tgt, "| Writ:", C.writ(h),
      [l for l in log if "resume" in l][:3], flush=True)
print(f"wall {time.time() - t0:.0f} s")
