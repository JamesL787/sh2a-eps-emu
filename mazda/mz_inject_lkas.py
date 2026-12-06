# usage: inj.py SECONDS REQ   -> op-format CAM_LKAS 0x243 @100 Hz from t=0.3 s; print decoded 0x241/0x240 timeline
import sys, collections
T, REQ = float(sys.argv[1]), int(sys.argv[2]); sys.argv = [sys.argv[0], "0.0"]
src = open(__import__("os").path.join(__import__("os").path.dirname(__import__("os").path.abspath(__file__)), "mz_app.py")).read().split("b.run(10**15")[0]
exec(src)
c = m.can[0]
def lkas(k, req):
    tmp = req + 2048; hi, lo, ctr = tmp >> 8, tmp & 0xFF, k % 16
    cs = (249 - ctr - hi - lo - 2) % 256
    return bytes([(ctr << 4) | hi, lo, 0, 0, 0x02, 0, 0, cs])
for k in range(int((T - 0.3) * 100)):
    c.rx_frames.append((int((0.3 + k * 0.01) * F), 0x243, False, False, lkas(k, REQ), "op"))
b.run(10**15, int(T * F))
print("pc %#x t=%.3f %s" % (b.cpu.s.pc, m.now() / F, getattr(b, "reason", None)))
print("rx stored", dict(c.rx_stored), "lost", dict(c.rx_lost), "unmatched", dict(c.rx_unmatched))
def be(d, start, n, signed=False):  # Motorola msb-start
    v = 0; bit = start
    for _ in range(n):
        v = (v << 1) | ((d[bit // 8] >> (bit % 8)) & 1)
        bit = bit - 1 if bit % 8 else bit + 15
    if signed and v >> (n - 1): v -= 1 << n
    return v
last = None
for t, mbx, h in c.tx_log:
    raw = bytes.fromhex(h); sid = (int.from_bytes(raw[:4], "big") >> 18) & 0x7FF; d = raw[6:14]
    if sid == 0x241:
        row = (be(d, 3, 12) - 2048, be(d, 39, 12) - 2048, be(d, 50, 1), be(d, 51, 1), be(d, 52, 1))
        if row != last: print("t=%.3f 0x241 LKAS_REQ=%d LKAS_EFF=%d BLOCK=%d HANDSOFF=%d TRACK=%d  raw=%s" % ((t / F,) + row + (d.hex(),))); last = row
