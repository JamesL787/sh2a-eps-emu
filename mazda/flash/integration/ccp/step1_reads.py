"""Step 1: CCP bring-up and reads against the real app in the emulator."""
import sys, time, traceback
from ccp_emu import *
img = open(IMG, 'rb').read()
eep = open(M.DEFAULT_EEPROM, 'rb').read()
t0 = time.time()
h = make_harness()
L = lambda s: print("   ", s)
c = Raw(h, log=L)
print("== basics"); c.connect(); c.x([0x1B, 0, 2, 1]); ex = c.x([0x17, 0, 0, 0, 0, 0, 0, 0])
idb = c.seq_read and None
c.log = None
idn = ex[3]; got = b''
while len(got) < idn: got += c.upload(min(5, idn - len(got)))
print(f"   id ({idn} bytes): {got!r}")
def cmp(name, a, n):
    t = h.now(); d = c.seq_read(a, n); dt = h.now() - t
    hits = {k: d == v for k, v in name.items()}
    print(f"   seq read {a:#x}+{n:#x} in {dt:.2f}s emu: " + ", ".join(f"{k}={v}" for k, v in hits.items()))
    return d
print("== sequential reads, CAL locked")
cmp({'img': img[0:0x1000]}, 0, 0x1000)
cmp({'img': img[0xFC00:0x10400], 'alias(5xxxx after 0x10000)': img[0xFC00:0x10000] + img[0x50000:0x50400]}, 0xFC00, 0x800)
for a in (0x10000, 0x2A000, 0x3F000):
    c.set_mta(a); m = c.mta0(); print(f"   SET_MTA {a:#x} -> MTA0 read back {m:#x}")
    cmp({'img': img[a:a + 0x400], 'alias': img[0x50000 | (a & 0xFFFF):(0x50000 | (a & 0xFFFF)) + 0x400]}, a, 0x400)
cmp({'img': img[0x4FF00:0x50100]}, 0x4FF00, 0x200)
print("== SHORT_UP of flash in 0x10000-0x3FFFF, CAL locked")
for a in (0x12340, 0x3ABC0):
    d = c.short_up(a, 4); print(f"   SHORT_UP {a:#x} -> {d.hex()} img {img[a:a+4].hex()} alias {img[0x50000|(a&0xFFFF):(0x50000|(a&0xFFFF))+4].hex()}")
print("== SET_MTA into 0x5FC00-0x5FDEF")
for a in (0x5FC00, 0x5FC04, 0x5FDEC):
    c.set_mta(a); m = c.mta0(); d = c.upload(4)
    print(f"   SET_MTA {a:#x} -> MTA0 {m:#x}; table word {img[a:a+4].hex()}; UPLOAD 4 -> {d.hex()}")
print("== CAL unlock then the same")
r1, r2 = c.unlock(0x01); print(f"   GET_SEED 01 -> {r1.hex(' ')}; UNLOCK -> {r2 and r2.hex(' ')}")
for a in (0x10000, 0x2A000, 0x5FC00):
    c.set_mta(a); m = c.mta0(); print(f"   SET_MTA {a:#x} (CAL unlocked) -> MTA0 {m:#x}")
cmp({'img': img[0x2A000:0x2A400]}, 0x2A000, 0x400)
print("== data flash 0x80100000 (app UPLOAD)")
for a in (0x80100000, 0x80106000, 0x80107000):
    try:
        d = cmp({'eep': eep[a - 0x80100000:a - 0x80100000 + 0x200]}, a, 0x200)
        if d != eep[a - 0x80100000:a - 0x80100000 + 0x200]:
            print("     got", d[:32].hex(), "eep", eep[a-0x80100000:a-0x80100000+32].hex())
    except Exception as e:
        print(f"   {a:#x}: {type(e).__name__}: {str(e)[:300]}")
print("== code flash 0x60000+")
for a in (0x5FFF0, 0x60000):
    try:
        d = c.seq_read(a, 0x20); print(f"   {a:#x}: {d.hex()}")
    except Exception as e:
        print(f"   {a:#x}: {type(e).__name__}: {str(e)[:300]}")
        break
print(f"emu t={h.now():.2f}s wall {time.time()-t0:.1f}s")
