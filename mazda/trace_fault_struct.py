import sys
sys.argv=[sys.argv[0],"0.0"]
exec(open(__import__("os").path.join(__import__("os").path.dirname(__import__("os").path.abspath(__file__)), "mz_app.py")).read().split("b.run(10**15")[0])
b.stops=[0x4B52E]; base=[]
def on(bb,pc):
    base.append(bb.cpu.s.r[4]); return False
b.run(10**15, int(float(T)*F) if (T:=0.3) else 0, on_stop=None)
b.run(10**15, int(0.31*F), on_stop=on)
R=base[0]; rd=lambda o,n=1: b.cpu.read(R+o,n)
print("fault struct at %#x" % R, bytes(rd(o) for o in range(0x18)).hex())
masks=[(0,1,0xde),(2,1,0x5c),(3,1,0x12),(4,1,0x84),(6,1,0xd1),(7,1,0xd0),(8,2,0x77b),(0xa,2,0x3ff),(0xd,1,0xff),(0xe,2,0x7ff),(0x12,2,0xf000),(0x14,2,0xfffe)]
for o,n,mk in masks:
    v=rd(o,n)
    if v&mk: print(" bit3 source: +%#x = %#x & %#x -> %#x" % (o,v,mk,v&mk))
