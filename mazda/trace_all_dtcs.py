# DIAGNOSTIC: every DTC record that confirms (status 2, engine 0x11FAA) in an unmasked mz_drive run, with its
# detector (record +8), group/bit (record +0xC) and first time; then the fault struct 0xFFF81040 vs the 5C12 masks.
#   python3 mazda/trace_all_dtcs.py 3.0
import sys, os
SECS=float(sys.argv[1]); sys.argv=[sys.argv[0],sys.argv[1],"0","80"]
g={"__name__":"lib","__file__":os.path.join(os.path.dirname(os.path.abspath(__file__)),"mz_drive.py")}
exec(open(g["__file__"]).read(), g); b,m,F=g["b"],g["m"],g["F"]
img=b.img; seen={}
def on(bb,pc):
    if pc==0x11FAA:
        r=bb.cpu.s.r[11]
        if r not in seen:
            seen[r]=(bb.m.now()/F,int.from_bytes(img[r+8:r+12],"big"),int.from_bytes(img[r+12:r+14],"big"))
    else: g["inject"](bb,pc)
b.stops=[0x2618C,0x261A8,0x261CC,0x11FAA]
b.run(10**15,int(SECS*F),on_stop=on)
for r,(t,det,gb) in sorted(seen.items(),key=lambda x:x[1][0]):
    print("rec %#07x t=%.3f detector %#07x grp/bit %#06x -> byte %d bit %d"%(r,t,det,gb,(gb>>4)-1,gb&15))
rd=lambda o,n=1: b.cpu.read(0xFFF81040+o,n)
print("fault struct", bytes(rd(o) for o in range(0x18)).hex(), " 5C12 =", b.cpu.read(0xFFF85C12,1), " SM st =", b.cpu.read(0xFFF85BFC,1))
for o,n,mk in [(0,1,0xde),(2,1,0x5c),(3,1,0x12),(4,1,0x9e),(6,1,0xd1),(7,1,0xd0),(8,2,0x77b),(0xa,2,0x3ff),(0xd,1,0xff),(0xe,2,0x7ff),(0x12,2,0xf000),(0x14,2,0xfffe),(5,1,0x28),(0x10,2,0x7e)]:
    v=rd(o,n)
    if v&mk: print("  5C12 source +%#x = %#x & %#x -> %#x"%(o,v,mk,v&mk))
