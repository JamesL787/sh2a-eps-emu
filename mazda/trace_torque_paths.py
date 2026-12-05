# DIAGNOSTIC: masked-hw-DTC run; which path writes 0xFFF85038 (clear 0x48720 vs compute 0x4A708) per 0.5 s, and callers.
#   T_REQ=6.5 python3 mazda/trace_torque_paths.py 7.5
import sys, os, collections
SECS=float(sys.argv[1]); sys.argv=[sys.argv[0],sys.argv[1],"300","80"]
g={"__name__":"lib","__file__":os.path.join(os.path.dirname(os.path.abspath(__file__)),"mz_drive.py")}
exec(open(g["__file__"]).read(), g); b,m,F,c=g["b"],g["m"],g["F"],g["c"]
P=(0x48720,0x4A708); hits=collections.Counter(); callers=collections.Counter(); r7=collections.Counter()
def on(bb,pc):
    if pc==0x4B5EE: bb.cpu.s.r[13]=0
    elif pc in P:
        t=bb.m.now()/F; hits[(pc,int(t*2)/2)]+=1; callers[(pc,hex(bb.cpu.s.pr))]+=1
        if pc==0x4A708 and t>6.0: r7[bb.cpu.s.r[7]&0xFFFF]+=1
    else: g["inject"](bb,pc)
b.stops=[0x2618C,0x261A8,0x261CC,0x4B5EE]+list(P)
b.run(10**15,int(SECS*F),on_stop=on)
for k in sorted(hits): print("path %#x t=%.1f hits %d"%(k[0],k[1],hits[k]))
print("callers",dict(callers)); print("R7 at 0x4A708 after 6s",dict(r7))
print("st",b.cpu.read(0xFFF85BFC,1),"5C12",b.cpu.read(0xFFF85C12,1))
