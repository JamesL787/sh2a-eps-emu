# DIAGNOSTIC: masked-hw-DTC run (as diag_mask_hw_dtcs.py) + write watch on the LKAS torque chain.
#   CAM_LKAS=3 (default) sends 0x485. T_REQ=6.5 python3 mazda/trace_lkas_torque.py 7.5
import sys, os, collections
SECS=float(sys.argv[1]); sys.argv=[sys.argv[0],sys.argv[1],"300","80"]
g={"__name__":"lib","__file__":os.path.join(os.path.dirname(os.path.abspath(__file__)),"mz_drive.py")}
exec(open(g["__file__"]).read(), g); b,m,F,c,be=g["b"],g["m"],g["F"],g["c"],g["be"]
def on(bb,pc):
    if pc==0x4B5EE: bb.cpu.s.r[13]=0
    else: g["inject"](bb,pc)
b.stops=[0x2618C,0x261A8,0x261CC,0x4B5EE]
W=[(0xFFF85038,0xFFF8503A)]   # sh2a core keeps one watch range
for lo,hi in W: b.cpu.wwatch(lo,hi,2000000)
rd=lambda a,n=1: b.cpu.read(a,n); prev=None
s16=lambda v: v-0x10000 if v&0x8000 else v
for i in range(1,int(SECS/0.01)+1):
    b.run(10**15,int(i*0.01*F),on_stop=on)
    row=(rd(0xFFF85BFC),rd(0xFFF8A0BE),rd(0xFFF8A1C4),rd(0xFFF85051),rd(0xFFF85052,2)//128*128,s16(rd(0xFFF85062,2))//100*100,s16(rd(0xFFF85038,2))//50*50,s16(rd(0xFFF8A19A,2))//50*50,rd(0xFFF8A19F))
    if row!=prev: print("t=%.2f st=%d A0BE(cam)=%d A1C4(en)=%d ramp=%d gain~%d req5062~%d 5038~%d A19A~%d A19F(neutral)=%d"%((i*0.01,)+row)); prev=row
cnt=collections.Counter()
for e in b.cpu.wwatch_log(): cnt[(hex(e[0]),hex(e[1]))]+=1
for k,v in sorted(cnt.items()): print("write",k,v)
print("RAM 0xFFF85000..60:", bytes(rd(a) for a in range(0xFFF85000,0xFFF85060)).hex())
