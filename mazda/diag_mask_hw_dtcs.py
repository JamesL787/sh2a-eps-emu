# DIAGNOSTIC ONLY: masks the hardware-DTC LKAS flags (R13 at 0x4B5EE) to see the rest of the gate chain. usage: T_REQ=7 [MASK_5C12=1] diag_mask_hw_dtcs.py 9.0
# MASK_5C12=1 also clears the fault-summary byte 0xFFF85C12 (0x4B6F0) that forces 0x241 LKAS_EFF to neutral (0x22D86).
import sys
SECS=float(sys.argv[1]); sys.argv=[sys.argv[0],sys.argv[1],"300","80"]
g={"__name__":"lib","__file__":__import__("os").path.join(__import__("os").path.dirname(__import__("os").path.abspath(__file__)),"mz_drive.py")}
exec(open(g["__file__"]).read(), g); b,m,F,c,be=g["b"],g["m"],g["F"],g["c"],g["be"]
def on(bb,pc):
    if pc==0x4B5EE: bb.cpu.s.r[13]=0          # DIAGNOSTIC: hardware-DTC flags masked
    elif pc==0x4B6F0: bb.cpu.s.r[0]=0         # DIAGNOSTIC: fault summary 0xFFF85C12 masked
    else: g["inject"](bb,pc)
b.stops=[0x2618C,0x261A8,0x261CC,0x4B5EE]+([0x4B6F0] if __import__('os').environ.get('MASK_5C12')=='1' else [])
rd=lambda a,n=1: b.cpu.read(a,n); prev=None
for i in range(1,int(SECS/0.01)+1):
    b.run(10**15,int(i*0.01*F),on_stop=on)
    row=(rd(0xFFF85BFC),rd(0xFFF85BFE),rd(0xFFF85BFF),rd(0xFFF8504C),rd(0xFFF8A0C2),rd(0xFFF8A13E,2),rd(0xFFF8A168),rd(0xFFF85C10),rd(0xFFF85C48),rd(0xFFF85C5C,2),rd(0xFFF85008),rd(0xFFF85009),hex(rd(0xFFF8A85D)),rd(0xFFF8A168))
    key=row[:5]+row[6:9]+row[10:]+(row[5]//25,)
    if key!=prev: print("t=%.2f st=%d trk=%d blk=%d 504C=%d A0C2=%d spd=%d inv=%d mode=%d 5C48=%d 5C5C=%d 5008=%d 5009=%d A85D=%s A168=%d"%((i*0.01,)+row)); prev=key
last=None
for t,mbx,h in c.tx_log:
    raw=bytes.fromhex(h); sid=(int.from_bytes(raw[:4],"big")>>18)&0x7FF; d=raw[6:14]
    if sid==0x241:
        r=(be(d,3,12)-2048,be(d,39,12)-2048,be(d,50,1),be(d,52,1))
        if r!=last: print("t=%.3f 0x241 REQ=%d EFF=%d BLOCK=%d TRACK=%d"%((t/F,)+r)); last=r
