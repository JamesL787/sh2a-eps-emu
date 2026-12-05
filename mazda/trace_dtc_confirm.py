import sys
sys.argv=[sys.argv[0],"0.0"]
exec(open(__import__("os").path.join(__import__("os").path.dirname(__import__("os").path.abspath(__file__)), "mz_app.py")).read().split("b.run(10**15")[0])
b.stops=[0x11FAA]; seen={}
def on(bb,pc):
    r11=bb.cpu.s.r[11]
    if r11 not in seen: seen[r11]=(m.now()/F, bytes(bb.cpu.read(r11+k,1) for k in range(0x18)).hex())
b.run(10**15, int(0.3*F), on_stop=on)
for r,(t,h) in sorted(seen.items(), key=lambda x:x[1][0]):
    w=int(h[24:28],16); print("rec %#x t=%.3f grp/bit=%#06x -> byte %d bit %d  rec=%s" % (r,t,w,(w>>4)-1,w&15,h))
