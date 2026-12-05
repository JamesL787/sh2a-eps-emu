import sys
sys.argv=[sys.argv[0],"0.0"]
exec(open(__import__("os").path.join(__import__("os").path.dirname(__import__("os").path.abspath(__file__)), "mz_app.py")).read().split("b.run(10**15")[0])
b.cpu.wwatch(0xFFF85BFC, 0xFFF85BFD, 100000)
prev=None
for k in range(1,81):
    b.run(10**15, int(k*0.005*F))
    rd=lambda a,n=1: b.cpu.read(a,n)
    row=(rd(0xFFF85BFC),rd(0xFFF85BFD),rd(0xFFF85BFE),rd(0xFFF85BFF),hex(rd(0xFFF85C61)),rd(0xFFF85C10),rd(0xFFF8504C),rd(0xFFF8504D),rd(0xFFF8504E),rd(0xFFF8A0C2),rd(0xFFF85009))
    if row!=prev: print("t=%.3f st,sub,trk,blk=%s flags61=%s m10=%s 504C/D/E=%s,%s,%s A0C2=%s 5009=%s"%((k*0.005,row[:4])+row[4:])); prev=row
seq=[]
for pc,a,n,v in b.cpu.wwatch_log():
    if not seq or seq[-1][1]!=v: seq.append((hex(pc),v))
print("state writes", seq[:30])
