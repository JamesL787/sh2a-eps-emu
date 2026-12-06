import sys
sys.argv=[sys.argv[0],"0.0"]
exec(open(__import__("os").path.join(__import__("os").path.dirname(__import__("os").path.abspath(__file__)), "mz_app.py")).read().split("b.run(10**15")[0])
b.run(10**15, int(0.5*F))
car=open(__import__("paths").env_path("SH2A_SRAM_DUMP", "the car RAM dump (64 KiB)"),"rb").read()
C=lambda a,n: int.from_bytes(car[a-0xFFF80000:a-0xFFF80000+n],"big")
E=lambda a,n: b.cpu.read(a,n)
rows=[("504C mode (need 1..4)",0xFFF8504C,1),("504D",0xFFF8504D,1),("504E",0xFFF8504E,1),("A014 (bit15 clear=valid)",0xFFF8A014,2),
("A5F4 Vbatt/256 (0xA00..0x1000)",0xFFF8A5F4,2),("87D30 +4 (bit16 ready)",0xFFF87D30,4),("A0C2 CRZ_CTRL b0&7 (need 1/2)",0xFFF8A0C2,1),
("A0AA LKAS_REQ raw",0xFFF8A0AA,2),("A85D bit2",0xFFF8A85D,1),("A168 (need 0)",0xFFF8A168,1),("A13E word (need>=20)",0xFFF8A13E,2),
("5008 (need 0 for active)",0xFFF85008,1),("5009 (1->suspend)",0xFFF85009,1),("5C10 mode (need 1)",0xFFF85C10,1),("5C48 (need 1)",0xFFF85C48,1),
("5C14 (need !=1)",0xFFF85C14,1),("5C36 word",0xFFF85C36,2),("5C4C (need !=1)",0xFFF85C4C,1),("5C50 (need !=1)",0xFFF85C50,1),
("5C61 flags (need 0)",0xFFF85C61,1),("81056 fault+0x16 &0x18",0xFFF81056,2),("SM state/sub/trk/blk",0xFFF85BFC,4)]
for nm,a,n in rows: print("%-34s car=%#-10x emu=%#x" % (nm, C(a,n), E(a,n)))
