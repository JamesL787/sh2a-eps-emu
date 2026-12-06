#!/usr/bin/env python3
"""
Build flashdrv.bin + flashdrv.lst from flashdrv.s.
  python3 build.py            -> default policy (refuses 0x8000-0xBFFF too)
The checksum long at +0x20 is set so that the sum of all big-endian longs of the blob is 0 mod 2^32.
The listing's disassembly column comes from sh2asm.disasm1 run on the final bytes (not from the source),
so a reviewer can compare it with the source column and with a disassembly of their own image.
"""
import os, struct, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sh2asm import Assembler, disasm1

BASE = 0xFFF80000
MAXSIZE = 0x800
CKSUM_OFF = 0x20


def build(src_path=os.path.join(HERE, 'flashdrv.s')):
    a = Assembler()
    blob = bytearray(a.assemble(open(src_path).read()))
    assert a.org == BASE, hex(a.org)
    assert len(blob) <= MAXSIZE, f'blob {len(blob):#x} > {MAXSIZE:#x}'
    assert len(blob) % 4 == 0
    assert a.syms['cksum_field'] - BASE == CKSUM_OFF
    assert blob[CKSUM_OFF:CKSUM_OFF + 4] == b'\0\0\0\0'
    s = sum(struct.unpack(f'>{len(blob) // 4}I', blob)) & 0xFFFFFFFF
    struct.pack_into('>I', blob, CKSUM_OFF, (-s) & 0xFFFFFFFF)
    assert sum(struct.unpack(f'>{len(blob) // 4}I', blob)) & 0xFFFFFFFF == 0
    return bytes(blob), a


def listing(blob, a):
    mem = lambda addr, n: int.from_bytes(blob[addr - BASE:addr - BASE + n], 'big')
    out = [f'; flashdrv.lst  base {BASE:#010x}  size {len(blob):#x} ({len(blob)} bytes)',
           '; addr      bytes      disassembly (from bytes)                         | source line', '']
    for start, data, kind, ln, raw in a.recs:
        if start == BASE + CKSUM_OFF:
            data = blob[CKSUM_OFF:CKSUM_OFF + 4]
        if kind == 'code':
            w = int.from_bytes(data, 'big')
            t, _ = disasm1(w, start, mem)
            out.append(f'{start:08X}  {data.hex().upper():<9}  {t:<48} | {ln:4d}: {raw.strip()}')
        elif kind == 'data':
            out.append(f'{start:08X}  {data.hex().upper():<9}  {"(data)":<48} | {ln:4d}: {raw.strip()}')
        elif data:
            out.append(f'{start:08X}  {data.hex().upper():<9}  {"(pad)":<48} | {ln:4d}: {raw.strip()}')
    out.append('')
    out.append('; symbols')
    for k, v in sorted(a.syms.items(), key=lambda kv: (kv[1], kv[0])):
        if BASE <= v <= BASE + len(blob): out.append(f';   {v:08X}  {k}')
    return '\n'.join(out) + '\n'


if __name__ == '__main__':
    blob, a = build()
    open(os.path.join(HERE, 'flashdrv.bin'), 'wb').write(blob)
    open(os.path.join(HERE, 'flashdrv.lst'), 'w').write(listing(blob, a))
    print(f'flashdrv.bin {len(blob):#x} bytes, checksum {blob[CKSUM_OFF:CKSUM_OFF+4].hex()}')
