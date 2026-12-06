#!/usr/bin/env python3
"""
Build the flash driver and its named variants from flashdrv.s.
  python3 build.py            -> every variant in VARIANTS: <name>.bin + <name>.lst, plus SHA256SUMS
  python3 build.py NAME ...   -> only those
The checksum long at +0x20 is set so that the sum of all big-endian longs of the blob is 0 mod 2^32.
The listing's disassembly column comes from sh2asm.disasm1 run on the final bytes (not from the source),
so a reviewer can compare it with the source column and with a disassembly of their own image.

Variants come from build-time defines only (one source, one assembler run each). flashdrv.s uses
`.if EXPR` / `.elif EXPR` / `.else` / `.endif` (EXPR is a Python expression over the defines); lines that are
switched off become empty lines, so listing line numbers always match flashdrv.s.

  flashdrv            production: GUARD=0 DIAG=0
  flashdrv_guard      GUARD=1: init also erases block 0x50000 (validity word 0x5FFFE) and blank-checks it, for a
                      resume whose marker words read valid over damaged content (the flasher decides; DESIGN.md 12)
  flashdrv_diag_sK    DIAG=K (1..7): init returns 0 right after init stage K and does nothing else; erase and write
                      refuse every address (policy window empty: 0x2002, no FCU access). For first contact: the
                      first variant whose 31 01 0301 gets NRC 0x22 names the failing stage (DESIGN.md 12)
"""
import hashlib, os, struct, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sh2asm import Assembler, disasm1

BASE = 0xFFF80000
MAXSIZE = 0x800
CKSUM_OFF = 0x20

DIAG_STAGES = {1: 'self checksum (0x1001)', 2: 'callback pointer (0x1002)', 3: 'FCU idle in read mode (0x3001)',
               4: 'RAM copy of tick_service / wdt_kick (0x1003, 0x1004)', 5: 'clock PBCDR /8 (0x1005)',
               6: 'CMT1 running (0x1006)', 7: 'ROM P/E entry AA01 and exit, no notification (0x3002, 0x3005-0x3008)'}
VARIANTS = {'flashdrv': dict(GUARD=0, DIAG=0, PIM=0), 'flashdrv_guard': dict(GUARD=1, DIAG=0, PIM=0)}
VARIANTS.update({f'flashdrv_diag_s{k}': dict(GUARD=0, DIAG=k, PIM=0) for k in DIAG_STAGES})
# product-MAT variants: stages 1-3, then the device name; 31 01 03 01 positive only if it is R5F72A0<PIM>
VARIANTS.update({f'flashdrv_diag_pim0{k}': dict(GUARD=0, DIAG=3, PIM=k) for k in (7, 8)})


def preprocess(text, defines):
    out, stack = [], []          # stack of [this_branch_on, any_branch_taken, parent_on]
    on = True
    for ln, raw in enumerate(text.splitlines(), 1):
        s = raw.split(';', 1)[0].strip()
        word, _, rest = s.partition(' ')
        w = word.lower()
        if w in ('.if', '.elif', '.else', '.endif'):
            if w == '.if':
                v = bool(eval(rest, {'__builtins__': {}}, dict(defines)))
                stack.append([v, v, on]); on = on and v
            elif not stack:
                raise SyntaxError(f'line {ln}: {w} without .if')
            elif w == '.elif':
                top = stack[-1]; v = (not top[1]) and bool(eval(rest, {'__builtins__': {}}, dict(defines)))
                top[0] = v; top[1] = top[1] or v; on = top[2] and v
            elif w == '.else':
                top = stack[-1]; v = not top[1]; top[0] = v; top[1] = True; on = top[2] and v
            else:
                on = stack.pop()[2]
            out.append('')
            continue
        out.append(raw if on else '')
    if stack:
        raise SyntaxError('unterminated .if')
    return '\n'.join(out) + '\n'


def build(name='flashdrv', src_path=os.path.join(HERE, 'flashdrv.s')):
    defines = VARIANTS[name]
    a = Assembler()
    a.syms.update(defines)                         # usable in expressions (e.g. the marker long)
    blob = bytearray(a.assemble(preprocess(open(src_path).read(), defines)))
    assert a.org == BASE, hex(a.org)
    assert len(blob) <= MAXSIZE, f'{name}: blob {len(blob):#x} > {MAXSIZE:#x}'
    assert len(blob) % 4 == 0
    assert a.syms['cksum_field'] - BASE == CKSUM_OFF
    assert blob[CKSUM_OFF:CKSUM_OFF + 4] == b'\0\0\0\0'
    s = sum(struct.unpack(f'>{len(blob) // 4}I', blob)) & 0xFFFFFFFF
    struct.pack_into('>I', blob, CKSUM_OFF, (-s) & 0xFFFFFFFF)
    assert sum(struct.unpack(f'>{len(blob) // 4}I', blob)) & 0xFFFFFFFF == 0
    return bytes(blob), a


def listing(blob, a, name='flashdrv'):
    mem = lambda addr, n: int.from_bytes(blob[addr - BASE:addr - BASE + n], 'big')
    d = VARIANTS[name]
    out = [f'; {name}.lst  base {BASE:#010x}  size {len(blob):#x} ({len(blob)} bytes)  defines '
           + ' '.join(f'{k}={v}' for k, v in d.items()) + f'  sha256 {hashlib.sha256(blob).hexdigest()}',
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
        if k in d: continue
        if BASE <= v <= BASE + len(blob): out.append(f';   {v:08X}  {k}')
    return '\n'.join(out) + '\n'


def main(names):
    sums = {}
    for name in names:
        blob, a = build(name)
        open(os.path.join(HERE, name + '.bin'), 'wb').write(blob)
        open(os.path.join(HERE, name + '.lst'), 'w').write(listing(blob, a, name))
        sums[name] = hashlib.sha256(blob).hexdigest()
        print(f'{name + ".bin":24s} {len(blob):#x} bytes  sha256 {sums[name]}')
    if set(names) == set(VARIANTS):
        open(os.path.join(HERE, 'SHA256SUMS'), 'w').write(''.join(f'{s}  {n}.bin\n' for n, s in sums.items()))


if __name__ == '__main__':
    main(sys.argv[1:] or list(VARIANTS))
