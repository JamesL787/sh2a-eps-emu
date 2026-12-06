#!/usr/bin/env python3
"""
Minimal SH-2 assembler + disassembler for the flash driver (big-endian, plain SH-2 subset only,
no SH-2A 32-bit forms, no FPU). Written for reviewability, not speed.

Source syntax (one statement per line, ';' starts a comment):
    label:                      a label (may share a line with a statement)
    .org  ADDR                  set the location counter (once, before any output)
    .equ  NAME, EXPR            constant
    .byte / .word / .long EXPR[, EXPR..]
    .align 2|4                  pad with 0x00 (data) -- see note below
    .space N, FILL
    mov.l  LABEL, rN            PC-relative literal load (LABEL must be a 4-aligned .long, forward, <= 1020 bytes)
    mov.w  LABEL, rN            PC-relative word load (LABEL must be a .word, forward, <= 510 bytes)
    other instructions in GNU-as like syntax: mov #imm,rN  mov.b r1,@r2  mov.l @(8,r4),r0  bt label ...

Policy enforced by the assembler (it refuses to assemble otherwise):
  * every delayed branch (bra, bsr, jsr, jmp, rts) must be followed by 'nop' (no live delay slots);
  * PC-relative literal loads must hit a label that is defined by .long (mov.l) or .word (mov.w);
  * immediates must fit their fields exactly (no silent truncation);
  * branch displacements must fit.
"""
import re, struct, sys

REG = {f'r{i}': i for i in range(16)}
REG['sp'] = 15

# ------------------------------------------------------------------------------------------- encoder tables
# name -> (format, base opcode)
#   fmt 'nm'  : 0bxxxx nnnn mmmm xxxx   operands "rm, rn"
#   fmt 'n'   : 0bxxxx nnnn xxxx xxxx   operand  "rn"
#   fmt 'm'   : 0bxxxx mmmm xxxx xxxx   operand  "rm" (encoded in the n slot)
#   fmt '0'   : no operands
NM = {
    'mov':     0x6003, 'mov.b@': None,
    'extu.b':  0x600C, 'extu.w': 0x600D, 'exts.b': 0x600E, 'exts.w': 0x600F,
    'add':     0x300C, 'sub': 0x3008,
    'cmp/eq':  0x3000, 'cmp/hs': 0x3002, 'cmp/ge': 0x3003, 'cmp/hi': 0x3006, 'cmp/gt': 0x3007,
    'tst':     0x2008, 'and': 0x2009, 'xor': 0x200A, 'or': 0x200B, 'not': 0x6007,
}
N1 = {
    'shll': 0x4000, 'shlr': 0x4001, 'shll2': 0x4008, 'shlr2': 0x4009, 'shll8': 0x4018, 'shlr8': 0x4019,
    'shll16': 0x4028, 'shlr16': 0x4029, 'dt': 0x4010, 'movt': 0x0029,
}
Z0 = {'nop': 0x0009, 'rts': 0x000B, 'clrt': 0x0008, 'sett': 0x0018}
IMM_R0 = {'tst': 0xC800, 'and': 0xC900, 'xor': 0xCA00, 'or': 0xCB00, 'cmp/eq': 0x8800}  # #imm,r0 (8-bit)
BR8 = {'bt': 0x8900, 'bf': 0x8B00}
BR12 = {'bra': 0xA000, 'bsr': 0xB000}
DELAYED = {'bra', 'bsr', 'jsr', 'jmp', 'rts'}


class AsmError(Exception):
    pass


def s8(v):
    return v - 0x100 if v & 0x80 else v


def s12(v):
    return v - 0x1000 if v & 0x800 else v


class Assembler:
    def __init__(self):
        self.syms = {}
        self.kind = {}        # label -> '.long'/'.word'/'.byte'/'code'
        self.org = None

    # ---------------------------------------------------------------- expressions
    def ev(self, e, pass2):
        e = e.strip()
        def rep(m):
            n = m.group(0)
            if n in self.syms: return str(self.syms[n])
            if pass2: raise AsmError(f'undefined symbol {n}')
            return '0'
        e2 = re.sub(r'(?<![0-9xXa-fA-F])[A-Za-z_][A-Za-z_0-9]*', rep, e)
        if not re.fullmatch(r"[0-9a-fA-FxX+\-*/()<>|&~ ]*", e2):
            raise AsmError(f'bad expression {e!r}')
        return int(eval(e2, {'__builtins__': {}}))

    # ---------------------------------------------------------------- operands
    @staticmethod
    def reg(s):
        s = s.strip().lower()
        if s not in REG: raise AsmError(f'expected register, got {s!r}')
        return REG[s]

    def encode(self, mn, ops, pc, pass2):
        """Return list of 16-bit words for one instruction at address pc."""
        mn = mn.lower()
        o = [x.strip() for x in ops]
        ol = [x.lower() for x in o]
        def need(n):
            if len(o) != n: raise AsmError(f'{mn}: expected {n} operands, got {o}')
        if mn in Z0:
            need(0); return [Z0[mn]]
        if mn in N1:
            need(1); return [N1[mn] | self.reg(o[0]) << 8]
        if mn in BR8 or mn in BR12:
            need(1); t = self.ev(o[0], pass2)
            if t & 1: raise AsmError(f'{mn}: odd target {t:#x}')
            d = (t - (pc + 4)) // 2
            if not pass2: d = 0
            if mn in BR8:
                if not -128 <= d <= 127: raise AsmError(f'{mn}: target {t:#x} out of range from {pc:#x}')
                return [BR8[mn] | (d & 0xFF)]
            if not -2048 <= d <= 2047: raise AsmError(f'{mn}: target out of range')
            return [BR12[mn] | (d & 0xFFF)]
        if mn in ('jsr', 'jmp'):
            need(1); m = re.fullmatch(r'@(r\d+)', ol[0])
            if not m: raise AsmError(f'{mn} needs @rN')
            return [(0x400B if mn == 'jsr' else 0x402B) | self.reg(m.group(1)) << 8]
        if mn == 'stc' and len(o) == 2 and ol[0] == 'sr':
            return [0x0002 | self.reg(o[1]) << 8]
        if mn == 'ldc' and len(o) == 2 and ol[1] == 'sr':
            return [0x400E | self.reg(o[0]) << 8]
        if mn == 'stc' and len(o) == 2 and ol[0] == 'vbr':          # 0000nnnn00100010
            return [0x0022 | self.reg(o[1]) << 8]
        if mn == 'ldc' and len(o) == 2 and ol[1] == 'vbr':          # 0100mmmm00101110
            return [0x402E | self.reg(o[0]) << 8]
        if mn == 'sts.l' and ol[0] == 'pr':
            m = re.fullmatch(r'@-(r\d+)', ol[1]);  assert m
            return [0x4022 | self.reg(m.group(1)) << 8]
        if mn == 'lds.l' and ol[1] == 'pr':
            m = re.fullmatch(r'@(r\d+)\+', ol[0]); assert m
            return [0x4026 | self.reg(m.group(1)) << 8]
        if mn in IMM_R0 and len(o) == 2 and o[0].startswith('#'):
            if ol[1] != 'r0': raise AsmError(f'{mn} #imm needs r0')
            v = self.ev(o[0][1:], pass2)
            if mn == 'cmp/eq':
                if not -128 <= v <= 127: raise AsmError(f'cmp/eq #{v} out of range (signed 8)')
            elif not 0 <= v <= 255: raise AsmError(f'{mn} #{v} out of range (unsigned 8)')
            return [IMM_R0[mn] | (v & 0xFF)]
        if mn == 'add' and o[0].startswith('#'):
            v = self.ev(o[0][1:], pass2)
            if not -128 <= v <= 127: raise AsmError(f'add #{v} out of range')
            return [0x7000 | self.reg(o[1]) << 8 | (v & 0xFF)]
        if mn == 'mov' and o[0].startswith('#'):
            v = self.ev(o[0][1:], pass2)
            if not -128 <= v <= 127: raise AsmError(f'mov #{v} out of range (signed 8)')
            return [0xE000 | self.reg(o[1]) << 8 | (v & 0xFF)]
        if mn in NM and NM[mn] is not None and len(o) == 2 and ol[0] in REG and ol[1] in REG:
            return [NM[mn] | self.reg(o[1]) << 8 | self.reg(o[0]) << 4]
        m = re.fullmatch(r'mov\.([bwl])', mn)
        if m:
            sz = m.group(1); szc = {'b': 0, 'w': 1, 'l': 2}[sz]; scale = {'b': 1, 'w': 2, 'l': 4}[sz]
            need(2); a, b = ol
            # rm,@rn
            if a in REG and re.fullmatch(r'@r\d+', b):
                return [0x2000 | self.reg(b[1:]) << 8 | self.reg(a) << 4 | szc]
            # rm,@-rn
            if a in REG and re.fullmatch(r'@-r\d+', b):
                return [0x2004 | self.reg(b[2:]) << 8 | self.reg(a) << 4 | szc]
            # @rm,rn
            if re.fullmatch(r'@r\d+', a) and b in REG:
                return [0x6000 | self.reg(b) << 8 | self.reg(a[1:]) << 4 | szc]
            # @rm+,rn
            if re.fullmatch(r'@r\d+\+', a) and b in REG:
                return [0x6004 | self.reg(b) << 8 | self.reg(a[1:-1]) << 4 | szc]
            # @(r0,rm),rn
            mm = re.fullmatch(r'@\(r0,(r\d+)\)', a)
            if mm and b in REG:
                return [0x000C | self.reg(b) << 8 | self.reg(mm.group(1)) << 4 | szc]
            # rm,@(r0,rn)
            mm = re.fullmatch(r'@\(r0,(r\d+)\)', b)
            if mm and a in REG:
                return [0x0004 | self.reg(mm.group(1)) << 8 | self.reg(a) << 4 | szc]
            # @(disp,rm),rn   /  rm,@(disp,rn)   (disp in BYTES, must be a multiple of the size)
            mm = re.fullmatch(r'@\((.+),(r\d+)\)', a)
            if mm and b in REG and mm.group(2) != 'pc':
                disp = self.ev(mm.group(1), pass2)
                if disp % scale or not 0 <= disp // scale <= 15: raise AsmError(f'bad disp {disp} for {mn}')
                d = disp // scale; rm = self.reg(mm.group(2))
                if sz == 'l': return [0x5000 | self.reg(b) << 8 | rm << 4 | d]
                if self.reg(b) != 0: raise AsmError(f'{mn} @(disp,rm) only loads r0')
                return [(0x8400 if sz == 'b' else 0x8500) | rm << 4 | d]
            mm = re.fullmatch(r'@\((.+),(r\d+)\)', b)
            if mm and a in REG:
                disp = self.ev(mm.group(1), pass2)
                if disp % scale or not 0 <= disp // scale <= 15: raise AsmError(f'bad disp {disp} for {mn}')
                d = disp // scale; rn = self.reg(mm.group(2))
                if sz == 'l': return [0x1000 | rn << 8 | self.reg(a) << 4 | d]
                if self.reg(a) != 0: raise AsmError(f'{mn} rm,@(disp,rn) only stores r0')
                return [(0x8000 if sz == 'b' else 0x8100) | rn << 4 | d]
            # PC-relative literal: mov.l LABEL,rn  / mov.w LABEL,rn  (also accepts @(LABEL,pc))
            if sz in 'lw' and b in REG:
                mm = re.fullmatch(r'@\((.+),pc\)', a)
                lab = mm.group(1) if mm else o[0]
                t = self.ev(lab, pass2)
                if pass2:
                    if lab.strip() in self.kind:
                        want = '.long' if sz == 'l' else '.word'
                        if self.kind[lab.strip()] != want:
                            raise AsmError(f'{mn} {lab}: literal must be defined by {want}')
                    if sz == 'l':
                        base = (pc & ~3) + 4
                        if t & 3 or (t - base) % 4 or not 0 <= (t - base) // 4 <= 255:
                            raise AsmError(f'mov.l literal {lab}={t:#x} unreachable from {pc:#x}')
                        return [0xD000 | self.reg(b) << 8 | (t - base) // 4]
                    base = pc + 4
                    if t & 1 or not 0 <= (t - base) // 2 <= 255:
                        raise AsmError(f'mov.w literal {lab} unreachable from {pc:#x}')
                    return [0x9000 | self.reg(b) << 8 | (t - base) // 2]
                return [0]
        raise AsmError(f'cannot encode: {mn} {", ".join(o)}')

    # ---------------------------------------------------------------- driver
    @staticmethod
    def split_ops(s):
        out, depth, cur = [], 0, ''
        for ch in s:
            if ch == '(': depth += 1
            if ch == ')': depth -= 1
            if ch == ',' and depth == 0: out.append(cur); cur = ''
            else: cur += ch
        if cur.strip(): out.append(cur)
        return [x.strip() for x in out]

    def assemble(self, text):
        lines = text.splitlines()
        for pass2 in (False, True):
            pc = None; out = bytearray(); recs = []; prev_delayed = None
            for ln, raw in enumerate(lines, 1):
                line = raw.split(';', 1)[0].rstrip()
                try:
                    while True:
                        m = re.match(r'\s*([A-Za-z_][A-Za-z_0-9]*):(.*)$', line)
                        if not m: break
                        lab = m.group(1)
                        if not pass2:
                            if lab in self.syms: raise AsmError(f'duplicate label {lab}')
                            self.syms[lab] = pc
                        elif self.syms[lab] != pc:
                            raise AsmError(f'label {lab} moved between passes')
                        self._pending_label = lab
                        line = m.group(2)
                    s = line.strip()
                    if not s: continue
                    mn, _, rest = s.partition(' ') if ' ' in s else (s, '', '')
                    if '\t' in mn: mn, _, rest2 = mn.partition('\t'); rest = rest2 + ' ' + rest
                    ops = self.split_ops(rest) if rest.strip() else []
                    mnl = mn.lower()
                    if mnl == '.org':
                        if out: raise AsmError('.org after output')
                        pc = self.org = self.ev(ops[0], pass2); continue
                    if mnl == '.equ':
                        v = self.ev(ops[1], pass2)
                        if not pass2:
                            if ops[0] in self.syms: raise AsmError(f'duplicate {ops[0]}')
                        self.syms[ops[0]] = v; continue
                    if pc is None: raise AsmError('.org missing')
                    lab = getattr(self, '_pending_label', None); self._pending_label = None
                    start = pc; data = b''
                    if mnl in ('.byte', '.word', '.long'):
                        if lab and not pass2: self.kind[lab] = mnl
                        sz = {'.byte': 1, '.word': 2, '.long': 4}[mnl]
                        if pc % sz: raise AsmError(f'{mnl} at unaligned {pc:#x}')
                        for e in ops:
                            v = self.ev(e, pass2)
                            if pass2 and not -(1 << (8 * sz - 1)) <= v < (1 << 8 * sz): raise AsmError(f'{v:#x} does not fit {mnl}')
                            data += (v & ((1 << 8 * sz) - 1)).to_bytes(sz, 'big')
                        kind = 'data'
                    elif mnl == '.align':
                        a = self.ev(ops[0], pass2); data = bytes((-pc) % a); kind = 'pad'
                    elif mnl == '.space':
                        n = self.ev(ops[0], pass2); f = self.ev(ops[1], pass2) if len(ops) > 1 else 0
                        data = bytes([f]) * n; kind = 'pad'
                    else:
                        if lab and not pass2: self.kind[lab] = 'code'
                        if pc & 1: raise AsmError('instruction at odd address')
                        ws = self.encode(mnl, ops, pc, pass2)
                        data = b''.join(struct.pack('>H', w) for w in ws); kind = 'code'
                        if prev_delayed is not None and mnl != 'nop':
                            raise AsmError(f'delay slot after {prev_delayed} must be nop (policy)')
                        prev_delayed = mnl if mnl in DELAYED else None
                        if kind == 'code' and mnl == 'nop': pass
                    if kind != 'code' and prev_delayed:
                        raise AsmError(f'{prev_delayed} followed by data (policy)')
                    out += data; pc += len(data)
                    recs.append((start, data, kind, ln, raw.rstrip()))
                except AsmError as e:
                    raise AsmError(f'line {ln}: {e}\n    {raw}') from None
            if prev_delayed: raise AsmError('file ends in a delay slot')
        self.recs = recs
        return bytes(out)


# ------------------------------------------------------------------------------------------- disassembler
R = lambda x: f'r{x}'


def disasm1(w, pc, mem=None):
    """Disassemble one 16-bit word. Returns (text, info) where info has 'branch' / 'lit' / 'delayed' keys.
    Covers the plain SH-2 subset plus enough of the rest to flag unknown encodings as '.word'."""
    n = (w >> 8) & 15; m = (w >> 4) & 15; d4 = w & 15; i8 = w & 0xFF
    info = {}
    hi = w >> 12
    if w == 0x0009: return 'nop', info
    if w == 0x000B: info['delayed'] = True; info['ret'] = True; return 'rts', info
    if w == 0x0008: return 'clrt', info
    if w == 0x0018: return 'sett', info
    if hi == 0:
        lo = w & 0xFF
        if lo == 0x02: return f'stc sr,{R(n)}', info
        if lo == 0x22: return f'stc vbr,{R(n)}', info
        if lo == 0x29: return f'movt {R(n)}', info
        if d4 in (0xC, 0xD, 0xE): return f'mov.{"bwl"[d4-0xC]} @(r0,{R(m)}),{R(n)}', info
        if d4 in (0x4, 0x5, 0x6): return f'mov.{"bwl"[d4-4]} {R(m)},@(r0,{R(n)})', info
    if hi == 1: return f'mov.l {R(m)},@({d4*4},{R(n)})', info
    if hi == 2:
        t = {0: 'mov.b {m},@{n}', 1: 'mov.w {m},@{n}', 2: 'mov.l {m},@{n}', 4: 'mov.b {m},@-{n}', 5: 'mov.w {m},@-{n}',
             6: 'mov.l {m},@-{n}', 8: 'tst {m},{n}', 9: 'and {m},{n}', 0xA: 'xor {m},{n}', 0xB: 'or {m},{n}'}.get(d4)
        if t: return t.format(m=R(m), n=R(n)), info
    if hi == 3:
        t = {0: 'cmp/eq', 2: 'cmp/hs', 3: 'cmp/ge', 6: 'cmp/hi', 7: 'cmp/gt', 8: 'sub', 0xC: 'add'}.get(d4)
        if t: return f'{t} {R(m)},{R(n)}', info
    if hi == 4:
        lo = w & 0xFF
        t = {0x00: 'shll', 0x01: 'shlr', 0x08: 'shll2', 0x09: 'shlr2', 0x18: 'shll8', 0x19: 'shlr8', 0x28: 'shll16',
             0x29: 'shlr16', 0x10: 'dt'}.get(lo)
        if t: return f'{t} {R(n)}', info
        if lo == 0x22: return f'sts.l pr,@-{R(n)}', info
        if lo == 0x26: return f'lds.l @{R(n)}+,pr', info
        if lo == 0x0E: return f'ldc {R(n)},sr', info
        if lo == 0x2E: return f'ldc {R(n)},vbr', info
        if lo == 0x0B: info['delayed'] = True; info['call_reg'] = n; return f'jsr @{R(n)}', info
        if lo == 0x2B: info['delayed'] = True; info['jump_reg'] = n; return f'jmp @{R(n)}', info
    if hi == 5: return f'mov.l @({d4*4},{R(m)}),{R(n)}', info
    if hi == 6:
        t = {0: 'mov.b @{m},{n}', 1: 'mov.w @{m},{n}', 2: 'mov.l @{m},{n}', 3: 'mov {m},{n}', 4: 'mov.b @{m}+,{n}',
             5: 'mov.w @{m}+,{n}', 6: 'mov.l @{m}+,{n}', 7: 'not {m},{n}', 0xC: 'extu.b {m},{n}', 0xD: 'extu.w {m},{n}',
             0xE: 'exts.b {m},{n}', 0xF: 'exts.w {m},{n}'}.get(d4)
        if t: return t.format(m=R(m), n=R(n)), info
    if hi == 7: return f'add #{s8(i8)},{R(n)}', info
    if hi == 8:
        if n == 0: return f'mov.b r0,@({d4},{R(m)})', info
        if n == 1: return f'mov.w r0,@({d4*2},{R(m)})', info
        if n == 4: return f'mov.b @({d4},{R(m)}),r0', info
        if n == 5: return f'mov.w @({d4*2},{R(m)}),r0', info
        if n == 8: return f'cmp/eq #{s8(i8)},r0', info
        if n in (9, 0xB, 0xD, 0xF):
            t = pc + 4 + 2 * s8(i8); info['branch'] = t; info['cond'] = True
            if n in (0xD, 0xF): info['delayed'] = True
            return f'{ {9:"bt",0xB:"bf",0xD:"bt/s",0xF:"bf/s"}[n]} {t:#x}', info
    if hi == 9:
        a = pc + 4 + 2 * i8; info['lit'] = (a, 2)
        v = f' ; ={mem(a, 2):#06x}' if mem else ''
        return f'mov.w @({a:#x}),{R(n)}{v}', info
    if hi in (0xA, 0xB):
        t = pc + 4 + 2 * s12(w & 0xFFF); info['branch'] = t; info['delayed'] = True
        if hi == 0xB: info['call'] = True
        return f'{"bra" if hi == 0xA else "bsr"} {t:#x}', info
    if hi == 0xC:
        t = {8: 'tst', 9: 'and', 0xA: 'xor', 0xB: 'or'}.get(n)
        if t: return f'{t} #{i8:#x},r0', info
    if hi == 0xD:
        a = (pc & ~3) + 4 + 4 * i8; info['lit'] = (a, 4)
        v = f' ; ={mem(a, 4):#010x}' if mem else ''
        return f'mov.l @({a:#x}),{R(n)}{v}', info
    if hi == 0xE: return f'mov #{s8(i8)},{R(n)}', info
    info['unknown'] = True
    return f'.word {w:#06x}', info


if __name__ == '__main__':
    a = Assembler()
    src = open(sys.argv[1]).read()
    b = a.assemble(src)
    sys.stdout.write(f'{len(b)} bytes\n')
