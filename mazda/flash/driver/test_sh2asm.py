#!/usr/bin/env python3
"""
Self-tests for sh2asm.py. 3 needs no input; 1 and 2 need your image (SH2A_IMAGE) and 1 also a disassembly listing
of it (MAZDA_LISTING, "address<TAB>instruction" per line, e.g. exported from Ghidra); they skip otherwise.
  1. For every 2-byte instruction the listing decodes in the boot (0x900-0x5A4D) and in the CCP kernel
     (0x9000-0x9BFB, 0xA014-0xAE00) whose mnemonic is in the assembler's subset: convert the listing's text to
     sh2asm syntax, assemble it at the same address, and compare with the image bytes.
  2. Disassembler round trip: every 16-bit word in those ranges that sh2asm.disasm1 decodes (not '.word')
     must re-assemble to the same word.
  3. Policy checks: live delay slots, out-of-range immediates, misaligned literals are rejected.
Exit status 0 only if every compared instruction matches.
"""
import os, re, sys, collections, unittest
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
from sh2asm import Assembler, AsmError, disasm1
import inputs

RANGES = [(0x900, 0x5A4E), (0x9000, 0x9BFC), (0xA014, 0xAE00)]
SUBSET = {'nop', 'rts', 'clrt', 'sett', 'shll', 'shlr', 'shll2', 'shlr2', 'shll8', 'shlr8', 'shll16', 'shlr16',
          'dt', 'movt', 'bt', 'bf', 'bra', 'bsr', 'jsr', 'jmp', 'stc', 'ldc', 'sts.l', 'lds.l', 'tst', 'and',
          'xor', 'or', 'cmp/eq', 'cmp/hs', 'cmp/ge', 'cmp/hi', 'cmp/gt', 'add', 'sub', 'mov', 'mov.b', 'mov.w',
          'mov.l', 'extu.b', 'extu.w', 'exts.b', 'exts.w', 'not'}


def inrange(a): return any(lo <= a < hi for lo, hi in RANGES)


def ghidra_to_src(mn, ops):
    mn = mn.lstrip('_')
    o = Assembler.split_ops(ops) if ops else []
    imm_r0 = {'tst', 'and', 'xor', 'or', 'cmp/eq'}
    if mn == 'add' and len(o) == 2 and not o[0].startswith('r'): o[0] = '#' + o[0]
    if mn in imm_r0 and len(o) == 2 and not o[0].startswith('r'): o[0] = '#' + o[0]
    if mn.startswith('mov.') and len(o) == 2:
        m = re.fullmatch(r'@\((0x[0-9a-f]+),pc\)', o[0])
        if m: o[0] = m.group(1)
    return mn, o


def listing_compare():
    img = inputs.read('SH2A_IMAGE', inputs.IMAGE_WHAT, test=True)
    rows = []
    for l in open(inputs.need_for_test('MAZDA_LISTING', 'a disassembly listing of SH2A_IMAGE')):
        p = l.rstrip('\n').split('\t')
        rows.append((int(p[0], 16), p[1]))
    stats = collections.Counter(); bad = []
    for i, (a, txt) in enumerate(rows):
        if not inrange(a): continue
        size = rows[i + 1][0] - a if i + 1 < len(rows) else 2
        if size != 2: stats['skip_not2'] += 1; continue
        mn, _, ops = txt.strip().partition(' ')
        mn2 = mn.lstrip('_')
        if mn2 not in SUBSET: stats['skip_mn'] += 1; continue
        smn, sops = ghidra_to_src(mn2, ops.strip())
        try:
            asm = Assembler(); asm.syms = {}
            w = asm.encode(smn, sops, a, True)
        except AsmError as e:
            stats['skip_enc'] += 1; continue
        got = int.from_bytes(img[a:a + 2], 'big')
        if len(w) == 1 and w[0] == got: stats['ok'] += 1; stats['ok_' + smn] += 1
        else: bad.append((a, txt, [hex(x) for x in w], hex(got)))
    return stats, bad


def roundtrip():
    img = inputs.read('SH2A_IMAGE', inputs.IMAGE_WHAT, test=True)
    stats = collections.Counter(); bad = []
    for lo, hi in RANGES:
        for a in range(lo, hi, 2):
            w = int.from_bytes(img[a:a + 2], 'big')
            t, info = disasm1(w, a)
            if info.get('unknown') or '/s' in t.split(' ')[0]: continue
            mn, _, ops = t.partition(' ')
            o = Assembler.split_ops(ops) if ops else []
            if mn in ('mov.l', 'mov.w') and o and o[0].startswith('@(0x'): o[0] = o[0][2:-1]
            try:
                w2 = Assembler().encode(mn, o, a, True)
            except AsmError as e:
                bad.append((a, t, str(e))); continue
            if w2 == [w]: stats['ok'] += 1
            else: bad.append((a, t, hex(w), [hex(x) for x in w2]))
    return stats, bad


def expect_error(src, what):
    try:
        Assembler().assemble(src)
    except AsmError:
        return True
    print('POLICY FAIL (accepted):', what); return False


def policy():
    ok = True
    ok &= expect_error('.org 0\n bra x\n add #1,r0\nx: nop\n', 'live delay slot')
    ok &= expect_error('.org 0\n mov #200,r0\n', 'imm out of range')
    ok &= expect_error('.org 0\n mov.l L,r1\n nop\n.align 4\nL: .word 1\n', 'mov.l of a .word')
    ok &= expect_error('.org 0\n rts\n', 'file ends in delay slot')
    ok &= expect_error('.org 0\n mov.b r1,@(4,r2)\n', 'mov.b disp store from non-r0')
    # known-good snippet with exact expected bytes (hand-encoded from the manual's opcode table)
    src = '.org 0xFFF80000\n mov.l L,r1\n mov.w @r1,r0\n bt x\n nop\nx: rts\n nop\n.align 4\nL: .long 0xFFFFA900\n'
    b = Assembler().assemble(src)
    want = bytes.fromhex('d102 6011 8900 0009 000b 0009 ffffa900'.replace(' ', ''))
    if b != want: print('POLICY FAIL snippet', b.hex(), want.hex()); ok = False
    return ok


def test_listing():
    stats, bad = listing_compare()
    assert not bad and stats['ok'] > 1000, (dict(stats), bad[:10])


def test_roundtrip():
    stats, bad = roundtrip()
    assert not bad and stats['ok'] > 1000, (dict(stats), bad[:10])


def test_policy():
    assert policy()


if __name__ == '__main__':
    ok = policy()
    print('policy tests:', 'ok' if ok else 'FAIL')
    for name, fn in (('disasm round trip', roundtrip), ('listing compare', listing_compare)):
        try:
            st, bad = fn()
        except unittest.SkipTest as e:
            print(f'{name}: skipped ({e})'); continue
        print(f'{name}:', dict(sorted(st.items())))
        for x in bad[:40]: print('  MISMATCH', hex(x[0]), x[1:])
        ok &= not bad and st['ok'] > 1000
    sys.exit(0 if ok else 1)
