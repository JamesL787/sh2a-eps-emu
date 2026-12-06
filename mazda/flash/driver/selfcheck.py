#!/usr/bin/env python3
"""
Static checks on a built flashdrv.bin (default: ./flashdrv.bin). Works from the bytes only: it does not
use the assembler or the source. Exit status 0 = all checks pass.

  1. size <= 0x800, multiple of 4, sum of big-endian longs == 0 (self checksum)
  2. HIS header bytes as the boot checks them (0x3BF4..0x3C0A): [0]=0x01 [2]=0x50 [3]=0x22
  3. entry pointers +4/+8/+0xC/+0x10 inside the blob, even, past the header
  4. recursive disassembly from the four entries: every reached word decodes in the plain SH-2 subset,
     every branch target is inside the blob, every delayed branch has a nop in its slot, every PC-relative
     literal is inside the blob, aligned, and not itself code
  5. every literal value is an address inside the blob or in the WHITELIST below (named); no literal is a
     ROM P/E alias below 0xC000 (0x80800000 itself is PE_OFFSET, only ever added to a validated
     address). The only boot-ROM addresses are the two read-only compare sources
  6. the only indirect call is jsr to a register loaded from the literal 0xFFF80DF0 (boot callback);
     no jmp; exactly two ldc ...,sr (prologue mask raise, epilogue restore)
  7. the range-guard constants (0x8000, 0x60000 hard; 0xC000, 0x60000 policy) are loaded by code
  8. every word of the blob is accounted for (header, code, literal, alignment pad)
  9. variant (marker long at +0x14): 'ZPFD' production and 'ZPFG' guard need the range constants and the 0xC000
     policy constant; 'ZPD1'..'ZPD7' / 'ZPP7' 'ZPP8' diagnostic variants must contain no erase command (20), no
     program command (E8) and no 0xC000 (their erase/write entries refuse before any FCU access); the guard
     variant has no program command (no write); only PIM variants may use the product-MAT constants
 10. VBR (manual review G2): exactly two `ldc ..,vbr` (prologue RAM table, epilogue restore) and one `stc vbr`;
     the prologue's value VBR is in the blob and vectors 4,6,9..16 at VBR+4n all point at one handler inside the
     blob; that handler's own path (not counting subroutines it calls) has no rts/rte and ends in `bra .`
"""
import os, struct, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sh2asm import disasm1

BASE = 0xFFF80000
WHITELIST = {
    # FCU / ROM registers (manual Table 24.3)
    0xFFFFA900: 'FSTATR0 (FSTATR0:FSTATR1 word)', 0xFFFFA902: 'FENTRYR', 0xFFFFA906: 'FRESETR', 0xFFFFA810: 'FASTAT',
    0xFFFFA820: 'ROMMAT', 0xFFFFA91C: 'FPESTAT', 0xFFFFA938: 'PBAN',
    0x0000AA01: 'FENTRYR key + FENTRY0', 0x0000AA00: 'FENTRYR key, read mode', 0x0000CC01: 'FRESETR key + FRESET',
    0x0000CC00: 'FRESETR key, release',
    0xFFFC1400: 'RCCR (ROM cache control)', 0xFF46E808: 'PBCDR (clock divider, read only)',
    0xFFFEC000: 'CM01STR (read only)', 0xFFFEC008: 'CM1CR (read only)', 0xFFFEC00A: 'CM1CNT (read only)',
    0xFFFEC00C: 'CM1CMSE (read only)',
    # boot RAM objects
    0xFFF80DF0: 'boot callback: RAM tick_service', 0xFFF80FF8: 'boot wdt kick pointer', 0xFFF80F74: 'RAM wdt_kick',
    0xFFF80800: 'data pointer lower bound', 0xFFF8BF00: 'data pointer upper bound (last page start)',
    # boot ROM, read-only compare sources (chk_ramcopy)
    0x00004A58: 'ROM tick_service (compare source)', 0x000022EE: 'ROM wdt_kick (compare source)',
    # P/E
    0x80800000: 'PE_OFFSET', 0x80810000: 'P/E alias of 0x10000 (init/deinit RA)',
    # range / geometry
    0x00008000: 'HARD_LO', 0x00060000: 'HARD_HI / POLICY_HI', 0x0000C000: 'POLICY_LO',
    0x00002000: '8 KB block size', 0x00010000: '64 KB block size / 0x10000 boundary', 0x00000100: 'page size',
    0x00000080: '128 words per page',
    # timing
    3125000: 'ERASE_TMO', 12500000: 'ERASE_CAP', 37500: 'PROG_TMO', 150000: 'PROG_CAP', 12500: 'NOTIFY_TMO',
    50000: 'NOTIFY_CAP', 250: 'RESET_HOLD', 20000: 'RESET_CAP', 4000: 'CMT spin (L3)',
    # masks / counts
    0x0000FB83: 'FSTATR idle mask', 0x00008000 | 0: 'FSTATR idle value / HARD_LO', 0x0000FFFF: 'CM1CMSE expected',
    0x184 >> 1: 'tick_service halfwords', 0x6C >> 1: 'wdt_kick halfwords',
    # error codes
    0x1001: 'E_SELFSUM', 0x1002: 'E_CALLBACK', 0x1003: 'E_WDTPTR', 0x1004: 'E_RAMCOPY', 0x1005: 'E_CLOCK',
    0x1006: 'E_CMT', 0x2001: 'E_RANGE_HARD', 0x2002: 'E_RANGE_POLICY', 0x2003: 'E_ALIGN', 0x2004: 'E_DATAPTR',
    0x3001: 'E_FCU_NOT_IDLE', 0x3002: 'E_FENTRY_SET', 0x3003: 'E_NOTIFY_TMO', 0x3100: 'E_NOTIFY_ERR',
    0x3004: 'E_CMD_TMO', 0x3005: 'E_EXIT_RESET', 0x3006: 'E_EXIT_LOCKED', 0x3007: 'E_EXIT_FENTRY',
    0x3008: 'E_EXIT_FASTAT', 0x4001: 'E_NOT_BLANK', 0x4002: 'E_VERIFY_PROG', 0x4003: 'E_VERIFY_ERASE',
    0x3009: 'E_FCU_FW', 0x1007: 'E_PIM',
}
PIM_ONLY = {0xFFFFAB00: 'EEPMAT', 0x0000B301: 'EEPMAT key + product MAT', 0x0000B300: 'EEPMAT key + data MAT',
            0x80100000: 'product MAT device name', 0x52354637: '"R5F7"', 0x32413037: '"2A07"', 0x32413038: '"2A08"'}
VEC_USED = (4, 6, 9, 10, 11, 12, 13, 14, 15, 16)
ROM_READ_OK = {0x00004A58, 0x000022EE}


def main(path):
    b = open(path, 'rb').read(); fails = []; notes = []
    def fail(msg): fails.append(msg)
    n = len(b); end = BASE + n
    # 1
    if n > 0x800: fail(f'size {n:#x} > 0x800')
    if n % 4: fail('size not a multiple of 4')
    if sum(struct.unpack(f'>{n // 4}I', b[:n - n % 4])) & 0xFFFFFFFF: fail('self checksum != 0')
    if struct.unpack_from('>I', b, 0x1C)[0] != n: fail('size field != file size')
    # 2
    if not (b[0] == 0x01 and b[2] == 0x50 and b[3] == 0x22): fail(f'header {b[:4].hex()}')
    # 3
    entries = {}
    for off, name in ((4, 'init'), (8, 'deinit'), (0xC, 'erase'), (0x10, 'write')):
        e = struct.unpack_from('>I', b, off)[0]; entries[name] = e
        if not (BASE + 0x24 <= e < end) or e & 1: fail(f'{name} entry {e:#x} outside blob/odd')
    word = lambda a: int.from_bytes(b[a - BASE:a - BASE + 2], 'big')
    mem = lambda a, k: int.from_bytes(b[a - BASE:a - BASE + k], 'big')
    # 4
    code = {}; lits = {}; todo = list(entries.values()); jsr_regs = []; ldc = 0; ldcv = []; stcv = 0
    vec = {}
    while todo:
        pc = todo.pop()
        while True:
            if pc in code: break
            if not BASE <= pc < end: fail(f'execution reaches {pc:#x} outside the blob'); break
            w = word(pc); t, info = disasm1(w, pc)
            code[pc] = t
            if info.get('unknown'): fail(f'{pc:#x}: undecodable {w:#06x}')
            if t.startswith('jmp'): fail(f'{pc:#x}: jmp not allowed')
            if t.startswith('ldc') and t.endswith(',sr'): ldc += 1
            if t.startswith('ldc') and t.endswith(',vbr'): ldcv.append((pc, int(t[5:].split(',')[0])))
            if t.startswith('stc vbr'): stcv += 1
            if t.split(' ')[0] in ('bt/s', 'bf/s'): fail(f'{pc:#x}: delayed conditional branch')
            if 'lit' in info:
                la, sz = info['lit']
                if not BASE + 0x24 <= la < end or la % sz: fail(f'{pc:#x}: literal {la:#x} outside/unaligned')
                else: lits[la] = sz
            if 'call_reg' in info: jsr_regs.append((pc, info['call_reg']))
            if info.get('delayed'):
                if word(pc + 2) != 0x0009: fail(f'{pc:#x}: delay slot not nop')
                code[pc + 2] = 'nop'
            if 'branch' in info:
                tg = info['branch']
                if not BASE <= tg < end: fail(f'{pc:#x}: branch target {tg:#x} outside blob')
                else: todo.append(tg)
            if info.get('ret') or t.startswith('bra') or t.startswith('jmp'): break
            pc += 4 if info.get('delayed') else 2
        if not todo and not vec and ldcv:
            # 10: the prologue's ldc rN,vbr loads rN from a literal a few words before it
            pc0, rn = ldcv[0]; vbr = None
            for back in range(2, 24, 2):
                t = code.get(pc0 - back)
                if t and t.startswith('mov.l @(') and t.endswith(f',r{rn}'):
                    vbr = mem(int(t.split('@(')[1].split(')')[0], 16), 4); break
            if vbr is None or not BASE <= vbr + 16 and vbr + 4 * 17 <= end:
                fail(f'VBR value {vbr} not a table inside the blob'); vec = {'bad': 1}
            else:
                vec = {k: mem(vbr + 4 * k, 4) for k in VEC_USED}
                for k in range(4, 17):
                    lits[vbr + 4 * k] = 4                       # table words (reserved slots 5/7/8: data)
                hs = set(vec.values())
                if len(hs) != 1 or not BASE <= min(hs) < end: fail(f'vectors {vec} do not all hit one handler')
                else:
                    h = hs.pop(); todo.append(h); vec['handler'] = h; vec['latch'] = vbr + 20
    for la in lits:
        if la in code or la + 2 in code: fail(f'literal {la:#x} overlaps code')
    if len(ldcv) != 2 or stcv != 1: fail(f'{len(ldcv)} ldc ..,vbr and {stcv} stc vbr (expected 2 and 1)')
    if 'handler' in vec:
        pc = vec['handler']; seen = set(); spin = False
        while pc not in seen and pc in code:
            seen.add(pc); t = code[pc]
            if t.startswith('rts') or t.startswith('rte'): fail(f'exception handler returns at {pc:#x}'); break
            if word(pc) == 0xAFFE: spin = True; break
            pc += 4 if t.startswith(('bsr', 'jsr')) else 2
            if code.get(pc - 2, '').startswith(('bt ', 'bf ')):
                pass
        if not spin: fail('exception handler does not end in bra .')
        notes.append(f'vectors 4,6,9..16 -> handler {vec["handler"]:#x} (VBR table in RAM)')
    if ldc != 2: fail(f'{ldc} ldc ...,sr (expected 2)')
    # 5
    for la, sz in sorted(lits.items()):
        v = mem(la, sz)
        if BASE <= v < end: continue
        if v == n // 4: continue  # chk_selfsum long count
        if v in PIM_ONLY and b[0x14:0x17] == b'ZPP': continue
        if la == vec.get('latch') and v == 0: continue      # vector-5 slot: FSTATR1 latch, 0 as built
        if v not in WHITELIST: fail(f'literal @{la:#x} = {v:#x} not whitelisted')
        if 0x80800000 < v < 0x8080C000: fail(f'literal @{la:#x} = {v:#x} is a P/E alias below 0xC000')
    # 6
    for pc, rn in jsr_regs:
        ok = False
        for back in range(2, 24, 2):
            t = code.get(pc - back)
            if t and t.startswith('mov.l @(') and t.endswith(f',r{rn}'):
                la = int(t.split('@(')[1].split(')')[0], 16)
                ok = mem(la, 4) == 0xFFF80DF0
                break
        if not ok: fail(f'{pc:#x}: jsr @r{rn} not loaded from the 0xFFF80DF0 literal')
    # 7
    loaded = {mem(la, sz) for la, sz in lits.items() if sz == 4}
    marker = b[0x14:0x18]
    pim = marker in (b'ZPP7', b'ZPP8')
    diag = (marker[:3] == b'ZPD' and 0x31 <= marker[3] <= 0x37) or pim
    if marker not in (b'ZPFD', b'ZPFG') and not diag: fail(f'unknown variant marker {marker!r}')
    erase_cmd = any(t == 'mov #32,r0' for t in code.values())
    prog_cmd = any(t == 'mov #-24,r0' for t in code.values())
    if not diag:
        for v, nm in ((0x8000, 'HARD_LO'), (0x60000, 'HARD_HI'), (0xC000, 'POLICY_LO')):
            if v not in loaded: fail(f'range constant {nm} {v:#x} not loaded by any instruction')
    if diag and (0xC000 in loaded or erase_cmd or prog_cmd):
        fail('diagnostic variant has an erase/program path (0xC000, 20 or E8)')
    if marker == b'ZPFG' and prog_cmd: fail('guard variant has a program command')
    if marker == b'ZPFD' and not (erase_cmd and prog_cmd): fail('production variant lacks erase or program')
    if not pim and loaded & set(PIM_ONLY): fail('product-MAT constants outside a PIM variant')
    notes.append('variant: ' + ('product-MAT device name check for R5F72A0%c (init only, no erase/program)' % marker[3]
                                if pim else 'diagnostic init-only, stage %c (no erase/program code)' % marker[3]
                                if diag else 'guard (init erases 0x50000; no write)' if marker == b'ZPFG' else 'production'))
    # 8
    acc = set(range(0, 0x24, 2))
    for a in code: acc.add(a - BASE)
    for la, sz in lits.items():
        for k in range(0, sz, 2): acc.add(la - BASE + k)
    loose = [o for o in range(0, n, 2) if o not in acc]
    pad_ok = [o for o in loose if b[o:o + 2] == b'\0\0' and (o + 2) % 4 == 0]
    really = [o for o in loose if o not in pad_ok]
    if really: fail(f'{len(really)} words neither code, literal nor pad: ' + ', '.join(f'{BASE + o:#x}' for o in really[:10]))
    notes.append(f'{len(code)} code words, {len(lits)} literals, {len(pad_ok)} pad halfwords, entries ' +
                 ', '.join(f'{k}={v:#x}' for k, v in entries.items()))
    vals = sorted({mem(la, sz) for la, sz in lits.items()})
    notes.append('absolute literal values: ' + ', '.join(f'{v:#x}({WHITELIST.get(v, "in blob")})' for v in vals if not BASE <= v < end))
    for x in notes: print(x)
    for f in fails: print('FAIL', f)
    print('selfcheck:', 'PASS' if not fails else f'{len(fails)} FAIL')
    return not fails


if __name__ == '__main__':
    sys.exit(0 if main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'flashdrv.bin')) else 1)
