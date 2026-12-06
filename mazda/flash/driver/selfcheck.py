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
    50000: 'NOTIFY_CAP', 250: 'RESET_HOLD', 20000: 'RESET_CAP', 100000: 'CMT spin',
    # masks / counts
    0x0000FB83: 'FSTATR idle mask', 0x00008000 | 0: 'FSTATR idle value / HARD_LO', 0x0000FFFF: 'CM1CMSE expected',
    0x184 >> 1: 'tick_service halfwords', 0x6C >> 1: 'wdt_kick halfwords',
    # error codes
    0x1001: 'E_SELFSUM', 0x1002: 'E_CALLBACK', 0x1003: 'E_WDTPTR', 0x1004: 'E_RAMCOPY', 0x1005: 'E_CLOCK',
    0x1006: 'E_CMT', 0x2001: 'E_RANGE_HARD', 0x2002: 'E_RANGE_POLICY', 0x2003: 'E_ALIGN', 0x2004: 'E_DATAPTR',
    0x3001: 'E_FCU_NOT_IDLE', 0x3002: 'E_FENTRY_SET', 0x3003: 'E_NOTIFY_TMO', 0x3100: 'E_NOTIFY_ERR',
    0x3004: 'E_CMD_TMO', 0x3005: 'E_EXIT_RESET', 0x3006: 'E_EXIT_LOCKED', 0x3007: 'E_EXIT_FENTRY',
    0x3008: 'E_EXIT_FASTAT', 0x4001: 'E_NOT_BLANK', 0x4002: 'E_VERIFY_PROG', 0x4003: 'E_VERIFY_ERASE',
}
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
    code = {}; lits = {}; todo = list(entries.values()); jsr_regs = []; ldc = 0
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
    for la in lits:
        if la in code or la + 2 in code: fail(f'literal {la:#x} overlaps code')
    if ldc != 2: fail(f'{ldc} ldc ...,sr (expected 2)')
    # 5
    for la, sz in sorted(lits.items()):
        v = mem(la, sz)
        if BASE <= v < end: continue
        if v == n // 4: continue  # chk_selfsum long count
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
    for v, nm in ((0x8000, 'HARD_LO'), (0x60000, 'HARD_HI'), (0xC000, 'POLICY_LO')):
        if v not in loaded: fail(f'range constant {nm} {v:#x} not loaded by any instruction')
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
