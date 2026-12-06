"""EMU stub flash driver for the KJ01 boot block (HIS layout). EMULATOR ONLY.

Builds sh2a_emu/stub_driver.bin. It contains no flash code: each entry point is

    trapa #imm      ; C3 imm   the harness stops here, does the erase/write on its flash model,
                    ;          writes 0 to the parameter block error code (param+4) and resumes at the rts
    rts             ; 00 0B
    mov #0,r0       ; E0 00    (delay slot)

On real hardware the trapa would vector through the boot's exception table to `bra .` (0x93E) and the ECU
would reset by watchdog: it cannot program anything. It still must never be sent to a real ECU; the blob
carries the ASCII marker EMU-STUB-NOT-FOR-HARDWARE.

Layout (load address 0xFFF80000, the only address the boot accepts for the driver):
    +0x00  01 00 50 22                 header bytes checked by the boot at 0x3BF0 ([0]=01, [2]=50, [3]=22)
    +0x04  FFF80040 init               +0x08  FFF80048 deinit
    +0x0C  FFF80050 erase              +0x10  FFF80058 write
    +0x14  "EMU-STUB-NOT-FOR-HARDWARE\\0" (padded with 00 to +0x40)
    +0x40  init:   trapa #0x20; rts; mov #0,r0; (2 bytes pad 00 09 = nop)
    +0x48  deinit: trapa #0x21; ...
    +0x50  erase:  trapa #0x22; ...
    +0x58  write:  trapa #0x23; ...
    total 0x60 bytes
"""
import os, struct, sys

BASE = 0xFFF80000
MARKER = b"EMU-STUB-NOT-FOR-HARDWARE"
ENTRIES = (("init", 0x40, 0x20), ("deinit", 0x48, 0x21), ("erase", 0x50, 0x22), ("write", 0x58, 0x23))


def trapa(imm): return 0xC300 | imm
RTS = 0x000B
MOV_0_R0 = 0xE000
NOP = 0x0009


def build():
    b = bytearray(0x60)
    b[0:4] = bytes([0x01, 0x00, 0x50, 0x22])
    for k, (name, off, imm) in enumerate(ENTRIES):
        struct.pack_into(">I", b, 4 + 4 * k, BASE + off)
        struct.pack_into(">4H", b, off, trapa(imm), RTS, MOV_0_R0, NOP)
    b[0x14:0x14 + len(MARKER)] = MARKER
    return bytes(b)


def disassemble(blob):
    """Independent decoder for the only opcodes the stub uses (SH-2A software manual encodings:
    TRAPA #imm = 1100 0011 iiii iiii, RTS = 0000 0000 0000 1011, MOV #imm,Rn = 1110 nnnn iiii iiii,
    NOP = 0000 0000 0000 1001). Anything else in a code slot is reported as unknown."""
    out = []
    for name, off, imm in ENTRIES:
        for k in range(4):
            a = off + 2 * k
            w = struct.unpack_from(">H", blob, a)[0]
            if w & 0xFF00 == 0xC300: txt = f"trapa #{w & 0xFF:#04x}"
            elif w == 0x000B: txt = "rts"
            elif w & 0xF000 == 0xE000: txt = f"mov #{(w & 0xFF) - (0x100 if w & 0x80 else 0)},r{(w >> 8) & 0xF}"
            elif w == 0x0009: txt = "nop"
            else: txt = f"UNKNOWN {w:#06x}"
            out.append((BASE + a, w, txt, name if k == 0 else ""))
    return out


def check(blob):
    assert blob[0] == 0x01 and blob[2] == 0x50 and blob[3] == 0x22
    assert MARKER in blob
    ptrs = struct.unpack_from(">4I", blob, 4)
    assert ptrs == tuple(BASE + off for _, off, _ in ENTRIES)
    dis = disassemble(blob)
    exp = []
    for name, off, imm in ENTRIES:
        exp += [f"trapa #{imm:#04x}", "rts", "mov #0,r0", "nop"]
    assert [d[2] for d in dis] == exp, dis
    return dis


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "stub_driver.bin")
    blob = build()
    for a, w, txt, name in check(blob):
        print(f"{a:08x}  {w:04x}  {txt:16s} {name}")
    open(out, "wb").write(blob)
    print(f"wrote {out} ({len(blob)} bytes)")
