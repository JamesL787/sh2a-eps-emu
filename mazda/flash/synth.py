"""Stand-in images for tests that must run without firmware, and target images made from your own image.

synthetic_image(): 0x60000 bytes that pass every check the flash tools make (CRC-32s, sum, validity words, F188
revision immediate) with a boot block of our own SH-2 code (assembled with driver/sh2asm.py): a level 01 key routine
with the same shape as the KJ01 one and a made-up secret, two in-place byte routines that are each other's inverse
(a made-up substitution), and decoys. The application area is pseudo-random bytes, apart from a stand-in for the
application's CCP key routine (same formula, made-up constant). It runs nowhere; it only feeds the
offline tools and their tests.

make_target(img): a copy of img with the F188 revision letter set to 'Z' and the spare word 0x1FFE8 changed, checksums
resealed with fix_checksums.fix(). On the real image both changes are harmless (the revision letter is only reported,
0x1FFE8 is outside CRC-B and referenced by nothing), so the result still boots and runs; blocks 0x10000, 0x30000
and 0x50000 (sum word) differ.
"""
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'driver'))
import fix_checksums as fc  # noqa: E402
from sh2asm import Assembler  # noqa: E402

PN_AT = 0x37F17                 # immediate of the F188 revision letter (`mov #'C',r0`)
SPARE_AT = 0x1FFE8

SYN_SECRET = bytes([0x13, 0x57, 0x9B, 0xDF, 0x24])     # made up for this test
SYN_XOR = 0x6C                                          # made-up substitution: dec(b) = rol3(b) ^ 0x6C


def syn_dec(b):
  return (((b << 3) | (b >> 5)) & 0xFF) ^ SYN_XOR


KEY_SRC = """
        .org    0x5000
keyfn:  mov.l   r8, @-r15
        mov.l   r12, @-r15
        sts.l   pr, @-r15
        mov     r4, r8
        mov.l   kbuf, r12
        mov     #%d, r0
        mov.b   r0, @(3,r12)
        mov     #%d, r0
        mov.b   r0, @(4,r12)
        mov     #%d, r0
        mov.b   r0, @(5,r12)
        mov     #%d, r0
        mov.b   r0, @(6,r12)
        mov     #%d, r0
        mov.b   r0, @(7,r12)
        mov.l   kinit, r1
        mov.l   ktaps, r7
        mov.l   kbit23, r6
        mov     #8, r2
        mov     r12, r5
kbyte:  mov.b   @r5+, r3
        mov     #8, r4
kbit:   mov     r3, r0
        xor     r1, r0
        and     #1, r0
        shlr    r3
        shlr    r1
        tst     r0, r0
        bt      knext
        or      r6, r1
        xor     r7, r1
knext:  dt      r4
        bf      kbit
        dt      r2
        bf      kbyte
        mov     r1, r0
        shlr2   r0
        shlr2   r0
        mov.b   r0, @r8
        mov     r1, r0
        shlr8   r0
        and     #0xF0, r0
        mov     r0, r5
        mov     r1, r0
        shlr16  r0
        shlr2   r0
        shlr2   r0
        and     #0x0F, r0
        or      r5, r0
        mov.b   r0, @(1,r8)
        mov     r1, r0
        shll2   r0
        shll2   r0
        and     #0xF0, r0
        mov     r0, r5
        mov     r1, r0
        shlr16  r0
        and     #0x0F, r0
        or      r5, r0
        mov.b   r0, @(2,r8)
        lds.l   @r15+, pr
        mov.l   @r15+, r12
        mov.l   @r15+, r8
        rts
        nop
        .align  4
kbuf:   .long   0xFFF81000
kinit:  .long   0xC541A9
ktaps:  .long   0x109028
kbit23: .long   0x800000
"""

BYTE_SRC = """
        .org    0x0A00
dec:    mov.b   @r4, r0
        extu.b  r0, r0
        mov     r0, r1
        shll2   r1
        shll    r1
        shlr2   r0
        shlr2   r0
        shlr    r0
        or      r1, r0
        xor     #%d, r0
        mov.b   r0, @r4
        rts
        nop
enc:    mov.b   @r4, r0
        extu.b  r0, r0
        xor     #%d, r0
        mov     r0, r1
        shll2   r1
        shll2   r1
        shll    r1
        shlr2   r0
        shlr    r0
        or      r1, r0
        mov.b   r0, @r4
        rts
        nop
decoy:  mov.b   @r4, r0
        not     r0, r0
        mov.b   r0, @r4
        rts
        nop
        .align  4
        .long   dec
        .long   enc
        .long   enc
        .long   decoy
        .long   0x5000
"""


SYN_CCP_CONST = 0x3C                                    # made up for the stand-in CCP key routine

CCP_SRC = """
        .org    0x377EA
ccpk:   mov.l   lseed, r1
        mov.b   @r1+, r0
        not     r0, r0
        extu.b  r0, r2
        mov.b   @r1+, r0
        not     r0, r0
        extu.b  r0, r0
        add     r0, r2
        mov.b   @r1+, r0
        extu.b  r0, r0
        add     r0, r2
        mov.b   @r1+, r0
        extu.b  r0, r0
        add     r0, r2
        add     #%d, r2
        not     r2, r2
        extu.w  r2, r2
        mov.l   lkey, r1
        mov     r2, r0
        shlr8   r0
        extu.b  r0, r3
        mov.b   r0, @(0,r1)
        mov     r2, r0
        mov.b   r0, @(1,r1)
        extu.b  r0, r0
        add     r3, r0
        mov.b   r0, @(3,r1)
        shlr8   r0
        mov.b   r0, @(2,r1)
        rts
        nop
        .space  %d
lseed:  .long   0xFFF8B0F0
lkey:   .long   0xFFF8A910
"""


def synthetic_ccp(img):
  a = Assembler()
  blob = a.assemble(CCP_SRC % (SYN_CCP_CONST, 0x37878 - 0x37828))     # literals where the KSD5 app has them
  img[a.org:a.org + len(blob)] = blob


def synthetic_boot(img):
  def put(src):
    a = Assembler()
    blob = a.assemble(src)
    img[a.org:a.org + len(blob)] = blob
  s = [b - 0x100 if b & 0x80 else b for b in SYN_SECRET]
  put(KEY_SRC % tuple(s))
  put(BYTE_SRC % (SYN_XOR, SYN_XOR))


def synthetic_image(seed=0x5EED):
  rng = random.Random(seed)
  img = bytearray(b'\xff' * 0x8000) + bytearray(rng.getrandbits(8) for _ in range(0x58000))
  synthetic_boot(img)
  synthetic_ccp(img)
  img[0x1FFE0:0x20000] = b'\xff' * 0x20            # CRC words and spare area as in the real layout
  img[0x5FF00:0x60000] = b'\xff' * 0x100           # blank tail before the sum and validity words, as in the real layout
  img[PN_AT - 1:PN_AT + 1] = bytes([0xE0, ord('C')])
  return fc.fix(bytes(img))


def make_target(img, letter='Z', spare=0x5A5A, spare_at=SPARE_AT, extra=None):
  """extra: {addr: byte} further changes (callers that only feed models)."""
  b = bytearray(img)
  assert b[PN_AT - 1] == 0xE0, 'F188 revision immediate not where the KSD5 app has it'
  b[PN_AT] = ord(letter)
  b[spare_at:spare_at + 2] = spare.to_bytes(2, 'big')
  for a, v in (extra or {}).items():
    b[a] = v
  return fc.fix(bytes(b))
