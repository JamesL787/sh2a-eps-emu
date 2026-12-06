#!/usr/bin/env python3
"""image_secrets.py against a synthetic boot block (no firmware needed) and, with SH2A_IMAGE set, against your image.

The synthetic block is our own SH-2 code, assembled with driver/sh2asm.py: a level 01 key routine with the same shape
as the KJ01 one (secret stored as five immediates into a RAM work buffer, then the 64-step LFSR) and a made-up secret,
two in-place byte routines that are each other's inverse (a made-up substitution, rotate-and-xor), and decoys: a
self-inverse byte routine and a literal pointing at the key routine.
"""
import os
import random
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'driver'))
import image_secrets as S  # noqa: E402
import inputs  # noqa: E402
from sh2asm import Assembler  # noqa: E402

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


def synthetic_image():
  img = bytearray(b'\xff' * 0x60000)
  def put(src):
    a = Assembler()
    blob = a.assemble(src)
    img[a.org:a.org + len(blob)] = blob
  s = [b - 0x100 if b & 0x80 else b for b in SYN_SECRET]
  put(KEY_SRC % tuple(s))
  put(BYTE_SRC % (SYN_XOR, SYN_XOR))
  return bytes(img)


def test_lfsr_key_is_the_generic_algorithm():
  # property checks only: 3-byte keys, deterministic, depends on seed and secret
  k = S.lfsr_key(b'\x01\x02\x03', SYN_SECRET)
  assert len(k) == 3 and k == S.lfsr_key(b'\x01\x02\x03', SYN_SECRET)
  assert k != S.lfsr_key(b'\x01\x02\x04', SYN_SECRET) and k != S.lfsr_key(b'\x01\x02\x03', bytes(5))


def test_crc16_ccitt_false():
  assert S.crc16(b'123456789') == 0x29B1


def test_synthetic_image():
  img = synthetic_image()
  s = S.ImageSecrets(img)
  assert s.key_entry == 0x5000 and s.key_buffer == 0xFFF81000
  assert (s.dec_entry, s.enc_entry) == (0x0A00, 0x0A1A), repr(s)
  rng = random.Random(1)
  for _ in range(200):
    seed = bytes(rng.randrange(256) for _ in range(3))
    assert s.key(seed) == S.lfsr_key(seed, SYN_SECRET)
  assert all(s.dec(b) == syn_dec(b) for b in range(256))
  assert s.enc_bytes(s.dec_bytes(bytes(range(256)))) == bytes(range(256))
  assert SYN_SECRET.hex() not in repr(s)


def test_synthetic_image_rejects_broken_routines():
  img = bytearray(synthetic_image())
  assert img[0x0A1E:0x0A20] == bytes([0xCA, SYN_XOR])
  img[0x0A1F] ^= 1                                   # enc xors with another constant: no inverse pair left
  try:
    S.ImageSecrets(bytes(img))
  except S.SecretsError:
    pass
  else:
    raise AssertionError('broken cipher accepted')
  img = bytearray(synthetic_image())
  img[0x5000:0x5010] = b'\xff' * 0x10                # key routine prologue gone
  try:
    S.ImageSecrets(bytes(img))
  except S.SecretsError:
    pass
  else:
    raise AssertionError('missing key routine accepted')


def test_your_image():
  """With SH2A_IMAGE: the key routine and the byte routines of your boot block validate (KJ01: 0x5286, 0xA00/0xA34)."""
  img = inputs.read('SH2A_IMAGE', inputs.IMAGE_WHAT, test=True)
  s = S.ImageSecrets(img)
  assert sorted(s.dec(b) for b in range(256)) == list(range(256))
  if img[0x8A0:0x8A8] in (b'G0H7W11C', b'G0H7W11B'):     # KJ01 boot
    assert s.key_entry == 0x5286 and (s.dec_entry, s.enc_entry) == (0xA00, 0xA34), repr(s)


if __name__ == '__main__':
  for n, f in sorted(globals().items()):
    if n.startswith('test_'):
      try:
        f(); print('ok', n)
      except unittest.SkipTest as e:
        print('skip', n, e)
