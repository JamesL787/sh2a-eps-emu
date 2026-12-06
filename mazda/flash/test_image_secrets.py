#!/usr/bin/env python3
"""image_secrets.py against a synthetic boot block (no firmware needed) and, with SH2A_IMAGE set, against your image.

The synthetic block (synth.py) is our own SH-2 code: a level 01 key routine with the same shape as the KJ01 one
(secret stored as five immediates into a RAM work buffer, then the 64-step LFSR) and a made-up secret, two in-place
byte routines that are each other's inverse (a made-up substitution), and decoys.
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
import synth  # noqa: E402
from synth import SYN_SECRET, synthetic_image, syn_dec  # noqa: E402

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
  assert img[0x0A1E:0x0A20] == bytes([0xCA, synth.SYN_XOR])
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


def test_synthetic_ccp_key():
  img = synthetic_image()
  assert S.find_ccp_key_const(img) == synth.SYN_CCP_CONST
  k = S.CcpKey(img)
  assert k(b'\x01\x02\x03\x04') == S.ccp_key_formula(b'\x01\x02\x03\x04', synth.SYN_CCP_CONST)
  bad = bytearray(img)
  bad[0x377EA + 29] ^= 0x01                          # the add #imm: a different constant still fits the formula
  assert S.find_ccp_key_const(bytes(bad)) != synth.SYN_CCP_CONST
  bad = bytearray(img)
  bad[0x37878:0x3787C] = b'\x00\x00\x10\x00'          # seed literal no longer a RAM address
  try:
    S.CcpKey(bytes(bad))
  except S.SecretsError:
    pass
  else:
    raise AssertionError('broken CCP routine accepted')


def test_your_image():
  """With SH2A_IMAGE: the key routine and the byte routines of your boot block validate (KJ01: 0x5286, 0xA00/0xA34)."""
  img = inputs.read('SH2A_IMAGE', inputs.IMAGE_WHAT, test=True)
  s = S.ImageSecrets(img)
  assert sorted(s.dec(b) for b in range(256)) == list(range(256))
  if img[0x8A0:0x8A8] in (b'G0H7W11C', b'G0H7W11B'):     # KJ01 boot
    assert s.key_entry == 0x5286 and (s.dec_entry, s.enc_entry) == (0xA00, 0xA34), repr(s)
  if img[0x37F16:0x37F18] in (b'\xe0C', b'\xe0Z'):        # KSD5-3210X app: its CCP key routine fits the formula
    assert len(S.CcpKey(img)(b'\x01\x02\x03\x04')) == 4


if __name__ == '__main__':
  for n, f in sorted(globals().items()):
    if n.startswith('test_'):
      try:
        f(); print('ok', n)
      except unittest.SkipTest as e:
        print('skip', n, e)
