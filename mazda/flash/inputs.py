"""Run-time inputs for the Mazda flash tools. The repository ships no firmware, dumps or logs: bring your own.

  SH2A_IMAGE          your EPS code flash image, 0x60000 bytes (CX-5 2022: boot KJ01-3210X-A-00, app KSD5-3210X-C-00).
                      The security-access key and the download cipher are read from it at run time.
  SH2A_SRAM_DUMP      64 KiB RAM snapshot of the EPS, H'FFF80000-H'FFF8FFFF (emulator runs)
  SH2A_EEPROM         32 KiB data flash dump, H'80100000-H'80107FFF (emulator runs)
  MAZDA_TARGET_IMAGE  optional: the image to flash in the emulator end-to-end runs. Default: a copy of SH2A_IMAGE
                      with a few unused bytes changed and the checksums resealed (fix_checksums.py)
  MAZDA_LISTING       optional: a disassembly listing of SH2A_IMAGE, one "address<TAB>instruction" per line, for the
                      assembler cross-check in driver/test_sh2asm.py
  SH2A_DATA           replay logs (pickles you made with sh2a_emu/rlog_extract.py), for the replay checks
"""
import os
import unittest

IMAGE_WHAT = 'your EPS code flash image (0x60000 bytes)'


def path(var):
  v = os.environ.get(var)
  if v and os.path.exists(os.path.expanduser(v)):
    return os.path.expanduser(v)
  return None


def need(var, what):
  """For tools: exit with a clear message when the input is missing."""
  p = path(var)
  if p is None:
    raise SystemExit(f'set {var} to {what} (the repository ships no firmware, dumps or logs; see mazda/flash/README.md)')
  return p


def need_for_test(var, what):
  """For tests: skip (unittest.SkipTest, honoured by pytest) when the input is missing."""
  p = path(var)
  if p is None:
    raise unittest.SkipTest(f'{var} not set: needs {what}')
  return p


def read(var, what, test=False):
  with open(need_for_test(var, what) if test else need(var, what), 'rb') as f:
    return f.read()
