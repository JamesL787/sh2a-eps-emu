"""Security-access secret and download byte cipher of the CX-5 EPS boot block, taken from YOUR image at run time.

The repository carries neither. Both come out of the firmware image you supply (SH2A_IMAGE), every time, and are
kept only in memory:

  secret   the five bytes the boot's level 01 key routine copies into its work buffer. Found by the shape of that
           routine (five `mov #imm,r0` / `mov.b r0,@(3..7,Rm)` pairs) and validated by EXECUTING the routine on the
           emulator core for a set of seeds and comparing with the generic key algorithm below.
  cipher   the boot applies a byte substitution to download data for 0xC000-0x5FFFF (file form -> flash form) and
           the reverse one to uploads and CRCs. The two routines are found among the code addresses in the boot
           block's literal pools: every candidate is executed on the emulator core as `f(r4 = &byte)` for all 256
           byte values; the pair that are bijections and inverses of each other is the cipher. The direction is
           taken from the call sites: the file->flash routine is called once (the transfer handler), the
           flash->file routine by upload and CRC. On the KJ01 boot they are at 0xA00 and 0xA34.

The key algorithm itself is the generic 24-bit LFSR used across Ford/Mazda-family ECUs (published widely); it is
plain code here. Nothing is written to disk.

    from image_secrets import ImageSecrets
    s = ImageSecrets.from_env()          # or ImageSecrets(open(path, 'rb').read())
    key = s.key(seed3)                   # 27 02 key for a 27 01 seed
    flash = s.dec_bytes(file_bytes)      # file form -> flash form
    file_ = s.enc_bytes(flash_bytes)     # flash form -> file form
"""
import hashlib
import os
import random
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
EMU = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'sh2a_emu')
if EMU not in sys.path:
  sys.path.insert(0, EMU)

BOOT_END = 0x8000                    # KJ01 boot block 0x0000-0x7FFF
RAM, RAM_SIZE = 0xFFF80000, 0x10000
SENTINEL = RAM + 0xFF00              # return address; the core stops here
STACK = RAM + 0xFE00
BYTE_AT = RAM + 0xFD00               # cipher routines transform the byte at r4 in place
KEY_OUT = RAM + 0xFD10


class SecretsError(Exception):
  """The image does not contain what the KJ01 boot is expected to contain, or it did not validate."""


# ------------------------------------------------------------------------------ generic algorithms (no secrets)
def lfsr_key(seed, secret):
  """Generic Ford/Mazda-family 24-bit LFSR seed/key: 3-byte seed + 5-byte secret, 64 steps, bits LSB first."""
  buf = bytes(seed) + bytes(secret)
  if len(buf) != 8:
    raise ValueError('seed must be 3 bytes and secret 5 bytes')
  t = 0xC541A9
  for i in range(64):
    c = ((buf[i >> 3] >> (i & 7)) & 1) ^ (t & 1)
    t = (t >> 1) | (c << 23)
    if c:
      t ^= 0x109028
  return bytes([(t >> 4) & 0xFF, ((t >> 8) & 0xF0) | ((t >> 20) & 0x0F), ((t << 4) & 0xF0) | ((t >> 16) & 0x0F)])


def crc16(data, crc=0xFFFF):
  """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no final xor): what the boot reports after 37 and FF01."""
  for b in data:
    crc ^= b << 8
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
  return crc


# ------------------------------------------------------------------------------ emulator-core calls
def _words(img, lo=0, hi=BOOT_END):
  return [(a, int.from_bytes(img[a:a + 2], 'big')) for a in range(lo, hi, 2)]


class _Core:
  """The bare SH-2A core (no peripherals) with the boot block mapped read-only and a scratch RAM."""

  def __init__(self, img):
    import sh2a
    self.c = sh2a.CPU(flat=False, exceptions=False)
    self.c.add_region(0, bytes(img[:BOOT_END]), readonly=True)
    self.c.add_region(RAM, b'', size=RAM_SIZE)
    self.c.stops([SENTINEL])

  def call(self, entry, r4, max_steps=50000):
    """Run entry(r4) until it returns to SENTINEL. -> (ok, writes outside the stack)."""
    c = self.c
    c.s.status = 0
    c.s.steps = 0
    c.s.pc, c.s.pr, c.s.r[15], c.s.r[4] = entry, SENTINEL, STACK, r4
    c.wlog_on(256)
    c.run(max_steps)
    ok = c.status_name == 'stop_pc' and c.s.pc == SENTINEL and c.s.r[15] == STACK
    w = [(a, n, v) for a, n, v in c.wlog() if not (STACK - 0x100 <= a < STACK)]
    return ok, w


def _byte_routine_table(core, entry, probe=None):
  """Execute entry(&b) for every byte b (or the probe values); -> 256-entry table, or None if it is not an
  in-place byte routine (returns normally and writes nothing but the one byte)."""
  out = []
  for b in (range(256) if probe is None else probe):
    core.c.write(BYTE_AT, 1, b)
    ok, w = core.call(entry, BYTE_AT, max_steps=200)
    if not ok or any(a != BYTE_AT or n != 1 for a, n, v in w):
      return None
    out.append(core.c.read(BYTE_AT, 1))
  return out


# ------------------------------------------------------------------------------ secret
def find_secret(img):
  """-> (secret, entry of the key routine, work buffer address). Shape: within one routine, `mov #imm,r0` followed
  (at most one instruction later) by `mov.b r0,@(d,Rm)` for d = 3, 4, 5, 6, 7 in order, same Rm."""
  ws = _words(img)
  hits = []
  for i in range(len(ws)):
    got, m, j = [], None, i
    while len(got) < 5 and j < len(ws):
      a, w = ws[j]
      if w & 0xFF00 != 0xE000:                           # mov #imm,r0
        break
      imm = w & 0xFF
      k = j + 1
      if k < len(ws) and ws[k][1] & 0xFF00 != 0x8000:   # one unrelated instruction allowed in between
        k += 1
      if k >= len(ws) or ws[k][1] & 0xFF00 != 0x8000:   # mov.b r0,@(d,Rm)
        break
      rm, d = (ws[k][1] >> 4) & 0xF, ws[k][1] & 0xF
      if d != 3 + len(got) or (m is not None and rm != m):
        break
      m = rm
      got.append(imm)
      j = k + 1
    if len(got) == 5:
      hits.append((ws[i][0], bytes(got), m))
  if len(hits) != 1:
    raise SecretsError(f'expected one level 01 key routine in the boot block, found {len(hits)}')
  at, secret, m = hits[0]
  entry = None                                           # prologue: mov.l Rn,@-r15 ... sts.l pr,@-r15
  for a in range(at - 2, max(0, at - 0x40), -2):
    if int.from_bytes(img[a:a + 2], 'big') == 0x4F22:
      entry = a
      while entry >= 2 and int.from_bytes(img[entry - 2:entry], 'big') & 0xFF0F == 0x2F06:
        entry -= 2
      break
  if entry is None:
    raise SecretsError('key routine prologue not found')
  buf = None                                             # mov.l @(disp,pc),Rm loads the work buffer address
  for a in range(at - 2, entry - 2, -2):
    w = int.from_bytes(img[a:a + 2], 'big')
    if w & 0xF000 == 0xD000 and (w >> 8) & 0xF == m:
      lit = (a & ~3) + 4 + (w & 0xFF) * 4
      buf = int.from_bytes(img[lit:lit + 4], 'big')
      break
  if buf is None or not RAM <= buf < RAM + RAM_SIZE - 0x10:
    raise SecretsError('key routine work buffer not found')
  return secret, entry, buf


def emulated_key(core, entry, buf, seed):
  """Run the image's own key routine: seed in work buffer bytes 0-2, r4 = output pointer."""
  for k in range(3):
    core.c.write(buf + k, 1, seed[k])
  ok, _ = core.call(entry, KEY_OUT)
  if not ok:
    raise SecretsError(f'key routine did not return ({core.c.status_name})')
  return bytes(core.c.read(KEY_OUT + k, 1) for k in range(3))


# ------------------------------------------------------------------------------ cipher
def _literal_code_refs(img):
  """Code addresses in the boot block's literal pools: aligned 32-bit words pointing into the boot block."""
  refs = {}
  for a in range(0, BOOT_END, 4):
    v = int.from_bytes(img[a:a + 4], 'big')
    if 0x400 <= v < BOOT_END and not v & 1:
      refs.setdefault(v, []).append(a)
  return refs


def find_cipher(img, core=None):
  """-> (dec table file->flash, enc table flash->file, (dec entry, enc entry))."""
  core = core or _Core(img)
  refs = _literal_code_refs(img)
  probe = (0x00, 0x01, 0x02, 0x03, 0x5A, 0xA5, 0xFE, 0xFF)
  cands = {}
  for entry in sorted(refs):
    t = _byte_routine_table(core, entry, probe)
    if t is None or len(set(t)) != len(probe) or t == list(probe):
      continue
    full = _byte_routine_table(core, entry)
    if full is not None and sorted(full) == list(range(256)):
      cands[entry] = full
  pairs = [(f, g) for f in cands for g in cands if f < g and all(cands[g][cands[f][b]] == b for b in range(256))]
  if len(pairs) != 1:
    raise SecretsError(f'expected one pair of inverse byte routines in the boot block, found {len(pairs)}')
  f, g = pairs[0]
  nf, ng = len(refs[f]), len(refs[g])
  if nf == ng:
    raise SecretsError('cannot tell the download direction from the call sites')
  dec, enc = (f, g) if nf < ng else (g, f)
  return cands[dec], cands[enc], (dec, enc)


# ------------------------------------------------------------------------------ CCP application key
# The KSD5 application answers CCP UNLOCK with a key from a small routine (entry below; seed and key buffers through
# the two literals after it). Its shape: t = ~s0 + ~s1 + s2 + s3 + C (bytes), n = ~t & 0xFFFF,
# key = n >> 8, n & 0xFF, (k0 + k1) >> 8, (k0 + k1) & 0xFF. C is application data and is not stored here: it is
# solved from the routine's output on the image and the whole formula is then checked against the routine.
CCP_KEY_ENTRY, CCP_SEED_LIT, CCP_KEY_LIT = 0x377EA, 0x37878, 0x3787C     # KSD5-3210X-C-00


def ccp_key_formula(seed, const):
  s0, s1, s2, s3 = seed
  t = ((~s0) & 0xFF) + ((~s1) & 0xFF) + s2 + s3 + const
  n = (~t) & 0xFFFF
  k0, k1 = n >> 8, n & 0xFF
  return bytes([k0, k1, ((k0 + k1) >> 8) & 0xFF, (k0 + k1) & 0xFF])


def find_ccp_key_const(img, n_checks=32):
  """Run the application's CCP key routine on the bare core and solve for its constant. -> const."""
  import sh2a
  img = bytes(img)
  if len(img) < CCP_KEY_LIT + 4:
    raise SecretsError('image has no application area')
  seed_at, key_at = struct.unpack_from('>II', img, CCP_SEED_LIT)
  if not all(RAM <= a and a + 4 <= RAM + RAM_SIZE and not (STACK - 0x200 <= a < SENTINEL + 0x10) for a in (seed_at, key_at)):
    raise SecretsError('no CCP key routine at %#x (its literals are not RAM addresses)' % CCP_KEY_ENTRY)
  c = sh2a.CPU(flat=False, exceptions=False)
  c.add_region(0, img, readonly=True)
  c.add_region(RAM, b'', size=RAM_SIZE)
  c.stops([SENTINEL])
  rng = random.Random(0x6B1)
  const = None
  for _ in range(n_checks):
    seed = bytes(rng.randrange(256) for _ in range(4))
    for i, b in enumerate(seed):
      c.write(seed_at + i, 1, b)
    c.s.status, c.s.steps = 0, 0
    c.s.pc, c.s.pr, c.s.r[15] = CCP_KEY_ENTRY, SENTINEL, STACK
    c.run(5000)
    if not (c.status_name == 'stop_pc' and c.s.pc == SENTINEL and c.s.r[15] == STACK):
      raise SecretsError('CCP key routine at %#x did not return' % CCP_KEY_ENTRY)
    key = bytes(c.read(key_at + i, 1) for i in range(4))
    if const is None:
      t = (~((key[0] << 8) | key[1])) & 0xFFFF
      const = t - (((~seed[0]) & 0xFF) + ((~seed[1]) & 0xFF) + seed[2] + seed[3])
      if not 0 <= const <= 0xFFFF:
        raise SecretsError('CCP key routine output does not fit the expected formula')
    if ccp_key_formula(seed, const) != key:
      raise SecretsError('CCP key routine output does not fit the expected formula')
  return const


class CcpKey:
  """CCP UNLOCK key of one application image (see find_ccp_key_const). Holds the constant in memory only."""

  def __init__(self, img):
    self._const = find_ccp_key_const(img)

  def __call__(self, seed):
    return ccp_key_formula(bytes(seed), self._const)

  def __repr__(self):
    return 'CcpKey(routine %#x)' % CCP_KEY_ENTRY


# ------------------------------------------------------------------------------ the object the tools use
class ImageSecrets:
  """Secret and cipher of one image, validated on construction. Holds them in memory only; repr shows no secret."""

  N_KEY_CHECKS = 32

  def __init__(self, img):
    img = bytes(img)
    if len(img) < BOOT_END:
      raise SecretsError('image shorter than the boot block')
    self.image_sha256 = hashlib.sha256(img).hexdigest()
    core = _Core(img)
    self._secret, self.key_entry, self.key_buffer = find_secret(img)
    rng = random.Random(0x6B0)
    for _ in range(self.N_KEY_CHECKS):
      seed = bytes(rng.randrange(256) for _ in range(3))
      if emulated_key(core, self.key_entry, self.key_buffer, seed) != lfsr_key(seed, self._secret):
        raise SecretsError('the image key routine and the LFSR algorithm disagree')
    self._dec, self._enc, (self.dec_entry, self.enc_entry) = find_cipher(img, core)
    self._dec_t = bytes(self._dec)
    self._enc_t = bytes(self._enc)
    if not (sorted(self._dec) == list(range(256)) and all(self._enc[self._dec[b]] == b for b in range(256))
            and all(self._dec[self._enc[b]] == b for b in range(256))):
      raise SecretsError('cipher tables are not mutual inverses')

  @classmethod
  def from_path(cls, path):
    with open(os.path.expanduser(path), 'rb') as f:
      return cls(f.read())

  @classmethod
  def from_env(cls, var='SH2A_IMAGE'):
    p = os.environ.get(var)
    if not p or not os.path.exists(os.path.expanduser(p)):
      raise SystemExit(f'set {var} to your EPS flash image: the key and the download cipher are read from it '
                       '(the repository does not carry them)')
    return cls.from_path(p)

  def __repr__(self):
    return (f'ImageSecrets(image {self.image_sha256[:16]}, key routine {self.key_entry:#x}, '
            f'cipher {self.dec_entry:#x}/{self.enc_entry:#x})')

  def key(self, seed):
    return lfsr_key(seed, self._secret)

  def dec(self, b):
    return self._dec[b]

  def enc(self, b):
    return self._enc[b]

  def dec_bytes(self, data):
    return bytes(data).translate(self._dec_t)

  def enc_bytes(self, data):
    return bytes(data).translate(self._enc_t)


if __name__ == '__main__':
  s = ImageSecrets.from_path(sys.argv[1]) if len(sys.argv) > 1 else ImageSecrets.from_env()
  print(s)
  print('key routine validated against the LFSR algorithm for', ImageSecrets.N_KEY_CHECKS, 'seeds; cipher tables are '
        'inverse bijections')
