"""
Glue between the CCP client (mazda/flash/ccp/eps_ccp_flash.py) and the strict SH-2A emulator harness
(sh2a_emu/mazda_flash_harness.py). Emulator only: nothing here opens a panda or a CAN device.

  make_harness(img=..., **kw) -> FlashHarness running the REAL boot + app (+ kernel once entered)
  transport(h)                -> Transport on emulated time, rx = 0x6B1 only
  Raw                         -> minimal CCP framing for probes (reference-dumper style)
  factory_*                   -> factories for `eps_ccp_flash.py --execute --transport ccp_emu:factory_stock`
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FLASH = os.path.abspath(os.path.join(HERE, "..", ".."))                       # mazda/flash
EMU = os.path.abspath(os.path.join(FLASH, "..", "..", "sh2a_emu"))
CCPDIR = os.path.join(FLASH, "ccp")
for p in (EMU, CCPDIR, FLASH):
  if p not in sys.path:
    sys.path.insert(0, p)

import inputs  # noqa: E402
import mazda_flash_harness as M  # noqa: E402

# Your image (SH2A_IMAGE); the harness takes SH2A_SRAM_DUMP / SH2A_EEPROM from the environment as well.
IMG = inputs.need("SH2A_IMAGE", inputs.IMAGE_WHAT)
CRO, DTO = 0x6B0, 0x6B1
os.makedirs(os.path.join(HERE, "work"), exist_ok=True)


def target(which="plain"):
  """The image flashed in these runs. plain: MAZDA_TARGET_IMAGE if set, else synth.make_target() of your image with
  changes in blank padding of blocks 0x10000, 0x30000 and 0x50000 (the sum-neutral spare words stay blank).
  neutral: the same made sum-neutral per block with 0x30000 skipped (eps_ccp_flash.sum_neutral)."""
  import synth
  import eps_ccp_flash as C
  stock = open(IMG, "rb").read()
  p = inputs.path("MAZDA_TARGET_IMAGE")
  t = open(p, "rb").read() if p else synth.make_target(stock, spare_at=0x1FFEA, extra={0x5FF7C: 0x5A})
  if which in ("plain", "authority"):
    return t
  if which == "neutral":
    return C.sum_neutral(stock, t, skip_blocks=[0x30000])
  raise ValueError(which)


def make_harness(img=IMG, t_settle=1.0, **kw):
  h = M.FlashHarness(img, **kw)
  if t_settle:
    h.run_for(t_settle)
  return h


def transport(h):
  return h.transport(rx_ids=(DTO,))


class Raw:
  """Reference-dumper framing: counter in byte 1, reply matched on FF xx ctr."""

  def __init__(self, h, tp=None, log=None):
    self.h, self.tp = h, tp or transport(h)
    self.ctr = 0
    self.log = log

  def x(self, body, timeout=0.05, expect=True):
    self.ctr = (self.ctr + 1) & 0xFF
    f = bytearray((bytes(body) + bytes(8))[:8])
    f[1] = self.ctr
    while self.tp.recv(0) is not None:
      pass
    t0 = self.h.now()
    self.tp.send(CRO, bytes(f))
    dl = t0 + timeout
    while self.h.now() < dl:
      r = self.tp.recv(dl - self.h.now())
      if r is None:
        break
      if r[1][0] == 0xFF and r[1][2] == self.ctr:
        if self.log:
          self.log(f"{bytes(f).hex(' ')} -> {r[1].hex(' ')}  ({(self.h.now() - t0) * 1e3:.2f} ms)")
        return r[1]
    if self.log:
      self.log(f"{bytes(f).hex(' ')} -> (no reply in {timeout * 1e3:.0f} ms)")
    return None

  def connect(self):
    return self.x([1, 0, 0x11, 0x17])

  def set_mta(self, a):
    return self.x([2, 0, 0, 0, *a.to_bytes(4, 'big')])

  def upload(self, n=5):
    r = self.x([4, 0, n])
    return None if r is None else r[3:3 + n]

  def short_up(self, a, n):
    r = self.x([0x0F, 0, n, 0, *a.to_bytes(4, 'big')])
    return None if r is None else r[3:3 + n]

  def mta0(self):
    return int.from_bytes(self.short_up(0xFFF80014, 4), 'big')

  def seq_read(self, start, n):
    if self.set_mta(start) is None:
      raise RuntimeError("SET_MTA no reply")
    out = bytearray()
    while len(out) < n:
      k = min(5, n - len(out))
      d = self.upload(k)
      if d is None:
        raise RuntimeError(f"UPLOAD failed at +{len(out):#x}")
      out += d
    return bytes(out)

  def unlock(self, mask):
    import eps_ccp_flash as C
    if C._KEY[0] is None:
      C.use_image(open(IMG, "rb").read())
    r = self.x([0x12, 0, mask])
    if r[3] == 0:
      return r, None
    k = C.ccp_key(r[4:8])
    return r, self.x([0x13, 0, *k])


def ram(h, a, n):
  return h.ram(a, n)


# ------------------------------------------------------------------ factories for the client CLI
def _factory(img, **kw):
  h = make_harness(img, **kw)
  tp = transport(h)
  tp.harness = h
  _factory.last = h
  return tp


def factory_stock():
  return _factory(IMG)
