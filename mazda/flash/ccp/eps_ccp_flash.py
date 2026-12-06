#!/usr/bin/env python3
"""
CCP programming client for the CX-5 EPS (app KSD5-3210X-C, boot KJ01-3210X-A, CCP kernel G0H7W21A at 0x8000).
Read CCP_ROUTE.md first. This file has NO CAN backend: it talks to an abstract Transport. Without --execute and a
--transport factory it only prints the frame plan, produced by running against kernel_model.py.

  eps_ccp_flash.py plan    --base BASE --target PATCHED --unit-dump DUMP [--sum-neutral --skip-block 0x30000]
  eps_ccp_flash.py restore --patched PATCHED --unit-dump DUMP --current-dump NOW   (plan for writing DUMP back)
  eps_ccp_flash.py neutral BASE PATCHED OUT [--skip-block 0x30000]      (write a sum-neutral image)
  ... --execute --transport pkg.module:factory                           (emulator only, next phase)

Hard rules built in:
  - no erase or program below 0xC000 or at/above 0x60000 (planner, client and a frame-level firewall);
  - no DNLOAD / DNLOAD_6 / MOVE or any command outside a fixed list is ever sent;
  - CLEAR_MEMORY only after MTA0 has been read back (SHORT_UP 0xFFF80014) and equals the intended block;
  - refuses to run unless the unit's own dump equals the base image on every block that will be rewritten.
"""
import argparse
import hashlib
import importlib
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import image_secrets  # noqa: E402
from dataclasses import dataclass, field

CRO_ID, DTO_ID = 0x6B0, 0x6B1
STATION = 0x1711            # sent little-endian = bytes 11 17, as the known keyless CCP dumpers do
FLASH_SIZE = 0x60000
FLASH_MIN = 0xC000
PAGE = 0x100

RAM_MTA0 = 0xFFF80014       # CCP state 0xFFF80008 + 0xC [read 0x96FE]
RAM_COUNT = 0xFFF87100      # u16 bytes in page buffer [read 0x9A1A]
RAM_PAGE = 0xFFF87104       # u32 current page (P/E alias after a flush) [read 0x9A42]
RAM_PWR = 0xFFF8A85D        # byte 1 of power-status struct 0xFFF8A85C; bit1 blocks CLEAR_MEMORY [read 0x39DFA]

CONNECT, SET_MTA, DNLOAD, UPLOAD, TEST, DISCONNECT = 0x01, 0x02, 0x03, 0x04, 0x05, 0x07
BUILD_CHKSUM, SHORT_UP, CLEAR_MEMORY, GET_SEED, UNLOCK = 0x0E, 0x0F, 0x10, 0x12, 0x13
EXCHANGE_ID, PROGRAM, GET_VERSION, PROGRAM_6, DNLOAD_6 = 0x17, 0x18, 0x1B, 0x22, 0x23
ALLOWED = {CONNECT, SET_MTA, UPLOAD, TEST, BUILD_CHKSUM, SHORT_UP, CLEAR_MEMORY, GET_SEED, UNLOCK,
           EXCHANGE_ID, PROGRAM, GET_VERSION, PROGRAM_6}
MTA_WRITERS = {CLEAR_MEMORY, PROGRAM, PROGRAM_6}

# Erase regions the client reasons about (boot table 0x5AA0 [read]; FCU geometry itself [inferred]).
REGIONS = [(0x0000, 0x8000), (0x8000, 0x4000), (0xC000, 0x2000), (0xE000, 0x2000)] + \
          [(a, 0x10000) for a in range(0x10000, FLASH_SIZE, 0x10000)]
KEY_WORDS = (0xC000, 0x5FFFE)
SUM_ADDR = 0x5FF80
# Spare words for sum neutrality: 0xFFFF in the stock image, no code or data reference found
# (datarefs.tsv / listing.txt), inside the 0xC000-0x5FF7F sum, outside both CRC-32 regions.
SPARE_WORDS = {0x10000: 0x1FFE8, 0x50000: 0x5FF7E}

T_CMD = 0.05                # reference script: 50 ms, 6 retries
RETRIES = 6
T_ENTRY = 10.0              # app CLEAR_MEMORY -> NVM write -> kernel init -> erase -> first DTO
T_ERASE = 6.0               # kernel erase timeout 3125 x delay(1000) [read 0x9B6A] ~3.1 s + margin
T_FLUSH = 0.2               # kernel program timeout 18 x delay(1000) [read 0x9A66]
T_END = 0.5
RACE_DELAY = 0.006


class Transport:
  """Abstract CAN transport. Implement these four for a real bus or an emulator."""

  def send(self, arb_id: int, data: bytes):
    raise NotImplementedError

  def recv(self, timeout_s: float):
    """Return (arb_id, data) or None after timeout_s."""
    raise NotImplementedError

  def now(self) -> float:
    raise NotImplementedError

  def sleep(self, s: float):
    raise NotImplementedError


class GuardError(Exception):
  pass


class RefuseError(Exception):
  pass


class CcpError(Exception):
  def __init__(self, msg, err=None):
    super().__init__(msg)
    self.err = err


class NoResponse(CcpError):
  pass


class FatalStop(Exception):
  """Stop now and keep the ECU powered: a human has to look."""


INDIRECT_LO, INDIRECT_HI = 0x5FC00, 0x5FE00   # app SET_MTA here yields a RAM pointer (table ends at 0x5FDEF)


def check_flash_range(lo, size=1):
  if lo < FLASH_MIN or lo + size > FLASH_SIZE or size <= 0:
    raise GuardError(f'refusing flash access {lo:#x}+{size:#x}: outside 0x{FLASH_MIN:X}-0x{FLASH_SIZE - 1:X}')


class GuardedTransport(Transport):
  """Frame-level firewall, independent of the client's logic.

  - only commands in ALLOWED leave; UPLOAD/SHORT_UP/PROGRAM sizes <= 5;
  - tracks MTA0 from SET_MTA and every MTA0-advancing command;
  - PROGRAM / PROGRAM_6 only with a tracked MTA0 in [0xC000, 0x60000);
  - CLEAR_MEMORY only when the last SET_MTA address is in range AND a SHORT_UP of 0xFFF80014 answered with exactly
    that address afterwards (catches the app's 0x10000-0x3FFFF -> 0x5xxxx alias and the 0x5FC00 RAM indirection)."""

  def __init__(self, inner):
    self.inner = inner
    self.mta0 = None
    self.verified = None
    self.set_addr = None           # address of the last SET_MTA, cleared by any command that moves MTA0
    self.pending_readback = None   # ctr of a SHORT_UP(RAM_MTA0)
    self.log = []

  def send(self, arb_id, data):
    data = bytes(data)
    if arb_id != CRO_ID or len(data) != 8:
      raise GuardError(f'refusing frame {arb_id:#x} {data.hex()}')
    cmd, ctr = data[0], data[1]
    if cmd not in ALLOWED:
      raise GuardError(f'refusing command {cmd:#04x}')
    if cmd in (UPLOAD, SHORT_UP, PROGRAM) and data[2] > 5:
      raise GuardError('size > 5')
    if cmd == SET_MTA:
      self.mta0 = int.from_bytes(data[4:8], 'big')
      self.set_addr = self.mta0
      self.verified = None
    elif cmd == SHORT_UP:
      addr = int.from_bytes(data[4:8], 'big')
      self.pending_readback = ctr if (addr == RAM_MTA0 and data[2] == 4) else None
    elif cmd == UPLOAD:
      if self.mta0 is not None:
        self.mta0 += data[2]
      self.verified = self.set_addr = None
    elif cmd in (PROGRAM, PROGRAM_6):
      n = 6 if cmd == PROGRAM_6 else data[2]
      if self.mta0 is None:
        raise GuardError('PROGRAM with unknown MTA0')
      if n:
        check_flash_range(self.mta0, n)
        self.mta0 += n
      self.verified = self.set_addr = None
    elif cmd == CLEAR_MEMORY:
      if self.mta0 is None:
        raise GuardError('CLEAR_MEMORY with unknown MTA0')
      check_flash_range(self.mta0)
      # The read-back must equal the address that was SET, not merely the tracker (which the read-back resyncs):
      # with CAL locked the app turns SET_MTA 0x10000 into MTA0 0x50000 [tested in the emulator: the real kernel then
      # erases 0x50000].
      if self.set_addr is None or self.verified != self.set_addr or self.mta0 != self.set_addr:
        raise GuardError(f'CLEAR_MEMORY without a matching MTA0 read-back (SET_MTA {self.set_addr}, '
                         f'read back {self.verified})')
    elif cmd in (EXCHANGE_ID,):
      self.mta0, self.verified, self.set_addr = None, None, None
    self.log.append(data)
    self.inner.send(arb_id, data)

  def recv(self, timeout_s):
    r = self.inner.recv(timeout_s)
    if r is not None and self.pending_readback is not None:
      _, d = r
      if len(d) >= 7 and d[0] == 0xFF and d[1] == 0 and d[2] == self.pending_readback:
        self.verified = int.from_bytes(d[3:7], 'big')
        self.mta0 = self.verified          # resync the tracker with the ECU's real MTA0
        self.pending_readback = None
    return r

  def now(self):
    return self.inner.now()

  def sleep(self, s):
    self.inner.sleep(s)


_KEY = [None]


def use_image(img):
  """Take the CCP UNLOCK key routine from img's application (image_secrets.CcpKey): the key's constant is not
  stored in this repository."""
  try:
    _KEY[0] = image_secrets.CcpKey(bytes(img))
  except image_secrets.SecretsError as e:
    raise RefuseError(f'cannot read the CCP key routine from the image: {e}')
  return _KEY[0]


def ccp_key(seed):
  """App CCP UNLOCK key, routine 0x377EA [read 0x377EA-0x3785C], constant taken from the image (use_image)."""
  if _KEY[0] is None:
    raise RefuseError('no image loaded: call eps_ccp_flash.use_image(image) first')
  return _KEY[0](seed)


class Ccp:
  def __init__(self, transport, log=print):
    self.t = transport
    self.ctr = 0
    self.log = log

  def _drain(self):
    while self.t.recv(0) is not None:
      pass

  def xfer(self, body, timeout=T_CMD, retries=RETRIES, allow_err=False, expect=1):
    """Send a CRO, wait for `FF err ctr`. Retries only for idempotent commands (caller decides).
    expect=2 also waits for a second DTO with the same ctr (PROGRAM size 0)."""
    last = None
    for _ in range(retries):
      self.ctr = (self.ctr + 1) & 0xFF
      c = self.ctr
      frame = bytearray((bytes(body) + bytes(8))[:8])
      frame[1] = c
      self._drain()
      self.t.send(CRO_ID, bytes(frame))
      got = []
      deadline = self.t.now() + timeout
      while self.t.now() < deadline:
        r = self.t.recv(max(0.0, deadline - self.t.now()))
        if r is None:
          break
        arb, d = r
        if arb != DTO_ID or len(d) < 3 or d[0] != 0xFF or d[2] != c:
          continue          # stale reply to an earlier ctr, or DAQ
        got.append(bytes(d))
        if len(got) >= expect:
          break
      if got:
        d = got[0]
        if d[1] != 0 and not allow_err:
          raise CcpError(f'CCP cmd {body[0]:#04x} error {d[1]:#04x}', d[1])
        return d
      last = c
    raise NoResponse(f'no reply to cmd {body[0]:#04x} (ctr {last})')

  # --- commands ---
  def connect(self):
    return self.xfer([CONNECT, 0, STATION & 0xFF, STATION >> 8], retries=4)

  def test(self, retries=4, timeout=T_CMD):
    return self.xfer([TEST, 0, STATION & 0xFF, STATION >> 8], retries=retries, timeout=timeout)

  def exchange_id(self):
    d = self.xfer([EXCHANGE_ID, 0, 0, 0, 0, 0, 0, 0])
    return {'id_len': d[3], 'type': d[4], 'avail': d[5], 'prot': d[6]}

  def version(self):
    d = self.xfer([GET_VERSION, 0, 2, 1])
    return d[3], d[4]

  def unlock(self, mask):
    d = self.xfer([GET_SEED, 0, mask])
    if d[3] == 0:
      return True                     # already unlocked / not protected
    key = ccp_key(d[4:8])
    d = self.xfer([UNLOCK, 0, *key], retries=1)
    return bool(d[3] & mask)

  def set_mta(self, addr):
    self.xfer([SET_MTA, 0, 0, 0, *addr.to_bytes(4, 'big')])

  def short_up(self, addr, n):
    if n > 5:
      raise GuardError('SHORT_UP n > 5')
    d = self.xfer([SHORT_UP, 0, n, 0, *addr.to_bytes(4, 'big')])
    return d[3:3 + n]

  def read_u32(self, addr):
    return int.from_bytes(self.short_up(addr, 4), 'big')

  def read_mta0(self):
    return self.read_u32(RAM_MTA0)

  def upload_seq(self, addr, n, verify_mta=True):
    """Read n bytes starting at addr: one SET_MTA (read back), then UPLOAD x5. A lost UPLOAD reply restarts from a
    fresh SET_MTA at the current offset (UPLOAD post-increments MTA0, so it is never retried in place)."""
    out = bytearray()
    while len(out) < n:
      want = addr + len(out)
      # Never SET_MTA into the app's indirection window: start below it and read through (the first call and every
      # restart after a lost frame). The bytes before `want` are read again and dropped.
      a = INDIRECT_LO - PAGE if INDIRECT_LO <= want < INDIRECT_HI else want
      self.set_mta(a)
      if verify_mta:
        got = self.read_mta0()
        if got != a:
          raise RefuseError(f'MTA0 read back {got:#x} after SET_MTA {a:#x}: address translation active '
                            '(app alias 0x10000-0x3FFFF -> 0x5xxxx needs CAL unlocked; never SET_MTA into '
                            '0x5FC00-0x5FDEF in the app)')
      skip = want - a
      try:
        while len(out) < n:
          k = min(5, skip) if skip else min(5, n - len(out))
          d = self.xfer([UPLOAD, 0, k], retries=1)
          if skip:
            skip -= k
          else:
            out += d[3:3 + k]
      except NoResponse:
        continue
    return bytes(out)

  def chksum(self, addr, size):
    if addr % 128 or size % 128:
      raise GuardError('BUILD_CHKSUM works in 128-byte strides: align address and size')
    self.set_mta(addr)
    d = self.xfer([BUILD_CHKSUM, 0, *size.to_bytes(4, 'big')], timeout=1.0)
    return (d[4] << 8) | d[5]


# ---------------------------------------------------------------- images
def word(img, a):
  return (img[a] << 8) | img[a + 1]


def word_sum(img, lo, hi):
  return sum(word(img, a) for a in range(lo, hi, 2)) & 0xFFFF


def crc32_bzip2(data):
  c = 0xFFFFFFFF
  for b in data:
    c ^= b << 24
    for _ in range(8):
      c = ((c << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if c & 0x80000000 else (c << 1) & 0xFFFFFFFF
  return c ^ 0xFFFFFFFF


def byte_sum(img, lo, n):
  return sum(img[lo:lo + n]) & 0xFFFF


def check_image(img):
  """Every stored check: CRC A, CRC B, 16-bit word sum, validity words (see ../fix_checksums.py)."""
  r = {
    'crc_a': crc32_bzip2(img[0xC000:0x10000]) == int.from_bytes(img[0x1FFE0:0x1FFE4], 'big'),
    'crc_b': crc32_bzip2(img[0x10000:0x1FFE0]) == int.from_bytes(img[0x1FFE4:0x1FFE8], 'big'),
    'sum': word_sum(img, 0xC000, SUM_ADDR) == word(img, SUM_ADDR),
    'key': word(img, 0xC000) == 0x4837 and word(img, 0x5FFFE) in (0xB7C8, 0x4837),
  }
  r['ok'] = all(r.values())
  return r


def region_of(addr):
  for lo, size in REGIONS:
    if lo <= addr < lo + size:
      return lo, size
  raise GuardError(f'{addr:#x} outside flash')


def differing_regions(a, b):
  out = []
  for lo, size in REGIONS:
    if a[lo:lo + size] != b[lo:lo + size]:
      out.append((lo, size))
  for lo, size in out:
    check_flash_range(lo, size)
  return out


def sum_neutral(base, target, skip_blocks=(), spare=SPARE_WORDS):
  """Return a copy of target in which every 64 KB block has the same 16-bit word sum as in base, the word at 0x5FF80
  equals base's, and blocks in skip_blocks are reverted to base. Then any mix of complete base/target blocks passes
  the start-up sum check 0x5CF50, so a power loss BETWEEN blocks leaves an app that starts and answers CCP."""
  out = bytearray(target)
  for blk in skip_blocks:
    out[blk:blk + 0x10000] = base[blk:blk + 0x10000]
  out[SUM_ADDR:SUM_ADDR + 2] = base[SUM_ADDR:SUM_ADDR + 2]
  for lo, size in differing_regions(base, out):
    if lo not in spare:
      raise RefuseError(f'block {lo:#x} differs and has no spare word for sum neutrality; skip it or extend SPARE_WORDS')
    s = spare[lo]
    if word(base, s) != 0xFFFF or word(target, s) != 0xFFFF:
      raise RefuseError(f'spare word {s:#x} is not 0xFFFF')
    hi = min(lo + size, SUM_ADDR)
    out[s:s + 2] = b'\xff\xff'
    delta = (word_sum(base, lo, hi) - word_sum(out, lo, hi)) & 0xFFFF
    c = (0xFFFF + delta) & 0xFFFF
    out[s:s + 2] = c.to_bytes(2, 'big')
    assert word_sum(out, lo, hi) == word_sum(base, lo, hi)
  chk = check_image(out)
  if not chk['ok']:
    raise RefuseError(f'sum-neutral image fails its checks: {chk}')
  return bytes(out)


def sha256(b):
  return hashlib.sha256(b).hexdigest()


# ---------------------------------------------------------------- flasher
@dataclass
class Options:
  precheck: str = 'pages'          # 'pages' (differing + first/last page of each block) or 'full'
  race_entry: bool = False         # send TEST right behind CLEAR_MEMORY (see CCP_ROUTE.md 6)
  race_only: bool = False          # qualification: enter the kernel by the race and stop (no erase wanted)
  end_session: bool = False        # PROGRAM size 0 at the end. Off: it erases the whole 2 KB data-flash block
                                   # 0x80107000 with the external watchdog unfed for ~70 ms (integration/ccp/RESULTS.md);
                                   # end the session with a power cycle instead
  block_attempts: int = 2
  allow_relay_on: bool = False


@dataclass
class Report:
  log: list = field(default_factory=list)
  erased: list = field(default_factory=list)
  extra_rewrites: list = field(default_factory=list)
  pages_programmed: int = 0
  entered_kernel_by: str = ''
  done: bool = False


class Flasher:
  """Bring the regions that differ between `src` (what the ECU holds) and `dst` into the `dst` state.

  unit_dump: verified dump of THIS unit. Refuses unless unit_dump equals src on every region that will be rewritten.
  Planning is state-based: the ECU is surveyed (app: UPLOAD of selected pages; kernel: BUILD_CHKSUM per page), so
  the same call resumes after a lost link, a crashed host or a power loss between blocks."""

  def __init__(self, transport, src, dst, unit_dump, options=None, log=print):
    if len(src) != FLASH_SIZE or len(dst) != FLASH_SIZE or len(unit_dump) != FLASH_SIZE:
      raise RefuseError('images must be 0x60000 bytes')
    self.src, self.dst = bytes(src), bytes(dst)
    use_image(self.src)                 # the app that answers UNLOCK is the one in src
    self.o = options or Options()
    self.rep = Report()
    self._log = log
    chk = check_image(self.dst)
    if not chk['ok']:
      raise RefuseError(f'target image fails its own checks: {chk}')
    self.plan = differing_regions(self.src, self.dst)
    if not self.plan:
      raise RefuseError('nothing differs')
    for lo, size in self.plan:
      if unit_dump[lo:lo + size] != self.src[lo:lo + size]:
        raise RefuseError(f'unit dump differs from the base image in {lo:#x}-{lo + size - 1:#x}: rebuild the patch '
                          'on this unit\'s own dump')
    if unit_dump[:0xC000] != self.src[:0xC000]:
      self.log('note: unit dump differs from base below 0xC000 (boot/kernel); not touched, but check why')
    # validity-word pages go last within their block
    self.guard = transport if isinstance(transport, GuardedTransport) else GuardedTransport(transport)
    self.ccp = Ccp(self.guard, log=self.log)
    self.unit = bytes(unit_dump)
    self.expect = bytearray(unit_dump)    # what we believe the flash holds now
    self.mode = None

  def log(self, s):
    self.rep.log.append(s)
    if self._log:
      self._log(s)

  # ------------- helpers
  def _pages(self, lo, size):
    pages = [p for p in range(lo, lo + size, PAGE) if self.dst[p:p + PAGE] != b'\xff' * PAGE]
    last = [p for p in pages if any(p <= k < p + PAGE for k in KEY_WORDS)]
    return [p for p in pages if p not in last] + last

  def _diff_pages(self, lo, size):
    return [p for p in range(lo, lo + size, PAGE) if self.src[p:p + PAGE] != self.dst[p:p + PAGE]]

  def _identify(self):
    try:
      self.ccp.connect()
    except NoResponse:
      self.ccp.test()
    ex = self.ccp.exchange_id()
    if ex['id_len'] == 10 and ex['avail'] == 0x41:
      return 'kernel'
    if ex['id_len'] == 8 and ex['avail'] == 0x43:   # "MC_J53  " (8 bytes) [tested: emulator, real app code]
      return 'app'
    raise FatalStop(f'unknown CCP slave {ex}')

  # ------------- app phase
  def _app_survey(self):
    """Classify each planned region as 'src' / 'dst' from UPLOAD reads. Needs CAL unlocked (else SET_MTA into
    0x10000-0x3FFFF is redirected to 0x5xxxx; read-back catches it)."""
    state = {}
    for lo, size in self.plan:
      if self.o.precheck == 'full':
        pages = list(range(lo, lo + size, PAGE))
      else:
        pages = sorted(set(self._diff_pages(lo, size) + [lo, lo + size - PAGE]))
      seen = set()
      for p in pages:
        data = self.ccp.upload_seq(p, PAGE)      # upload_seq keeps SET_MTA out of the indirection table
        if data == self.src[p:p + PAGE] and data == self.dst[p:p + PAGE]:
          continue
        if data == self.src[p:p + PAGE]:
          seen.add('src')
        elif data == self.dst[p:p + PAGE]:
          seen.add('dst')
        else:
          raise RefuseError(f'page {p:#x} on the ECU matches neither image: stop, dump the unit again')
      if len(seen) > 1:
        raise RefuseError(f'region {lo:#x} is a mix of both images while the app runs: stop')
      state[lo] = seen.pop() if seen else 'src'
      self.log(f'app survey {lo:#07x}: {state[lo]}')
      if state[lo] == 'dst':
        self.expect[lo:lo + size] = self.dst[lo:lo + size]
    return state

  def _enter_kernel(self, first_block):
    pwr = self.ccp.short_up(RAM_PWR, 1)[0]
    if pwr & 0x02 and not self.o.allow_relay_on:
      raise RefuseError(f'0xFFF8A85D = {pwr:#04x}: bit1 set, the app would refuse CLEAR_MEMORY (0x33). '
                        'Motor relay on? Ignition on, engine off, wait.')
    self.ccp.set_mta(first_block)
    got = self.ccp.read_mta0()
    if got != first_block:
      raise RefuseError(f'MTA0 read back {got:#x}, wanted {first_block:#x}; NOT sending CLEAR_MEMORY')
    self.log(f'entering kernel: CLEAR_MEMORY at {first_block:#x} through the app')
    self.ccp.ctr = (self.ccp.ctr + 1) & 0xFF
    cm_ctr = self.ccp.ctr
    self.guard.send(CRO_ID, bytes([CLEAR_MEMORY, cm_ctr, 0, 1, 0, 0, 0, 0]))
    test_ctr = None
    if self.o.race_entry:
      # The app takes one CRO per main-loop pass from a single RCAN mailbox: a TEST sent at once would overwrite the
      # CLEAR_MEMORY before the app reads it. Wait 1.5 passes (4 ms tick), then send TEST so that it lands in
      # 0xFFF80000 before the NVM write-complete callback jumps to 0x88B2. Needs an NVM latency of >= 3 passes.
      self.guard.sleep(RACE_DELAY)
      self.ccp.ctr = (self.ccp.ctr + 1) & 0xFF
      test_ctr = self.ccp.ctr
      self.guard.send(CRO_ID, bytes([TEST, test_ctr, STATION & 0xFF, STATION >> 8, 0, 0, 0, 0]))
    deadline = self.guard.now() + T_ENTRY
    test_replies = 0
    while self.guard.now() < deadline:
      r = self.guard.recv(deadline - self.guard.now())
      if r is None:
        break
      arb, d = r
      if arb != DTO_ID or d[0] != 0xFF:
        continue
      if d[2] == cm_ctr:
        if d[1] != 0:
          raise FatalStop(f'kernel CLEAR_MEMORY error {d[1]:#x} at {first_block:#x}: block state unknown, keep power')
        self.rep.entered_kernel_by = 'clear_memory'
        self.rep.erased.append(first_block)
        self.expect[first_block:first_block + region_of(first_block)[1]] = b'\xff' * region_of(first_block)[1]
        return 'erased'
      if test_ctr is not None and d[2] == test_ctr:
        test_replies += 1
        if test_replies == 2:            # app answered, then the kernel re-ran the TEST from 0xFFF80000
          self.rep.entered_kernel_by = 'race'
          return 'race'
    if test_replies == 1:
      # the app answered TEST; was the hand-over still pending? ask who is there
      mode = self._identify()
      if mode == 'kernel':
        self.rep.entered_kernel_by = 'race'
        return 'race'
    raise FatalStop('no reply from the kernel after CLEAR_MEMORY: do not power off; try CONNECT/TEST, then '
                    'run again (resume surveys the state)')

  # ------------- kernel phase
  def _page_state(self, p):
    """Set of names ('dst', 'src', 'blank') whose content this page holds; empty = none of them. BUILD_CHKSUM,
    falling back to UPLOAD when the sum cannot tell the candidate contents apart."""
    cands = {}
    for name, content in (('dst', self.dst[p:p + PAGE]), ('src', self.src[p:p + PAGE]), ('blank', b'\xff' * PAGE)):
      cands.setdefault(content, set()).add(name)
    s = self.ccp.chksum(p, PAGE)
    hits = [c for c in cands if sum(c) & 0xFFFF == s]
    if not hits:
      return set()
    if len(hits) == 1 and len({sum(c) & 0xFFFF for c in cands}) == len(cands):
      return cands[hits[0]]
    data = self.ccp.upload_seq(p, PAGE, verify_mta=False)
    return cands.get(data, set())

  def _kernel_survey(self, lo, size):
    states = [self._page_state(p) for p in range(lo, lo + size, PAGE)]
    for name in ('dst', 'blank', 'src'):
      if all(name in st for st in states):
        return name
    if all(st & {'dst', 'blank'} for st in states):
      return 'partial'
    return 'mixed'

  def _coarse_check(self, after_erase_of):
    """After an erase: every region's byte sum against what we expect. Detects an erase unit larger than assumed."""
    for lo, size in REGIONS:
      want = byte_sum(self.expect, lo, size)
      got = self.ccp.chksum(lo, size)
      if got == want:
        continue
      blank_sum = (0xFF * size) & 0xFFFF
      if got == blank_sum and lo >= FLASH_MIN:
        if all('blank' in self._page_state(p) for p in range(lo, lo + size, PAGE)):
          self.log(f'erase of {after_erase_of:#x} also erased {lo:#x}+{size:#x}: erase unit is larger; '
                   'rewriting it from the target image')
          self.expect[lo:lo + size] = b'\xff' * size
          self.rep.extra_rewrites.append(lo)
          if (lo, size) not in self.plan:
            self.plan.append((lo, size))
            self.plan.sort(key=lambda r: (r[0] == 0x50000, r[0]))
          continue
      raise FatalStop(f'region {lo:#x}+{size:#x} changed unexpectedly after erasing {after_erase_of:#x} '
                      f'(sum {got:#06x}, expected {want:#06x}). KEEP THE ECU POWERED. If this is below 0xC000 '
                      'the boot block is damaged: only a manual rewrite in this same session can save it.')

  def _erase(self, lo):
    check_flash_range(lo)
    cnt = int.from_bytes(self.ccp.short_up(RAM_COUNT, 2), 'big')
    if cnt:
      pg = self.ccp.read_u32(RAM_PAGE)
      if not (lo <= pg < lo + region_of(lo)[1]):
        raise FatalStop(f'page buffer holds {cnt} bytes for {pg:#x}; the erase would program them first')
    self.ccp.set_mta(lo)
    if self.ccp.read_mta0() != lo:
      raise FatalStop('MTA0 read-back mismatch in the kernel')
    try:
      self.ccp.xfer([CLEAR_MEMORY, 0, 0, 1, 0, 0], timeout=T_ERASE, retries=1)
    except NoResponse:
      self.ccp.test(retries=10, timeout=T_ERASE)   # erase is idempotent: wait it out, then re-issue
      self.ccp.set_mta(lo)
      if self.ccp.read_mta0() != lo:
        raise FatalStop('MTA0 read-back mismatch in the kernel') from None
      self.ccp.xfer([CLEAR_MEMORY, 0, 0, 1, 0, 0], timeout=T_ERASE, retries=1)
    size = region_of(lo)[1]
    self.expect[lo:lo + size] = b'\xff' * size
    self.rep.erased.append(lo)

  def _program_page(self, p):
    check_flash_range(p, PAGE)
    data = self.dst[p:p + PAGE]
    self.ccp.set_mta(p)
    off = 0
    while off < PAGE:
      n = 6 if PAGE - off >= 6 and PAGE - off != 4 else PAGE - off
      if n == 6:
        body = [PROGRAM_6, 0, *data[off:off + 6]]
      else:
        body = [PROGRAM, 0, n, *data[off:off + n]]
      last = off + n == PAGE
      try:
        d = self.ccp.xfer(body, timeout=T_FLUSH if last else T_CMD, retries=1, allow_err=True)
        if d[1] != 0:
          raise CcpError(f'PROGRAM error {d[1]:#x} at {p + off:#x}', d[1])
        off += n
      except NoResponse:
        mta = self.ccp.read_mta0()
        if mta == p + off + n:
          off += n                       # executed, reply lost
        elif mta == p + off:
          continue                       # not executed: resend
        else:
          raise CcpError(f'MTA0 {mta:#x} unexpected at {p + off:#x}') from None
    self.expect[p:p + PAGE] = data
    if self.ccp.chksum(p, PAGE) != byte_sum(self.dst, p, PAGE):
      raise CcpError(f'page {p:#x} checksum mismatch after program')
    self.rep.pages_programmed += 1

  def _write_region(self, lo, size):
    for attempt in range(self.o.block_attempts):
      st = self._kernel_survey(lo, size)
      self.log(f'kernel survey {lo:#07x}: {st}')
      if st == 'dst':
        self.expect[lo:lo + size] = self.dst[lo:lo + size]
        return
      try:
        if st != 'blank':
          self.log(f'erase {lo:#07x}')
          self._erase(lo)
          self._coarse_check(lo)
        else:
          self.expect[lo:lo + size] = b'\xff' * size
        pages = self._pages(lo, size)
        self.log(f'program {lo:#07x}: {len(pages)} pages (validity page last)')
        for p in pages:
          self._program_page(p)
        for p in self._diff_pages(lo, size):
          if self.ccp.upload_seq(p, PAGE, verify_mta=False) != self.dst[p:p + PAGE]:
            raise CcpError(f'read-back of {p:#x} differs')
        if self.ccp.chksum(lo, size) != byte_sum(self.dst, lo, size):
          raise CcpError(f'block {lo:#x} checksum mismatch')
        self.log(f'block {lo:#07x} verified')
        return
      except CcpError as e:
        self.log(f'block {lo:#x} attempt {attempt + 1} failed: {e}')
    raise FatalStop(f'block {lo:#x} failed {self.o.block_attempts} times. KEEP POWER ON; the kernel is still '
                    'running; investigate, then run again (it resumes from the surveyed state)')

  def _final_verify(self):
    for lo, size in REGIONS:
      ref = self.dst if (lo, size) in self.plan else self.unit
      want = byte_sum(ref, lo, size)
      if self.ccp.chksum(lo, size) != want:
        raise FatalStop(f'final verify: region {lo:#x} sum mismatch. Keep power, run again.')
    self.log('final verify: every region matches the target image (byte sums), differing pages read back')

  # ------------- top level
  def run(self):
    self.mode = self._identify()
    self.log(f'slave: {self.mode}')
    if self.mode == 'app':
      if not self.ccp.unlock(0x01):
        raise RefuseError('CAL unlock failed')
      if not self.ccp.unlock(0x40):
        raise RefuseError('PGM unlock failed')
      state = self._app_survey()
      todo = [r for r in self.plan if state[r[0]] != 'dst']
      if not todo:
        self.log('all regions already hold the target image')
        self.rep.done = True
        return self.rep
      first = todo[0][0]
      how = self._enter_kernel(first)
      self.log(f'in kernel ({how})')
      if self.o.race_only:
        self.log('race_only: stopping in the kernel; power-cycle to leave it')
        return self.rep
      if how == 'erased':
        self._coarse_check(first)
    for lo, size in list(self.plan):
      self._write_region(lo, size)
    for lo, size in self.plan:          # regions added by _coarse_check during the loop
      if self._kernel_survey(lo, size) != 'dst':
        self._write_region(lo, size)
    self._final_verify()
    if self.o.end_session:
      self.ccp.xfer([PROGRAM, 0, 0], timeout=T_END, retries=1, expect=2)
      self.log('PROGRAM 0 sent ("FlashReq" erased). Power-cycle the ECU to leave the kernel.')
    else:
      self.log('done. Power-cycle the ECU to leave the kernel (no PROGRAM 0 sent).')
    self.rep.done = True
    return self.rep


# ---------------------------------------------------------------- dry run / CLI
class RecordingTransport(Transport):
  def __init__(self, inner):
    self.inner = inner
    self.frames = []

  def send(self, arb_id, data):
    self.frames.append(('>', self.inner.now(), arb_id, bytes(data)))
    self.inner.send(arb_id, data)

  def recv(self, timeout_s):
    r = self.inner.recv(timeout_s)
    if r is not None:
      self.frames.append(('<', self.inner.now(), r[0], bytes(r[1])))
    return r

  def now(self):
    return self.inner.now()

  def sleep(self, s):
    self.inner.sleep(s)


def dry_run(src, dst, unit_dump, options=None, out=sys.stdout, verbose=False):
  import kernel_model as km
  ecu = km.EcuModel(unit_dump)
  rec = RecordingTransport(km.ModelBus(ecu))
  fl = Flasher(rec, src, dst, unit_dump, options, log=lambda s: print('  ' + s, file=out))
  print('Frame plan (client run against kernel_model.py, a model of the kernel as read; nothing is sent):', file=out)
  print('regions to rewrite: ' + ', '.join(f'{lo:#07x}+{size:#x}' for lo, size in fl.plan), file=out)
  rep = fl.run()
  names = {v: k for k, v in globals().items() if k.isupper() and isinstance(v, int) and k in (
    'CONNECT', 'SET_MTA', 'UPLOAD', 'TEST', 'BUILD_CHKSUM', 'SHORT_UP', 'CLEAR_MEMORY', 'GET_SEED', 'UNLOCK',
    'EXCHANGE_ID', 'PROGRAM', 'GET_VERSION', 'PROGRAM_6')}
  counts = {}
  for d, _, _, f in rec.frames:
    if d == '>':
      counts[names.get(f[0], hex(f[0]))] = counts.get(names.get(f[0], hex(f[0])), 0) + 1
  print(f'CRO frames: {sum(counts.values())}  ' + ', '.join(f'{k} {v}' for k, v in sorted(counts.items())), file=out)
  print(f'model time {rec.now():.1f} s (assumed timings), erased {[hex(x) for x in rep.erased]}, '
        f'pages programmed {rep.pages_programmed}', file=out)
  if ecu.violations:
    print(f'MODEL VIOLATIONS: {ecu.violations}', file=out)
  shown = 0
  for d, t, arb, f in rec.frames:
    if verbose or shown < 80:
      print(f'{t:10.4f} {d} {arb:03X} {f.hex(" ")}', file=out)
      shown += 1
  if not verbose:
    print(f'... {len(rec.frames) - shown} more frames (--verbose for all)', file=out)
  print(f'final flash == target: {bytes(ecu.flash) == bytes(dst)}; boot outcome after power cycle: '
        f'{km.boot_outcome(ecu.flash, unit_dump)}', file=out)
  return rep, ecu


def _blocks(s):
  return [int(x, 0) for x in s] if s else []


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  sub = ap.add_subparsers(dest='cmd', required=True)
  for name in ('plan', 'restore'):
    p = sub.add_parser(name)
    if name == 'plan':
      p.add_argument('--base', required=True)
      p.add_argument('--target', required=True)
    else:
      p.add_argument('--patched', required=True, help='image currently on the ECU')
      p.add_argument('--current-dump', required=True,
                     help='two-pass verified CCP dump of THIS unit as it is now (must hold --patched)')
    p.add_argument('--unit-dump', required=True, help='two-pass verified CCP dump of THIS unit'
                   + (' before it was patched (the image to write back)' if name == 'restore' else ''))
    p.add_argument('--sum-neutral', action='store_true')
    p.add_argument('--skip-block', action='append')
    p.add_argument('--precheck', choices=('pages', 'full'), default='pages')
    p.add_argument('--race-entry', action='store_true')
    p.add_argument('--verbose', action='store_true')
    p.add_argument('--execute', action='store_true', help='run against --transport (emulator); default is dry run')
    p.add_argument('--transport', help='module:factory returning a Transport')
  n = sub.add_parser('neutral')
  n.add_argument('base')
  n.add_argument('target')
  n.add_argument('out')
  n.add_argument('--skip-block', action='append')
  a = ap.parse_args(argv)

  rd = lambda p: open(p, 'rb').read()  # noqa: E731
  if a.cmd == 'neutral':
    img = sum_neutral(rd(a.base), rd(a.target), _blocks(a.skip_block))
    with open(a.out, 'xb') as f:
      f.write(img)
    print(f'{a.out}: {sha256(img)}; regions differing from base: '
          f'{[hex(lo) for lo, _ in differing_regions(rd(a.base), img)]}; checks {check_image(img)}')
    return 0
  dump = rd(a.unit_dump)
  if a.cmd == 'plan':
    src, dst = rd(a.base), rd(a.target)
    if a.sum_neutral or a.skip_block:
      dst = sum_neutral(src, dst, _blocks(a.skip_block))
  else:
    # The ECU should hold `patched`; that is checked against a dump of the unit as it is now, never assumed.
    src, dst, dump = rd(a.patched), dump, rd(a.current_dump)
  opts = Options(precheck=a.precheck, race_entry=a.race_entry)
  if not a.execute:
    dry_run(src, dst, dump, opts, verbose=a.verbose)
    return 0
  if not a.transport:
    ap.error('--execute needs --transport module:factory (no CAN backend lives in this file)')
  mod, fn = a.transport.split(':')
  tr = getattr(importlib.import_module(mod), fn)()
  rep = Flasher(tr, src, dst, dump, opts).run()
  print('done' if rep.done else 'stopped', rep.erased, rep.pages_programmed)
  return 0


if __name__ == '__main__':
  sys.exit(main())
