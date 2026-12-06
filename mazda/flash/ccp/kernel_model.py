#!/usr/bin/env python3
"""
Pure-Python model of the CX-5 EPS (KSD5 app / KJ01 boot / G0H7W21A CCP kernel) as seen on CAN 0x6B0/0x6B1,
written from the disassembly (see CCP_ROUTE.md for addresses). It is a test double for eps_ccp_flash.py, not
an emulator: it reproduces the CCP behaviour, the page-buffer and checksum quirks, the app's MTA translation
and gates, the hand-over race, and what the boot / app start-up would do with the resulting flash contents.

Timing is virtual (seconds). Numbers marked "assumed" are not from the image.
"""
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import image_secrets  # noqa: E402

FLASH_SIZE = 0x60000
CRO_ID, DTO_ID = 0x6B0, 0x6B1

# erase-block maps (lo, size). BLOCKS_64K is the user MAT of the 384 KB R5F72A07 (manual R01UH0164EJ0100 Fig. 24.2:
# 8 x 8 KB, then 64 KB blocks, 0x0-0x5FFFF). BLOCKS_128K is a defensive what-if only.
_LOW8K = [(a, 0x2000) for a in range(0, 0x10000, 0x2000)]
BLOCKS_64K = _LOW8K + [(a, 0x10000) for a in range(0x10000, FLASH_SIZE, 0x10000)]
BLOCKS_128K = _LOW8K + [(0x10000, 0x10000), (0x20000, 0x20000), (0x40000, 0x20000)]

TICK = 0.004                 # app main loop, 4.0 ms [read]
APP_REPLY = 0.0002           # assumed
KERNEL_CMD = 0.00005         # assumed
KERNEL_INIT = 0.0004         # emulator, real code: 0x88B2 -> first dispatch 0.32 ms (FCU fw copy placeholder)
ERASE_S_PER_64K = 0.4        # emulator FCU model typ (manual tE64K typ 400 / max 1120 ms); kernel timeout 3125 x 1 ms
FLUSH_S = 0.002              # assumed; kernel timeout 18 x 1 ms [read 0x9A66]
DFL_ERASE_S = 0.07           # emulator: data-flash 2 KB block erase 70 ms typ; the kernel feeds no watchdog meanwhile
CHKSUM_S_PER_64K = 0.003     # assumed

APP_ID_ADDR = 0x43C6A        # "MC_J53"
KERNEL_ID_ADDR = 0xAE1C      # "SH72A0_CCP"


class PowerLoss(Exception):
  pass


class ModelViolation(Exception):
  """The client did something the real ECU would punish (overflowing frame, double program, ...)."""


def word(img, a):
  return (img[a] << 8) | img[a + 1]


def rom_sum(img):
  return sum(word(img, a) for a in range(0xC000, 0x5FF80, 2)) & 0xFFFF


def boot_outcome(flash, original=None):
  """What the ECU does after a reset with this flash, per boot 0x2102 and app 0x5D0F8 [read].

  Returns 'app' (app runs, CCP reachable), 'app_hang' (boot starts the app, rom_sum_check 0x5CF50 loops; only
  the boot's 21-tick `10 02` window answers), 'boot_stuck' (validity words wrong: boot stays in its default
  session), 'bricked' (boot block 0x0-0x7FFF differs from the original: no CAN route left)."""
  if original is not None and bytes(flash[:0x8000]) != bytes(original[:0x8000]):
    return 'bricked'
  if word(flash, 0xC000) != 0x4837 or word(flash, 0x5FFFE) not in (0xB7C8, 0x4837):
    return 'boot_stuck'
  if rom_sum(flash) != word(flash, 0x5FF80):
    return 'app_hang'
  return 'app'


class EcuModel:
  def __init__(self, flash, block_map=BLOCKS_64K, nvm_latency_ticks=31,   # emulator: 123.7 ms CLEAR_MEMORY -> 0x88B2
                relay_on=False, fault=None, seed=1):
    self.flash = bytearray(flash)
    self.original = bytes(flash)
    self.app_key = image_secrets.CcpKey(self.original)    # the app's UNLOCK key, constant read from the image
    self.block_map = block_map
    self.nvm_latency_ticks = nvm_latency_ticks
    self.relay_on = relay_on
    self.fault = fault              # fault(kind, addr) -> None | 'loss_before' | 'loss_mid' | 'prgerr' | 'erserr'
    self.rng = random.Random(seed)
    self.t = 0.0
    self.outbox = []                # (time, id, bytes)
    self.mailbox = None             # (arrival, bytes)
    self.lost_frames = 0
    self.violations = []
    self.flash_ops = []             # ('erase', lo, size) / ('program', page)
    self.erase_count = 0
    self.flashreq = False
    self.kernel_entries = 0
    self._reset_state('app')

  # ---------------- state ----------------
  def _reset_state(self, mode):
    self.mode = mode
    self.connected = False
    self.temp_disc = False
    self.unlocked = 0
    self.req_mask = 0
    self.seed = bytes(4)
    self.mta0 = 0
    self.mta1 = 0
    self.dto = bytearray(8)
    self.cro_buf = bytes(8)
    self.nvm_pending = None
    self.inhibit_pwm = False
    self.buf = bytearray(b'\xff' * 256)
    self.count = 0
    self.page = 0
    self.busy_until = 0.0
    self.kernel_pending = None
    self.ram = {}

  def power_cycle(self):
    """Reset (power or watchdog). Returns the boot outcome and puts the model in that mode."""
    out = boot_outcome(self.flash, self.original)
    self._reset_state({'app': 'app', 'app_hang': 'hang', 'boot_stuck': 'boot', 'bricked': 'dead'}[out])
    self.mailbox = None
    return out

  def _power_loss(self):
    self.mode = 'off'
    self.mailbox = None

  # ---------------- memory ----------------
  def read(self, a):
    a &= 0xFFFFFFFF
    if a < FLASH_SIZE:
      return self.flash[a]
    if 0xFFF80000 <= a < 0xFFF80008:
      return self.cro_buf[a - 0xFFF80000]
    if 0xFFF80008 <= a < 0xFFF80010:
      return self.dto[a - 0xFFF80008]
    if 0xFFF80014 <= a < 0xFFF80018:
      return (self.mta0 >> (8 * (0xFFF80017 - a))) & 0xFF
    if 0xFFF80018 <= a < 0xFFF8001C:
      return (self.mta1 >> (8 * (0xFFF8001B - a))) & 0xFF
    if 0xFFF87000 <= a < 0xFFF87100:
      return self.buf[a - 0xFFF87000]
    if a in (0xFFF87100, 0xFFF87101):
      return (self.count >> (8 if a == 0xFFF87100 else 0)) & 0xFF
    if 0xFFF87104 <= a < 0xFFF87108:
      return (self.page >> (8 * (0xFFF87107 - a))) & 0xFF
    if a == 0xFFF8A85D:
      return 0x02 if self.relay_on else 0x00
    return self.ram.get(a, 0)

  def translate(self, a):
    """App 0x37758 [read]."""
    if 0x5FC00 <= a < 0x5FDF0:
      p = a & ~3
      return int.from_bytes(self.flash[p:p + 4], 'big')
    if 0x10000 <= a < 0x40000 and not (self.unlocked & 1):
      return 0x50000 | (a & 0xFFFF)
    return a

  # ---------------- bus side ----------------
  def deliver(self, t, data):
    self.advance(t)
    if self.mode not in ('app', 'kernel'):
      return
    if self.mailbox is not None:
      self.lost_frames += 1     # RCAN mailbox overwritten, newest wins [inferred]
    self.mailbox = (t, bytes(data))

  def next_event_time(self):
    if self.mode == 'app':
      if self.mailbox is None and self.nvm_pending is None:
        return None
      k = int(self.t / TICK + 1e-9)
      nt = k * TICK
      if nt < self.t - 1e-12:
        nt += TICK
      if self.mailbox is not None and nt < self.mailbox[0]:
        nt = (int(self.mailbox[0] / TICK) + 1) * TICK
      return max(nt, self.t)
    if self.mode == 'kernel':
      if self.kernel_pending is not None:
        return max(self.kernel_pending[0], self.t)
      if self.mailbox is not None:
        return max(self.mailbox[0], self.busy_until, self.t)
    return None

  def advance(self, t_end):
    while True:
      nt = self.next_event_time()
      if nt is None or nt > t_end + 1e-12:
        self.t = max(self.t, t_end)
        return
      self.t = nt
      try:
        if self.mode == 'app':
          self._app_tick()
        else:
          self._kernel_event()
      except PowerLoss:
        self._power_loss()
      # guarantee progress for zero-time loops
      if self.next_event_time() == nt and self.mode == 'app':
        self.t = nt + 1e-9

  def _emit(self, t, data):
    self.outbox.append((t, DTO_ID, bytes(data)))

  # ---------------- app ----------------
  def _app_tick(self):
    if self.nvm_pending is not None:
      self.nvm_pending -= 1
      if self.nvm_pending <= 0:
        self.nvm_pending = None
        self.flashreq = True
        self._handover()
        return
    if self.mailbox is None or self.mailbox[0] > self.t:
      self.t += 1e-9
      return
    _, cro = self.mailbox
    self.mailbox = None
    self.cro_buf = cro                       # 0x3A292 copies the CRO to 0xFFF80000 [read]
    r = self._app_dispatch(cro)
    if r is not None:
      self._emit(self.t + APP_REPLY, r)

  def _dto_head(self, cro):
    self.dto[0], self.dto[1], self.dto[2] = 0xFF, 0, cro[1]

  def _app_dispatch(self, c):
    cmd = c[0]
    if cmd in (0x01, 0x05):
      st = (c[2] << 8) | c[3]
      if st in (0x1117, 0):
        if cmd == 0x01:
          self.connected, self.temp_disc = True, False
        self.dto[:] = bytes([0xFF, 0, c[1], 0xFE, 0x11, 0x17, 0, 0])
        self.seed = bytes(self.rng.randrange(256) for _ in range(4))
        return bytes(self.dto)
      if self.connected:
        self.connected, self.temp_disc = False, True
      return None
    if not self.connected:
      return None
    self._dto_head(c)
    d = self.dto
    if cmd == 0x02:
      if c[2] != 0:
        d[1] = 0x32
      else:
        self.mta0 = self.translate(int.from_bytes(c[4:8], 'big'))
    elif cmd in (0x03, 0x23):
      n, src = (c[2], c[3:]) if cmd == 0x03 else (6, c[2:])
      if not (self.unlocked & 1):
        d[1] = 0x33
      else:
        if n > len(src):
          self.violations.append(('dnload_overflow', n))
          raise ModelViolation('DNLOAD size > frame')
        for i in range(n):
          self._ram_write(self.mta0, src[i])
          self.mta0 += 1
    elif cmd == 0x04:
      self._upload(c[2], 0)
    elif cmd == 0x0F:
      self.mta1 = self.translate(int.from_bytes(c[4:8], 'big'))
      self._upload(c[2], 1)
    elif cmd == 0x07:
      self.connected = False
      if c[2] == 0:
        self.temp_disc = True
      else:
        self.unlocked = 0
    elif cmd == 0x10:
      if (self.unlocked & 0x40) and not self.relay_on:
        self.inhibit_pwm = True
        self.nvm_pending = self.nvm_latency_ticks      # 0x24D7A queues NVM record 0x18 [read]
        return None                                    # no DTO from the app [read: return before 0x3A228]
      d[1] = 0x33
    elif cmd == 0x12:
      d[3] = 0
      d[4:8] = bytes(4)
      if c[2] in (0x01, 0x40):
        self.req_mask = c[2]
        d[3] = 1 if (c[2] & self.unlocked) == 0 else 0
        d[4:8] = self.seed
    elif cmd == 0x13:
      if bytes(c[2:6]) == self.app_key(self.seed) and self.req_mask:
        self.unlocked |= self.req_mask
        d[3] = self.unlocked
      else:
        d[1] = 0x35
        self.seed = bytes(self.rng.randrange(256) for _ in range(4))
    elif cmd == 0x17:
      d[3:8] = bytes([8, 0, 0x43, 0x41, 0x86])     # id_len 8 "MC_J53  " [tested in the emulator]
      self.mta0 = APP_ID_ADDR
    elif cmd == 0x1B:
      d[3], d[4] = 2, 1
    elif cmd == 0x14:
      d[3], d[4] = 22, 0
    else:
      d[1] = 0x30                                      # PROGRAM, BUILD_CHKSUM, ... [read]
    return bytes(d)

  def _ram_write(self, a, v):
    a &= 0xFFFFFFFF
    if a < FLASH_SIZE:
      self.violations.append(('dnload_to_flash', a))   # bus write to flash does nothing
      return
    self.ram[a] = v

  def _upload(self, n, k):
    if n > 5:
      self.violations.append(('upload_overflow', n))
      raise ModelViolation('UPLOAD size > 5 overruns the DTO buffer')
    for i in range(n):
      if k == 0:
        self.dto[3 + i] = self.read(self.mta0)
        self.mta0 += 1
      else:
        self.dto[3 + i] = self.read(self.mta1)
        self.mta1 += 1

  def _handover(self):
    """0x25100(2) -> 0x3A38C -> 0x88B2 [read]; CAN re-init clears the mailboxes [read 0x904C]."""
    self.mode = 'kernel'
    self.kernel_entries += 1
    self.mailbox = None
    self.buf[:] = b'\xff' * 256
    self.count = 0
    self.page = 0
    self.kernel_pending = (self.t + KERNEL_INIT, bytes(self.cro_buf))

  # ---------------- kernel ----------------
  def _kernel_event(self):
    if self.kernel_pending is not None:
      t0, cro = self.kernel_pending
      self.kernel_pending = None
    else:
      t0 = max(self.mailbox[0], self.busy_until)
      _, cro = self.mailbox
      self.mailbox = None
    self.t = t0
    dur, extra = self._kernel_dispatch(cro)
    self.busy_until = t0 + KERNEL_CMD + dur
    for dt, frame in extra:
      self._emit(t0 + KERNEL_CMD + dt, frame)

  def _kernel_dispatch(self, c):
    """rk_ccp_command 0x966C [read]. Returns (duration, [(t_offset, dto)])."""
    cmd = c[0]
    if cmd in (0x01, 0x05):
      st = (c[2] << 8) | c[3]
      if st == 0x1117 or st == 0:
        if cmd == 0x01:
          self.connected, self.temp_disc = True, False
        self.dto[:] = bytes([0xFF, 0, c[1], 0xFE, 0x11, 0x17, 0, 0])
        return 0, [(0, bytes(self.dto))]
      if self.connected:
        self.connected, self.temp_disc = False, True
      return 0, []
    if not self.connected:
      return 0, []
    self._dto_head(c)
    d = self.dto
    dur = 0.0
    if cmd == 0x07:
      self.connected = False
      self.temp_disc = c[2] == 0
    elif cmd == 0x17:
      d[3:8] = bytes([10, 0, 0x41, 0, 0])
      self.mta0 = KERNEL_ID_ADDR
    elif cmd == 0x12:
      d[3] = 0
      d[4:8] = bytes(4)
    elif cmd == 0x02:
      self.mta0 = int.from_bytes(c[4:8], 'big')         # no MTA number check, no translation [read 0x96FE]
    elif cmd in (0x03, 0x23):
      n, src = (c[2], c[3:]) if cmd == 0x03 else (6, c[2:])
      if n > len(src):
        self.violations.append(('dnload_overflow', n))
        raise ModelViolation('DNLOAD size > frame')
      for i in range(n):
        self._ram_write(self.mta0, src[i])
        self.mta0 += 1
    elif cmd == 0x04:
      self._upload(c[2], 0)
    elif cmd == 0x0F:
      self.mta1 = int.from_bytes(c[4:8], 'big')
      self._upload(c[2], 1)
    elif cmd == 0x14:
      d[3], d[4] = 0, 0
    elif cmd == 0x1B:
      d[3], d[4] = 2, 1
    elif cmd == 0x0E:
      size = int.from_bytes(c[2:6], 'big')
      s, dur = self._chksum(size)
      d[3], d[4], d[5] = 2, (s >> 8) & 0xFF, s & 0xFF
    elif cmd == 0x10:
      ok, dur = self._erase(self.mta0)
      if not ok:
        d[1] = 0x33
    elif cmd in (0x18, 0x22):
      n, src = (c[2], c[3:]) if cmd == 0x18 else (6, c[2:])
      if cmd == 0x18 and n == 0:
        _, dur = self._flush()                         # result ignored [read 0x927C]
        first = bytes(d)
        self._dfl_erase_flashreq()
        return dur + DFL_ERASE_S, [(dur, first), (dur + DFL_ERASE_S, bytes(d))]   # two DTOs [read 0x9280, 0x986A]
      if n > len(src):
        self.violations.append(('program_overflow', n))
        raise ModelViolation('PROGRAM size > frame')
      ok = True
      for i in range(n):
        r, t = self._put_byte(self.mta0 + i, src[i])
        dur += t
        if not r:
          ok = False
          break
      if not ok:
        d[1] = 0x33
      self.mta0 += n                                   # advanced even on failure [read 0x97E2, 0x9808]
    elif cmd == 0x1F:
      pass
    else:
      d[1] = 0x30
    return dur, [(dur, bytes(d))]

  def _chksum(self, size):
    """rk_build_chksum 0x92D4 [read]: 128-byte strides, stop above 0x5FFEF."""
    a = self.mta0
    end = a + size - 1
    s = 0
    n = 0
    while a <= 0x5FFEF:
      for i in range(128):
        s += self.read(a + i)
      a += 128
      n += 128
      if a > end:
        break
    return s & 0xFFFF, CHKSUM_S_PER_64K * n / 0x10000

  def _block_of(self, addr):
    for lo, size in self.block_map:
      if lo <= addr < lo + size:
        return lo, size
    return None

  def _erase(self, addr):
    """flash_erase_block 0x9B40 [read]: flush, P/E, 20 D0 at addr+0x80800000, wait FRDY."""
    self._flush()
    self.page = addr & 0xFFFFFFFF
    blk = self._block_of(addr)
    if blk is None:
      self.violations.append(('erase_outside_flash', addr))
      return False, 0.0
    lo, size = blk
    if lo < 0xC000:
      self.violations.append(('erase_below_C000', addr))
    f = self.fault('erase', lo) if self.fault else None
    if f == 'loss_before':
      raise PowerLoss()
    if f == 'loss_mid':
      half = size // 2
      self.flash[lo:lo + half] = b'\xff' * half
      for a in range(lo + half, lo + size, 97):        # disturbed, unknown cells
        self.flash[a] = self.rng.randrange(256)
      raise PowerLoss()
    dur = ERASE_S_PER_64K * size / 0x10000
    if f == 'erserr':
      self._flash_init()
      return False, dur
    self.flash[lo:lo + size] = b'\xff' * size
    self.flash_ops.append(('erase', lo, size))
    self.erase_count += 1
    return True, dur

  def _flash_init(self):
    self.buf[:] = b'\xff' * 256
    self.count = 0

  def _flush(self):
    """flash_flush 0x9A18 [read]."""
    if self.count == 0:
      return True, 0.0
    page = self.page
    self.page = (page + 0x80800000) & 0xFFFFFFFF       # stored back as the P/E alias [read 0x9A42]
    if page < 0xC000:
      self.violations.append(('program_below_C000', page))
    if page + 256 > FLASH_SIZE:
      self.violations.append(('program_outside_flash', page))
      self._flash_init()
      return False, 0.0
    f = self.fault('program', page) if self.fault else None
    if f == 'loss_before':
      raise PowerLoss()
    cur = self.flash[page:page + 256]
    if cur != b'\xff' * 256 and any((cur[i] & self.buf[i]) != self.buf[i] for i in range(256)):
      self.violations.append(('double_program', page))
    if f == 'loss_mid':
      for i in range(128):
        self.flash[page + i] &= self.buf[i]
      raise PowerLoss()
    if f == 'prgerr':
      for i in range(0, 256, 3):
        self.flash[page + i] &= self.buf[i]
      self._flash_init()
      return False, FLUSH_S
    if cur != b'\xff' * 256:
      self.violations.append(('program_not_blank', page))
    for i in range(256):
      self.flash[page + i] &= self.buf[i]
    self.flash_ops.append(('program', page))
    self.buf[:] = b'\xff' * 256
    self.count = 0
    return True, FLUSH_S

  def _put_byte(self, addr, b):
    """flash_put_byte 0x9ADE [read]."""
    pg = addr & ~0xFF
    dur = 0.0
    if pg != self.page:
      ok, dur = self._flush()
      if not ok:
        return False, dur
    self.buf[addr & 0xFF] = b
    self.page = pg
    self.count += 1
    if self.count == 0x100:
      ok, t = self._flush()
      return ok, dur + t
    return True, dur

  def _dfl_erase_flashreq(self):
    self.flashreq = False


class ModelBus:
  """Transport onto an EcuModel with virtual time. drop_cro(i, data) / drop_dto(i, data) return True to lose
  the i-th frame in that direction."""

  def __init__(self, ecu, drop_cro=None, drop_dto=None, latency=0.0003):
    self.ecu = ecu
    self.t = ecu.t
    self.drop_cro = drop_cro
    self.drop_dto = drop_dto
    self.latency = latency
    self.n_cro = 0
    self.n_dto = 0
    self.sent = []

  def send(self, arb_id, data):
    data = bytes(data)
    self.sent.append((self.t, arb_id, data))
    if arb_id != CRO_ID:
      return
    i = self.n_cro
    self.n_cro += 1
    if self.drop_cro and self.drop_cro(i, data):
      return
    self.ecu.deliver(self.t + self.latency, data)

  def recv(self, timeout_s):
    deadline = self.t + timeout_s
    ecu = self.ecu
    while True:
      if ecu.outbox:
        ecu.outbox.sort(key=lambda x: x[0])
        if ecu.outbox[0][0] + self.latency <= deadline:
          tt, arb, data = ecu.outbox.pop(0)
          self.t = max(self.t, tt + self.latency)
          i = self.n_dto
          self.n_dto += 1
          if self.drop_dto and self.drop_dto(i, data):
            continue
          return arb, data
      nt = ecu.next_event_time()
      if nt is None or nt > deadline:
        ecu.advance(deadline)
        if ecu.outbox and min(o[0] for o in ecu.outbox) + self.latency <= deadline:
          continue
        self.t = deadline
        return None
      ecu.advance(nt)

  def now(self):
    return self.t

  def sleep(self, s):
    self.t += s
    self.ecu.advance(self.t)
