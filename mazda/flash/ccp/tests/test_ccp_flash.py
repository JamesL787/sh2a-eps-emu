"""
Client (eps_ccp_flash.py) against the kernel model (kernel_model.py). Run:  python3 -m pytest -q mazda/flash/ccp/tests

`base` is SH2A_IMAGE if set, else synth.synthetic_image(). `auth` is a target that differs in the blocks 0x10000,
0x30000 and 0x50000 (synth.make_target with one more byte in 0x50000; it only feeds the model), or
MAZDA_TARGET_IMAGE if set.
"""
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
CCP_DIR = os.path.dirname(HERE)
FLASH = os.path.dirname(CCP_DIR)
sys.path.insert(0, CCP_DIR)
sys.path.insert(0, FLASH)

import eps_ccp_flash as F  # noqa: E402
import kernel_model as km  # noqa: E402
import inputs  # noqa: E402
import synth  # noqa: E402


@pytest.fixture(scope='session')
def base():
  p = inputs.path('SH2A_IMAGE')
  return open(p, 'rb').read() if p else synth.synthetic_image()


@pytest.fixture(scope='session')
def auth(base):
  p = inputs.path('MAZDA_TARGET_IMAGE')
  if p:
    return open(p, 'rb').read()
  # keep the sum-neutral spare words (0x1FFE8, 0x5FF7E) blank
  return synth.make_target(base, spare_at=0x1FFEA, extra={0x5FF7C: 0x5A})


@pytest.fixture(scope='session')
def neutral(base, auth):
  return F.sum_neutral(base, auth, skip_blocks=[0x30000])


def run(src, dst, unit, ecu=None, bus=None, opts=None, **kw):
  ecu = ecu or km.EcuModel(unit, **kw)
  bus = bus or km.ModelBus(ecu)
  fl = F.Flasher(bus, src, dst, unit, opts, log=None)
  return fl.run(), ecu, bus


# ---------------------------------------------------------------- images
def test_stock_checks_reproduce(base):
  c = F.check_image(base)
  assert c['ok']
  assert F.crc32_bzip2(base[0xC000:0x10000]) == int.from_bytes(base[0x1FFE0:0x1FFE4], 'big')
  assert F.crc32_bzip2(base[0x10000:0x1FFE0]) == int.from_bytes(base[0x1FFE4:0x1FFE8], 'big')
  assert F.word(base, 0x5FF80) == km.rom_sum(base)


def test_target_image_layout(base, auth):
  assert F.check_image(auth)['ok']
  assert [lo for lo, _ in F.differing_regions(base, auth)] == [0x10000, 0x30000, 0x50000]


def test_sum_neutral_every_block_mix_boots(base, auth, neutral):
  assert [lo for lo, _ in F.differing_regions(base, neutral)] == [0x10000, 0x50000]
  assert F.word(neutral, 0x5FF80) == F.word(base, 0x5FF80)
  for mix in range(4):
    img = bytearray(base)
    if mix & 1:
      img[0x10000:0x20000] = neutral[0x10000:0x20000]
    if mix & 2:
      img[0x50000:0x60000] = neutral[0x50000:0x60000]
    assert F.check_image(img)['ok'], mix
    assert km.boot_outcome(img) == 'app'
  # the plain authority image does not have this property
  img = bytearray(base)
  img[0x10000:0x20000] = auth[0x10000:0x20000]
  assert km.boot_outcome(img) == 'app_hang'


def test_sum_neutral_needs_spare_word(base, auth):
  with pytest.raises(F.RefuseError):
    F.sum_neutral(base, auth)               # 0x30000 has no spare word


def test_spare_words_are_blank_and_outside_crc(base):
  for blk, w in F.SPARE_WORDS.items():
    assert F.word(base, w) == 0xFFFF
    assert blk <= w < blk + 0x10000 and 0xC000 <= w < 0x5FF80
    assert not (0xC000 <= w < 0x10000) and not (0x10000 <= w < 0x1FFE8)


# ---------------------------------------------------------------- guards
class Sink(F.Transport):
  def __init__(self):
    self.frames = []
    self.t = 0.0

  def send(self, arb_id, data):
    self.frames.append(data)

  def recv(self, timeout_s):
    return None

  def now(self):
    return self.t

  def sleep(self, s):
    self.t += s


def frame(*b):
  return bytes((list(b) + [0] * 8)[:8])


@pytest.mark.parametrize('addr', [0x0, 0x6000, 0x8000, 0xA000, 0xBF00, 0x60000, 0xFFF80000])
def test_guard_refuses_erase_and_program_out_of_range(addr):
  g = F.GuardedTransport(Sink())
  g.send(F.CRO_ID, frame(F.SET_MTA, 1, 0, 0, *addr.to_bytes(4, 'big')))
  g.verified = addr                           # even with a read-back
  with pytest.raises(F.GuardError):
    g.send(F.CRO_ID, frame(F.CLEAR_MEMORY, 2))
  with pytest.raises(F.GuardError):
    g.send(F.CRO_ID, frame(F.PROGRAM_6, 3, 1, 2, 3, 4, 5, 6))


def test_guard_needs_readback_before_clear_memory():
  g = F.GuardedTransport(Sink())
  g.send(F.CRO_ID, frame(F.SET_MTA, 1, 0, 0, 0, 1, 0, 0))
  with pytest.raises(F.GuardError):
    g.send(F.CRO_ID, frame(F.CLEAR_MEMORY, 2))


class AliasEcho(Sink):
  """Answers SHORT_UP(MTA0) with the app's alias of the last SET_MTA (CAL locked): 0x10000 -> 0x50000."""

  def __init__(self):
    super().__init__()
    self.q = []
    self.mta = 0

  def send(self, arb_id, data):
    super().send(arb_id, data)
    if data[0] == F.SET_MTA:
      a = int.from_bytes(data[4:8], 'big')
      self.mta = 0x50000 | (a & 0xFFFF) if 0x10000 <= a < 0x40000 else a
    if data[0] == F.SHORT_UP:
      self.q.append((F.DTO_ID, bytes([0xFF, 0, data[1], *self.mta.to_bytes(4, 'big'), 0])))

  def recv(self, timeout_s):
    return self.q.pop(0) if self.q else None


def test_guard_refuses_clear_memory_after_aliased_readback():
  """Emulator run of the real app + kernel (integration/ccp/step7_guard_alias.py): before the fix the read-back resynced
  the tracker to 0x50000 and CLEAR_MEMORY went through; the real kernel then erased 0x50000."""
  g = F.GuardedTransport(AliasEcho())
  g.send(F.CRO_ID, frame(F.SET_MTA, 1, 0, 0, 0, 1, 0, 0))
  g.send(F.CRO_ID, frame(F.SHORT_UP, 2, 4, 0, *F.RAM_MTA0.to_bytes(4, 'big')))
  g.recv(0)
  assert g.verified == 0x50000
  with pytest.raises(F.GuardError, match='matching MTA0 read-back'):
    g.send(F.CRO_ID, frame(F.CLEAR_MEMORY, 3))
  g.send(F.CRO_ID, frame(F.SET_MTA, 4, 0, 0, 0, 5, 0, 0))     # unaliased address: allowed after its read-back
  g.send(F.CRO_ID, frame(F.SHORT_UP, 5, 4, 0, *F.RAM_MTA0.to_bytes(4, 'big')))
  g.recv(0)
  g.send(F.CRO_ID, frame(F.CLEAR_MEMORY, 6))


@pytest.mark.parametrize('cmd', [F.DNLOAD, F.DNLOAD_6, 0x19, 0x11, 0x0C, 0x16, F.DISCONNECT])
def test_guard_refuses_commands(cmd):
  with pytest.raises(F.GuardError):
    F.GuardedTransport(Sink()).send(F.CRO_ID, frame(cmd, 1, 5))


def test_guard_refuses_oversize_upload():
  with pytest.raises(F.GuardError):
    F.GuardedTransport(Sink()).send(F.CRO_ID, frame(F.UPLOAD, 1, 6))


def test_planner_refuses_change_below_c000(base, auth):
  bad = bytearray(auth)
  bad[0x9000] ^= 1
  with pytest.raises(F.GuardError):
    F.Flasher(Sink(), base, bad, base, log=None)


def test_refuses_when_unit_dump_differs(base, neutral):
  other = bytearray(base)
  other[0x1A000] ^= 0x10
  with pytest.raises(F.RefuseError):
    F.Flasher(Sink(), base, neutral, other, log=None)


def test_refuses_target_that_fails_checks(base, auth):
  bad = bytearray(auth)
  bad[0x56672] ^= 1
  with pytest.raises(F.RefuseError):
    F.Flasher(Sink(), base, bad, base, log=None)


def test_chksum_alignment_guard():
  with pytest.raises(F.GuardError):
    F.Ccp(Sink()).chksum(0x10010, 256)


# ---------------------------------------------------------------- full sessions
def test_patch_sum_neutral(base, neutral):
  rep, ecu, _ = run(base, neutral, base)
  assert rep.done and bytes(ecu.flash) == neutral
  assert not ecu.violations
  assert ecu.flashreq is True and ecu.kernel_entries == 1     # no PROGRAM 0 by default: "FlashReq" stays
  assert sorted(rep.erased) == [0x10000, 0x50000]
  assert ecu.power_cycle() == 'app'


def test_end_session_program0_on_request(base, neutral):
  rep, ecu, _ = run(base, neutral, base, opts=F.Options(end_session=True))
  assert rep.done and bytes(ecu.flash) == neutral and not ecu.violations
  assert ecu.flashreq is False and ecu.power_cycle() == 'app'


def test_patch_plain_three_blocks(base, auth):
  rep, ecu, _ = run(base, auth, base)
  assert rep.done and bytes(ecu.flash) == auth and not ecu.violations
  assert ecu.power_cycle() == 'app'


def test_restore(base, neutral):
  _, ecu, _ = run(base, neutral, base)
  ecu.power_cycle()
  rep, ecu, _ = run(neutral, base, neutral, ecu=ecu)
  assert rep.done and bytes(ecu.flash) == base and not ecu.violations
  assert ecu.power_cycle() == 'app'


def test_noop_when_already_target(base, neutral):
  ecu = km.EcuModel(neutral)
  rep, ecu, _ = run(base, neutral, base, ecu=ecu)
  assert rep.done and ecu.kernel_entries == 0 and ecu.erase_count == 0


def test_128k_erase_unit_detected_and_repaired(base, auth):
  rep, ecu, _ = run(base, auth, base, block_map=km.BLOCKS_128K)
  assert rep.done and bytes(ecu.flash) == auth and not ecu.violations
  assert sorted(rep.extra_rewrites) == [0x20000, 0x40000]


def test_lost_frames_both_ways(base, neutral):
  ecu = km.EcuModel(base)
  bus = km.ModelBus(ecu, drop_cro=lambda i, d: i % 211 == 17, drop_dto=lambda i, d: i % 157 == 33)
  rep, ecu, _ = run(base, neutral, base, ecu=ecu, bus=bus)
  assert rep.done and bytes(ecu.flash) == neutral and not ecu.violations


def test_page_program_error_redoes_block(base, neutral):
  hit = {'n': 0}

  def fault(kind, addr):
    if kind == 'program' and addr == 0x10500 and hit['n'] == 0:
      hit['n'] = 1
      return 'prgerr'
  rep, ecu, _ = run(base, neutral, base, fault=fault)
  assert rep.done and bytes(ecu.flash) == neutral
  assert rep.erased.count(0x10000) == 2
  assert not [v for v in ecu.violations if v[0] == 'double_program']


def test_alias_trap_caught_without_cal_unlock(base, neutral, monkeypatch):
  orig = F.Ccp.unlock

  def no_cal(self, mask):
    return True if mask == 0x01 else orig(self, mask)
  monkeypatch.setattr(F.Ccp, 'unlock', no_cal)
  ecu = km.EcuModel(base)
  with pytest.raises(F.RefuseError, match='MTA0 read back 0x5'):
    run(base, neutral, base, ecu=ecu)
  assert ecu.erase_count == 0 and ecu.kernel_entries == 0


def test_relay_on_refused(base, neutral):
  ecu = km.EcuModel(base, relay_on=True)
  with pytest.raises(F.RefuseError, match='A85D'):
    run(base, neutral, base, ecu=ecu)
  assert ecu.kernel_entries == 0


def test_resume_after_host_crash_in_kernel(base, neutral):
  ecu = km.EcuModel(base)

  class Crash(km.ModelBus):
    def send(self, arb_id, data):
      if self.n_cro == 6000:
        self.n_cro += 1
        raise KeyboardInterrupt
      super().send(arb_id, data)
  bus = Crash(ecu)
  with pytest.raises(KeyboardInterrupt):
    run(base, neutral, base, ecu=ecu, bus=bus)
  assert ecu.mode == 'kernel'
  rep, ecu, _ = run(base, neutral, base, ecu=ecu, bus=bus)   # fresh client, same session
  assert rep.done and bytes(ecu.flash) == neutral and not ecu.violations


# ---------------------------------------------------------------- hand-over race
def test_race_entry_won_erases_nothing(base, neutral):
  ecu = km.EcuModel(base, nvm_latency_ticks=4)
  rep, ecu, _ = run(base, neutral, base, ecu=ecu, opts=F.Options(race_entry=True, race_only=True))
  assert rep.entered_kernel_by == 'race' and ecu.mode == 'kernel' and ecu.erase_count == 0
  assert bytes(ecu.flash) == base
  assert ecu.power_cycle() == 'app'


def test_race_entry_won_then_full_flash(base, neutral):
  rep, ecu, _ = run(base, neutral, base, nvm_latency_ticks=4, opts=F.Options(race_entry=True))
  assert rep.entered_kernel_by == 'race' and rep.done and bytes(ecu.flash) == neutral


def test_race_entry_lost_still_consistent(base, neutral):
  rep, ecu, _ = run(base, neutral, base, nvm_latency_ticks=1, opts=F.Options(race_entry=True))
  assert rep.entered_kernel_by == 'clear_memory' and rep.done and bytes(ecu.flash) == neutral


# ---------------------------------------------------------------- interruptions
def _interrupt(src, dst, unit, at, how):
  n = {'i': 0}

  def fault(kind, addr):
    i = n['i']
    n['i'] += 1
    if i == at:
      return how
  ecu = km.EcuModel(unit, fault=fault)
  with pytest.raises((F.FatalStop, F.NoResponse, F.CcpError)):
    run(src, dst, unit, ecu=ecu)
  assert ecu.mode == 'off'
  return ecu, ecu.power_cycle()


def _pages(img, blk):
  """Pages the client programs in a block (all-FF pages are skipped)."""
  return sum(1 for a in range(blk, blk + 0x10000, F.PAGE) if img[a:a + F.PAGE] != b'\xff' * F.PAGE)


# fault-call order for the sum-neutral plan: 0 entry erase 0x10000; 1..n1 pages of 0x10000; n1+1 erase 0x50000;
# then the n5 pages of 0x50000, page 0x5FF00 (validity word) last. (n1, n5) = (198, 187) for the CX-5 target we used.
@pytest.mark.parametrize('at,how,expect', [
  (lambda n1, n5: 0, 'loss_before', {'app'}),                 # kernel entered, nothing erased yet
  (lambda n1, n5: 0, 'loss_mid', {'app_hang'}),               # inside block 0x10000
  (lambda n1, n5: 1, 'loss_mid', {'app_hang'}),
  (lambda n1, n5: n1 * 3 // 5, 'loss_mid', {'app_hang'}),
  (lambda n1, n5: n1, 'loss_mid', {'app_hang'}),
  (lambda n1, n5: n1 + 1, 'loss_before', {'app'}),            # between blocks: sum-neutral image boots
  (lambda n1, n5: n1 + 1, 'loss_mid', {'app_hang', 'boot_stuck'}),   # inside block 0x50000
  (lambda n1, n5: n1 + 2, 'loss_mid', {'boot_stuck'}),
  (lambda n1, n5: n1 + 1 + n5 // 2, 'loss_mid', {'boot_stuck'}),
  (lambda n1, n5: n1 + 1 + n5, 'loss_mid', {'boot_stuck'}),   # validity page half written
  (lambda n1, n5: n1 + 1 + n5, 'loss_before', {'boot_stuck'}),
], ids=['entry-before', 'entry-mid', 'p1', 'p-mid', 'p-last', 'between', 'erase5-mid', 'p5-first', 'p5-mid',
        'valid-mid', 'valid-before'])
def test_power_loss_state_table(base, neutral, at, how, expect):
  at = at(_pages(neutral, 0x10000), _pages(neutral, 0x50000))
  ecu, out = _interrupt(base, neutral, base, at, how)
  assert out in expect
  assert out != 'bricked'
  if out == 'app':                                   # CCP reachable: the same client finishes the job
    rep, ecu, _ = run(base, neutral, base, ecu=ecu)
    assert rep.done and bytes(ecu.flash) == neutral and ecu.power_cycle() == 'app'


def test_power_loss_between_blocks_plain_image_hangs(base, auth):
  # plain 3-block image: 0 entry erase, 1..n1 pages 0x10000, n1+1 erase 0x30000 -> sum no longer matches
  ecu, out = _interrupt(base, auth, base, _pages(auth, 0x10000) + 1, 'loss_before')
  assert out == 'app_hang'


def _drop_upload_in_window(lo, hi, which='cro'):
  """Lose the first UPLOAD (request or reply) issued while MTA0 is inside [lo, hi), tracked from the CROs."""
  st = {'mta': None, 'done': False, 'drop_reply': False}

  def cro(i, d):
    if d[0] == F.SET_MTA:
      st['mta'] = int.from_bytes(d[4:8], 'big')
    elif d[0] == F.UPLOAD and st['mta'] is not None:
      at = st['mta']
      st['mta'] += d[2]
      if not st['done'] and lo <= at < hi:
        st['done'] = True
        if which == 'cro':
          return True
        st['drop_reply'] = True
    return False

  def dto(i, d):
    if st['drop_reply']:
      st['drop_reply'] = False
      return True
    return False
  return st, cro, dto


@pytest.mark.parametrize('which', ['cro', 'dto'])
@pytest.mark.parametrize('lo', [0x5FC00, 0x5FC80, 0x5FDE8])
def test_lost_upload_inside_indirection_window_restarts_outside(base, neutral, which, lo):
  """A lost UPLOAD while reading through 0x5FC00-0x5FDFF must not restart with a SET_MTA into that window (the app
  turns it into a RAM pointer and the read-back check refuses)."""
  ecu = km.EcuModel(base)
  st, cro, dto = _drop_upload_in_window(lo, lo + 5, which)
  bus = km.ModelBus(ecu, drop_cro=cro, drop_dto=dto)
  rep, ecu, _ = run(base, neutral, base, ecu=ecu, bus=bus, opts=F.Options(precheck='full'))
  assert st['done'], 'the drop never triggered: the test does not exercise the window'
  assert rep.done and bytes(ecu.flash) == neutral and not ecu.violations
  # Only the app translates addresses. Once the kernel runs (from the first CLEAR_MEMORY) a SET_MTA to a page in
  # 0x5FC00-0x5FDFF is the real flash address and is how those pages are programmed.
  cros = [d for _, a, d in bus.sent if a == F.CRO_ID]
  in_app = cros[:next(i for i, d in enumerate(cros) if d[0] == F.CLEAR_MEMORY)]
  assert not any(d[0] == F.SET_MTA and F.INDIRECT_LO <= int.from_bytes(d[4:8], 'big') < F.INDIRECT_HI for d in in_app)


def test_restore_cli_needs_the_current_dump(base, neutral, tmp_path, capsys):
  p = {}
  for name, img in (('orig', base), ('patched', neutral)):
    p[name] = tmp_path / (name + '.bin')
    p[name].write_bytes(img)
  with pytest.raises(SystemExit):
    F.main(['restore', '--patched', str(p['patched']), '--unit-dump', str(p['orig'])])
  # the unit still holds the original image: a restore plan must refuse, not assume the unit matches --patched
  with pytest.raises(F.RefuseError):
    F.main(['restore', '--patched', str(p['patched']), '--unit-dump', str(p['orig']), '--current-dump', str(p['orig'])])
  assert F.main(['restore', '--patched', str(p['patched']), '--unit-dump', str(p['orig']),
                 '--current-dump', str(p['patched'])]) == 0
