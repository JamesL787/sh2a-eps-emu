"""
Step 6: interruption campaign on the real app + kernel (strict emulator). Runs the CCP client, cuts power (or CAN) at
an event-defined instant, then probes which recovery paths still answer: application (cyclic TX + CCP CONNECT),
kernel CCP (no power cut), the boot's start-up window (02 10 02 on 0x730 every 1 ms after power-on), and finally
re-runs the client where CCP answers.

  step6_cut.py CASE [--policy erased|keep|zero] [--image neutral|plain]
"""
import argparse
import collections
import json
import time

from ccp_emu import IMG, M, transport, Raw, target
import probe_harness as P
import eps_ccp_flash as C

CASES = {
  # name: (event kind, which occurrence (block/page address or index), delay after the event [s], action)
  'cm_before_handover': ('cm_sent', None, 0.060, 'power'),     # CLEAR_MEMORY accepted, NVM write pending
  'erase_10000_mid': ('erase_start', 0x10000, 0.200, 'power'),
  'page_10000_mid': ('program_start', 0x10800, 0.001, 'power'),
  'page_10000_between': ('program_done', 0x10800, 0.0002, 'power'),
  'between_blocks': ('program_done', 'last_10000', 0.030, 'power'),
  'erase_50000_mid': ('erase_start', 0x50000, 0.200, 'power'),
  'page_50000_mid': ('program_start', 0x50800, 0.001, 'power'),
  'page_50000_between': ('program_done', 0x50800, 0.0002, 'power'),
  'validity_page_mid': ('program_start', 0x5FF00, 0.001, 'power'),
  'can_loss_mid_block': ('program_done', 0x10800, 0.0, 'can'),
}


class Cut(Exception):
  pass


class CanCutTransport(C.Transport):
  """Drops everything both ways once .dead is set (CAN lost, power kept)."""

  def __init__(self, inner):
    self.inner, self.dead = inner, False

  def send(self, a, d):
    if not self.dead:
      self.inner.send(a, d)

  def recv(self, t):
    if self.dead:
      self.inner.sleep(t)
      return None
    return self.inner.recv(t)

  def now(self):
    return self.inner.now()

  def sleep(self, s):
    self.inner.sleep(s)


def probe_state(h, label, out):
  """After a reset: does the application run and answer CCP? Then: does the boot window answer?"""
  n0 = len(h.tx_log)
  h.run_for(1.5)
  ids = collections.Counter(i for t, i, d in h.tx_log[n0:])
  c = Raw(h)
  r = c.connect()
  ex = c.x([0x17, 0, 0, 0, 0, 0, 0, 0]) if r else None
  st = dict(tx_ids={hex(k): v for k, v in ids.items()}, ccp=bool(r), exchange_id=ex and ex.hex(' '),
            pc=hex(h.b.cpu.s.pc), check=C.check_image(h.code_flash()))
  # the boot start-up window (also a fresh power-on)
  tp = h.transport()
  r2, dt = M.enter_via_window(h, tp)
  st['boot_window'] = (r2[1].hex(' ') if r2 else None, round(dt * 1e3, 2))
  out[label] = st
  return st


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument('case', choices=sorted(CASES))
  ap.add_argument('--policy', default='erased')
  ap.add_argument('--image', default='neutral')
  ap.add_argument('--no-resume', action='store_true')
  a = ap.parse_args()
  kind, which, delay, action = CASES[a.case]
  stock = open(IMG, 'rb').read()
  dst = target(a.image)
  t0w = time.time()
  h = P.new(IMG, probes={}, indeterminate=a.policy)
  h.run_for(8.0)
  base_tp = transport(h)
  cut_tp = CanCutTransport(base_tp)
  out = dict(case=a.case, policy=a.policy, image=a.image)
  last_10000 = max(p for p in range(0x10000, 0x20000, 0x100) if dst[p:p + 0x100] != b'\xff' * 0x100)
  if which == 'last_10000':
    which = last_10000
  armed = {'done': False}

  def fire(t):
    if armed['done']:
      return
    armed['done'] = True
    out['cut_at'] = round(t, 6)
    if action == 'power':
      h.schedule_power_cycle(t)
    else:
      cut_tp.dead = True
      out['can_cut_at'] = round(h.now(), 6)

  orig_event = h.rom.event

  def ev(k, detail):
    orig_event(k, detail)
    if k == kind and int(detail.split('+')[0].split()[0], 16) == which:
      fire(h.now() + delay)
  h.rom.event = ev
  if kind == 'cm_sent':
    orig_send = base_tp.send

    def snd(arb, d):
      orig_send(arb, d)
      if d[0] == C.CLEAR_MEMORY:
        fire(h.now() + delay)
    base_tp.send = snd

  fl = C.Flasher(cut_tp, stock, dst, stock, C.Options(end_session=False), log=None)
  try:
    fl.run()
    out['first_run'] = 'completed (cut did not fire?)'
  except Exception as e:
    out['first_run'] = f'{type(e).__name__}: {str(e)[:160]}'
  out['erased'] = [hex(x) for x in fl.rep.erased]
  out['pages_programmed'] = fl.rep.pages_programmed
  out['events'] = [e for e in h.events if e[1] not in ('power_on',)][-6:]
  out['rom_tail'] = [e for e in h.rom.events if e[1] in ('ABORT', 'indeterminate_resolved', 'erase_start',
                                                         'erase_done')][-5:]
  out['boot_block_touched'] = h.rom.boot_block_touched
  if action == 'can':
    # CAN comes back, power kept: kernel still there? resume with a fresh client.
    cut_tp.dead = False
    c = Raw(h)
    out['kernel_after_can_loss'] = (c.x([5, 0, 0x11, 0x17]) or b'').hex(' ')
  else:
    probe_state(h, 'after_cut', out)
  if not a.no_resume:
    try:
      if action == 'power':
        h.power_cycle(why='before resume')
        h.run_for(1.5)
      fl2 = C.Flasher(transport(h), stock, dst, stock, C.Options(end_session=False), log=None)
      rep = fl2.run()
      out['resume'] = dict(done=rep.done, erased=[hex(x) for x in rep.erased], pages=rep.pages_programmed,
                           entered_by=rep.entered_kernel_by)
    except Exception as e:
      out['resume'] = f'{type(e).__name__}: {str(e)[:200]}'
    out['flash_eq_target'] = h.code_flash() == dst
    out['boot_block_touched_end'] = h.rom.boot_block_touched
  out['wall_s'] = round(time.time() - t0w, 1)
  print(json.dumps(out, indent=1, default=str))
  json.dump(out, open(f'step6_{a.case}_{a.policy}_{a.image}.json', 'w'), indent=1, default=str)


if __name__ == '__main__':
  main()
