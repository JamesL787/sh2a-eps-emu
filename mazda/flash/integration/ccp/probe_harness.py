"""
Instrumented FlashHarness (subclass): PC breakpoints with timestamps,
PA5 / internal-WDT / CAN-TX / FCU trace sampled at a fine step. Emulator only.
"""
import collections
from ccp_emu import M, IMG

# PC -> name. App addresses [read CCP_ROUTE.md 1.1], kernel ROM + RAM copy [read 1.2, 2].
PROBES = {
  0x39DFA: 'app_ccp_dispatch', 0x24D7A: 'app_nvm_queue', 0x25100: 'nvm_cb_25100', 0x3A38C: 'app_handover',
  0x88B2: 'k_entry', 0xA7B2: 'k_sys_init', 0xA79C: 'k_periph_init', 0xAA3E: 'k_port_init', 0xADB4: 'k_section_copy',
  0xA014: 'k_can_init', 0xFFF86BB4: 'k_wdt_timer_init', 0xFFF86000: 'rk_entry', 0xFFF86880: 'rk_main',
  0xFFF869E8: 'k_flash_init', 0xFFF8666C: 'k_dispatch', 0xFFF86B40: 'k_erase', 0xFFF86A18: 'k_flush',
  0xFFF86ADE: 'k_put_byte', 0xFFF86BC6: 'k_wdt_service', 0x9028: 'k_rk_reset_hang', 0xACF0: 'k_dfl_erase_flashreq',
  0xFFF868F6: 'k_enter_pe',
}


class ProbeHarness(M.FlashHarness):
  def __init__(self, *a, probes=PROBES, quiet_probes=('k_wdt_service', 'k_put_byte', 'app_ccp_dispatch', 'k_dispatch'),
               **kw):
    self.probes = dict(probes)
    self.quiet = set(quiet_probes)
    self.hits = collections.defaultdict(list)     # name -> [t]  (quiet ones: counted, first 50 + last kept)
    self.hit_regs = []                            # (t, name, r4, r5) for loud probes
    super().__init__(*a, **kw)

  def _power_on(self, ram, why):
    super()._power_on(ram, why)
    self.b.stops = sorted(set(self.b.stops) | set(self.probes))

  def _on_stop(self, b, pc):
    name = self.probes.get(pc)
    if name is not None:
      t = self.now()
      lst = self.hits[name]
      if name in self.quiet and len(lst) > 50:
        lst[-1] = t
      else:
        lst.append(t)
      self._cnt[name] = self._cnt.get(name, 0) + 1
      if name not in self.quiet:
        s = b.cpu.s
        self.hit_regs.append((round(t, 6), name, s.r[4], s.r[5]))
      if not (self.stub_driver and (pc - M.STUB_BASE) in M.STUB_TRAPS):
        return True
    return super()._on_stop(b, pc)

  _cnt = None

  def first(self, name):
    v = self.hits.get(name)
    return v[0] if v else None

  def count(self, name):
    return (self._cnt or {}).get(name, 0)


def new(img=IMG, **kw):
  h = ProbeHarness.__new__(ProbeHarness)
  h._cnt = {}
  ProbeHarness.__init__(h, img, **kw)
  return h


class Sampler:
  """Steps the harness in fixed increments and records PA5 edges, WDT reloads, FENTRYR, a RAM byte and CAN TX."""

  def __init__(self, h, step=0.1e-3, ram_watch=()):
    self.h, self.step = h, step
    self.pa5_edges = []
    self.wdt_reloads = []
    self.fentry = []
    self.ram = {a: [] for a in ram_watch}
    self._pa5 = None
    self._wdt_rel = None
    self._fe = None
    self._b = None

  def sample(self):
    h = self.h
    b = h.b
    if b is not self._b:                         # new MCU instance after a reset
      self._b = b
      self._pa5 = self._wdt_rel = self._fe = None
    t = h.now()
    v = (b.cpu.read(0xFF464000, 2) >> 5) & 1
    if v != self._pa5:
      self.pa5_edges.append(t)
      self._pa5 = v
    w = b.m.wdt.reload_t
    if w != self._wdt_rel:
      self.wdt_reloads.append(h._t_base + w / M.F)
      self._wdt_rel = w
    fe = b.m.fcu.fentry
    if fe != self._fe:
      self.fentry.append((t, fe))
      self._fe = fe
    for a, lst in self.ram.items():
      x = b.cpu.read(a, 1)
      if not lst or lst[-1][1] != x:
        lst.append((t, x))

  def run(self, dur):
    end = self.h.now() + dur
    while self.h.now() < end - 1e-12:
      self.h.run_for(min(self.step, end - self.h.now()))
      self.sample()


def max_gap(ts, lo=None, hi=None):
  ts = [t for t in ts if (lo is None or t >= lo) and (hi is None or t <= hi)]
  if len(ts) < 2:
    return None, None
  g = max(range(1, len(ts)), key=lambda i: ts[i] - ts[i - 1])
  return ts[g] - ts[g - 1], ts[g - 1]
