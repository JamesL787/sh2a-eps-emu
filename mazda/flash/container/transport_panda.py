"""Panda transport for eps_uds_flash. REAL HARDWARE. Never imported by the tests or the dry run.

Refuses to construct unless the environment has EPS_FLASH_I_HAVE_A_BENCH_UNIT=1. Untested: it has not
been run against anything. Stop openpilot first (it owns the panda and its safety mode).

    import os; os.environ['EPS_FLASH_I_HAVE_A_BENCH_UNIT'] = '1'   # deliberate, by hand
    from transport_panda import PandaTransport
    from eps_uds_flash import EpsFlasher
    tr = PandaTransport(bus=<the bus the EPS is on>)
    EpsFlasher(tr).flash(open(vbf,'rb').read(), open(drv,'rb').read(), open(src,'rb').read(),
                         open(unit_dump,'rb').read(),
                         confirm=lambda plan: input('erase now? type YES: ') == 'YES')
"""
import collections
import os
import time

from eps_uds_flash import Transport

GUARD_ENV = 'EPS_FLASH_I_HAVE_A_BENCH_UNIT'


class PandaTransport(Transport):
    hardware = True             # eps_uds_flash refuses test-only drivers on this transport (review L4)

    def __init__(self, bus, serial=None):
        if os.environ.get(GUARD_ENV) != '1':
            raise RuntimeError('%s=1 is not set: refusing to open a panda' % GUARD_ENV)
        if bus is None:
            raise ValueError('give the CAN bus the EPS is on explicitly')
        from panda import Panda  # imported only past the guard
        self.p = Panda(serial)
        mode = None
        try:
            from opendbc.car.structs import CarParams
            mode = CarParams.SafetyModel.allOutput
        except Exception:
            mode = getattr(Panda, 'SAFETY_ALLOUTPUT', None)
        if mode is None:
            raise RuntimeError('cannot find the allOutput safety mode constant')
        self.p.set_safety_mode(mode)
        self.p.can_clear(0xFFFF)
        self.bus = bus
        self.q = collections.deque()

    def send(self, arb_id, data):
        self.p.can_send(arb_id, bytes(data), self.bus)

    def recv(self, timeout_s):
        end = time.monotonic() + timeout_s
        while True:
            if self.q:
                return self.q.popleft()
            for m in self.p.can_recv():
                if len(m) == 3:
                    addr, dat, bus = m
                else:
                    addr, _, dat, bus = m
                if bus == self.bus:
                    self.q.append((addr, bytes(dat)))
            if self.q:
                continue
            if time.monotonic() >= end:
                return None
            time.sleep(0.0002)

    def now(self):
        return time.monotonic()

    def sleep(self, s):
        time.sleep(max(0.0, s))
