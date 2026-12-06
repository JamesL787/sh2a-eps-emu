#!/usr/bin/env python3
"""Pure-Python model of the KJ01 boot's diagnostic/download behaviour, as a Transport.

The tester side (eps_uds_flash) talks to it exactly as it would to a CAN bus: send(arb_id, data),
recv(timeout_s), now(), sleep(s). Time is simulated; nothing waits in real time.

Modelled from our reading of the boot block [read] unless marked [model choice]; the parts that disagreed
with the real boot code in the emulator were aligned to it (integration/uds/RESULTS.md, step 2):
- reset -> FCU start-up -> reprogramming request (0xAA551002) / app_valid_check / start-up window of
  21 ticks in which only `02 10 02|82` on 0x730/0x7DF is accepted, then the application
- ISO-TP on 0x730 -> 0x738, DLC 8 only, request <= 0x402 bytes, FC 30 00 00, CFs 1 tick apart, N_Cr 200 ticks
- 10 01/02, 11 01, 22 (F188, F111-3, F170.., D100, F162), 27 01/02 (LFSR; the secret is read from the image),
  31 0301 / FF00 / FF01 / 0304, 34 / 36 / 37, 3E; NRCs as the boot sends them
- 34: max 8 per session (driver included), mode 1 = only 0xFFF80000 <= 0x800, mode 2 = memory table
- 36: sequence from 1, wraps, previous seq repeated up to 3 times, <= 0x400 bytes, 0x100 alignment
  (NRC 0x72), FF padding to the page end, the boot's byte cipher for 0xC000..0x5FFFF, `7F 36 78` first
- FF00 erases the data-flash flag block and programs "Writ", then erases; 0304 clears "Writ" only after
  >= 2 segments in this session, then runs app_valid_check
- S3 = 5 s in the programming session, reloaded by every response and by functional `02 3E 80`,
  stopped while a multi-frame request is being received; expiry = reset
- `7F sid 78` before erase / flash write / CRC and every 2.5 s while busy; frames are ignored while busy

[model choice] where the code reading is silent: programming a page that is not blank fails (NRC 0x72); a 9th
34 gets NRC 0x70; FF01 needs the driver initialised; erase time 0.6 s per 64 KB; page write 1.5 ms.

Fault injection: set `kill = fn(req: bytes, index: int) -> None | 'before' | 'mid' | 'mid_writ' | 'after'`.
The model then loses power at that point of that request ('mid' = an interrupted erase / half the pages done,
'mid_writ' = during FF00's "Writ" step: after the flag-block erase if 0x6008 was not blank, else during the Writ
program, which leaves a partly programmed word that is neither blank nor "Writ").
An interrupted code-flash erase (FF00 'mid', or the guard driver's init erase 'mid') leaves the bytes chosen by
`partial(addr, old_block_bytes) -> new_block_bytes`; the default erases the first half of the block. Real cells are
not all-or-nothing: tests use patterns that keep any subset, the validity word 0x5FFFE included.

Data flash (review M1, boot 0x2014 / 0x21F8 / 0x17AC / 0x2102 [read]): only the flag block 0x6000-0x67FF is
modelled, as the two 8-byte words the boot looks at: df6000 (None = blank, 0xAA551002 = the application's
reprogramming request) and df6008 (None = blank, b'Writ\0\0\0\0', or anything else). At start-up a non-blank
0x6000 makes the boot erase the whole block; app_valid_check treats only an exact "Writ" as invalid. FF00 blank-
checks 0x6008: blank -> program Writ; not blank -> erase the block (Writ-less window), then program Writ.

Driver: the role of the downloaded blob comes from its sha256 (eps_vbf.DRIVER_ALLOW): 'guard' erases 0x50000 at
`31 01 0301` (0.45 s, interruptible by kill 'mid' on the 0301 request); 'diag:K' initialises but refuses every
erase/write (NRC 0x72; the boot has set Writ first, as on the real boot); anything else behaves as production.
"""
import heapq
import itertools
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eps_vbf as V  # noqa: E402
import image_secrets  # noqa: E402  (path set by eps_vbf)
from eps_uds_flash import Transport  # noqa: E402

TICK = 0.001
FRAME_S = 0.00025           # one 8-byte frame at 500 kbit/s
PHYS, FUNC, RESP = 0x730, 0x7DF, 0x738
INF = float('inf')

BOOT_DIDS = {0xF111: b'KJ01-3210X-A-' + bytes(11), 0xF112: b'KJ01-3210X-A-' + bytes(11),
             0xF113: b'KJ01-3210X-A-' + bytes(11), 0xF188: b'KJ01-3210X-A-00' + bytes(9),
             0xF18C: bytes(16), 0xF162: b'\x04',
             0xF170: b'\x05\x03\x00', 0xF171: b'\x03\x12\x00', 0xF172: b'\x01\x34\x00', 0xF173: b'\x03\x08\x00',
             0xF174: b'\x01\x05\x00', 0xF175: b'\x01\x17\x00', 0xF176: b'\x03\x25\x00', 0xF177: b'\x01\x07\x00',
             0xF178: b'\x01\x09\x00', 0xF17B: b'\x01\x21\x00'}


class Nrc(Exception):
    def __init__(self, nrc):
        self.nrc = nrc


WRIT = b'Writ\0\0\0\0'
REQ = 0xAA551002


class BootModel(Transport):
    hardware = False

    def __init__(self, image, *, writ=False, reprog=False, powered=True, app_alive=True, app_conditions_ok=True,
                 erase_s=0.6, page_s=0.0015, fcu_start_s=0.004, window_ticks=21, s3_s=5.0, seed=None, df6008=None):
        self.flash = bytearray(image)
        self.secrets = image_secrets.ImageSecrets(bytes(image))   # this unit's boot key and byte cipher
        self.df6000 = REQ if reprog else None
        self.df6008 = df6008
        if writ:
            self.df6008 = WRIT
        self.partial = None
        self.device = 'R5F72A07'        # product-MAT device name (PIM variants)
        self.erased_session = set()     # blocks FF00'd (or guard-erased) since the last reset / 10 02
        self.program_without_erase = [] # 36 to a block not erased in the same session (must stay empty)
        self.pe_cycles = {}             # erase count per block (manual p.1109: 100 guaranteed)
        self.init_fails_at = None       # test hook: driver init fails at this stage (1..7 diag, 8 = full init)
        self.driver_len = 0
        self.driver_role = None
        self.app_alive, self.app_conditions_ok = app_alive, app_conditions_ok
        self.erase_s, self.page_s, self.fcu_start_s = erase_s, page_s, fcu_start_s
        self.window_ticks, self.s3_s = window_ticks, s3_s
        self.fixed_seed = seed
        self._seed_ctr = 0x1234
        self.t = 0.0
        self.out, self.events, self._seq = [], [], itertools.count()
        self.epoch = 0
        self.frames_in = 0
        self.req_index = 0
        self.kill = None
        self.trace = []          # (t, text) of model-side state changes
        self.resets = 0
        self.powered = False
        self.state = 'off'
        self._clear_volatile()
        if powered:
            self.power_on()

    # ---- data flash flag block ------------------------------------------------------------------
    @property
    def writ(self):
        return self.df6008 == WRIT

    @writ.setter
    def writ(self, v):
        self.df6008 = WRIT if v else None

    @property
    def reprog(self):
        return self.df6000 == REQ

    def _flag_erase(self):
        self.df6000 = self.df6008 = None

    def _erase_partial(self, a, n):
        old = bytes(self.flash[a:a + n])
        new = self.partial(a, old) if self.partial else b'\xFF' * (n // 2) + old[n // 2:]
        assert len(new) == n
        self.flash[a:a + n] = new

    # ---- Transport ------------------------------------------------------------------------------
    def now(self):
        return self.t

    def sleep(self, s):
        self.advance(self.t + s)

    def send(self, arb_id, data):
        self.advance(self.t + FRAME_S)
        self.frames_in += 1
        if self.powered:
            self._rx_frame(arb_id, bytes(data))

    def recv(self, timeout_s):
        deadline = self.t + max(0.0, timeout_s)
        while True:
            to = self.out[0][0] if self.out else INF
            te = self.events[0][0] if self.events else INF
            if to <= te and to <= deadline:
                tt, _, arb, data = heapq.heappop(self.out)
                self.t = max(self.t, tt)
                return arb, data
            if te <= deadline:
                self._run_next_event()
                continue
            self.t = max(self.t, deadline)
            return None

    # ---- time / events --------------------------------------------------------------------------
    def advance(self, t_target):
        while self.events and self.events[0][0] <= t_target:
            self._run_next_event()
        self.t = max(self.t, t_target)

    def _run_next_event(self):
        tt, _, ep, fn = heapq.heappop(self.events)
        self.t = max(self.t, tt)
        if ep is None or ep == self.epoch:
            fn()

    def _at(self, dt, fn, persistent=False):
        heapq.heappush(self.events, (self.t + dt, next(self._seq), None if persistent else self.epoch, fn))

    def _note(self, s):
        self.trace.append((self.t, s))

    # ---- power / reset --------------------------------------------------------------------------
    def _clear_volatile(self):
        self.session = 1
        self.sec, self.seed = 0, None
        self.driver_ram = bytearray(V.DRIVER_MAX)
        self.driver_ready = False
        self.driver_len = 0
        self.driver_role = None
        self.dl_mode = 1
        self.seg_count = 0
        self.xfer = None
        self.busy_until = 0.0
        self.rx = None
        self.tx_rest = None
        self.s3_token = None

    def power_off(self):
        self._note('power off')
        self.powered, self.state = False, 'off'
        self.epoch += 1
        self.out.clear()
        self._clear_volatile()

    def power_on(self):
        self.powered = True
        self._note('power on')
        self._reset()

    def schedule_power_on(self, at):
        heapq.heappush(self.events, (at, next(self._seq), None, self.power_on))

    def _reset(self):
        self.resets += 1
        self.epoch += 1
        self._clear_volatile()
        self.state = 'starting'
        self._at(self.fcu_start_s, self._boot_start)

    def app_valid(self):
        lo = struct.unpack_from('>H', self.flash, V.VALID_LO_AT)[0]
        hi = struct.unpack_from('>H', self.flash, V.VALID_HI_AT)[0]
        return (not self.writ) and lo == V.VALID_WORD and hi in (0xFFFF - V.VALID_WORD, V.VALID_WORD)

    def _boot_start(self):
        self.erased_session = set()
        req = self.df6000 is not None and self.df6000 == REQ
        if self.df6000 is not None:
            self._flag_erase()                          # boot 0x2014: non-blank 0x6000 -> erase the flag block
        if req:
            self.state, self.session, self.dl_mode = 'boot', 2, 1
            self._note('boot: reprogramming request -> programming session')
            self._respond(bytes([0x50, 0x02, 0x00, 0x19, 0x01, 0xF4]))
        elif self.app_valid():
            self.state = 'window'
            self._at(self.window_ticks * TICK, self._window_end)
        else:
            self.state, self.session = 'boot', 1
            self._note('boot: application invalid -> boot default session')

    def _window_end(self):
        if self.state == 'window':
            self.state = 'app'
            self._note('application started')

    # ---- CAN / ISO-TP ---------------------------------------------------------------------------
    def _emit(self, data, dt=0.0):
        f = bytes(data) + bytes(8 - len(data))       # boot pads TX with 0x00
        heapq.heappush(self.out, (self.t + dt, next(self._seq), RESP, f))

    def _s3_reload(self):
        if self.state == 'boot' and self.session == 2:
            tok = object()
            self.s3_token = tok
            self._at(self.s3_s, lambda: self._s3_expire(tok))

    def _s3_expire(self, tok):
        if tok is self.s3_token and self.t >= self.busy_until:
            self._note('S3 expired -> reset')
            self._reset()

    def _respond(self, payload, dt=TICK):
        self._s3_reload()
        if len(payload) <= 7:
            self._emit(bytes([len(payload)]) + payload, dt)
            return
        n = len(payload)
        self._emit(bytes([0x10 | (n >> 8), n & 0xFF]) + payload[:6], dt)
        self.tx_rest = (payload[6:], object())
        tok = self.tx_rest[1]
        self._at(dt + 0.1, lambda: self._tx_fc_timeout(tok))

    def _tx_fc_timeout(self, tok):
        if self.tx_rest and self.tx_rest[1] is tok:
            self.tx_rest = None

    def _send_cfs(self):
        rest, _ = self.tx_rest
        self.tx_rest = None
        sn = 1
        for i in range(0, len(rest), 7):
            self._emit(bytes([0x20 | sn]) + rest[i:i + 7], TICK * (i // 7 + 1))
            sn = (sn + 1) & 0xF
        self._s3_reload()

    def _rx_frame(self, arb, d):
        if self.state in ('off', 'starting') or len(d) != 8:
            return
        if self.state == 'window':
            if arb in (PHYS, FUNC) and d[:3] in (b'\x02\x10\x02', b'\x02\x10\x82'):
                self.state = 'boot'
                self._note('start-up window: 10 02 seen, staying in boot')
                self._request(d[1:3], arb == FUNC)
            return
        if self.state == 'app' and not self.app_alive:
            return
        if self.t < self.busy_until:
            return
        if arb == FUNC:
            if d[:3] == b'\x02\x3E\x80':
                if self.state == 'boot' and self.session == 2:
                    self.s3_token = None
                    self._s3_reload()
                return
            if 1 <= d[0] <= 7:
                self._request(d[1:1 + d[0]], True)
            return
        if arb != PHYS:
            return
        pci = d[0] >> 4
        if pci == 0:
            n = d[0] & 0xF
            if 1 <= n <= 7:
                self._request(d[1:1 + n], False)
        elif pci == 1:
            n = ((d[0] & 0xF) << 8) | d[1]
            if n > 0x402:
                self._emit(b'\x32\x00\x00', TICK)
                return
            self.s3_token = None                       # S3 stopped during reception
            tok = object()
            self.rx = {'n': n, 'buf': bytearray(d[2:8]), 'sn': 1, 'tok': tok}
            self._emit(b'\x30\x00\x00', TICK)
            self._at(0.2, lambda: self._rx_timeout(tok))
        elif pci == 2:
            rx = self.rx
            if not rx:
                return
            if d[0] & 0xF != rx['sn']:
                self._note('ISO-TP CF sequence error')
                self.rx = None
                self._s3_reload()
                return
            rx['buf'] += d[1:8]
            rx['sn'] = (rx['sn'] + 1) & 0xF
            tok = object()
            rx['tok'] = tok
            self._at(0.2, lambda: self._rx_timeout(tok))
            if len(rx['buf']) >= rx['n']:
                self.rx = None
                self._request(bytes(rx['buf'][:rx['n']]), False)
        elif pci == 3 and d[0] == 0x30 and self.tx_rest:
            self._send_cfs()

    def _rx_timeout(self, tok):
        if self.rx and self.rx['tok'] is tok:
            self.rx = None
            self._note('ISO-TP N_Cr timeout')
            self._s3_reload()

    # ---- UDS ------------------------------------------------------------------------------------
    def _request(self, req, functional):
        idx = self.req_index
        self.req_index += 1
        k = self.kill(req, idx) if self.kill else None
        if k == 'before':
            self.power_off()
            return
        sid = req[0]
        try:
            if self.state == 'app':
                res = self._app(req)
            else:
                res = self._boot(req, k)
        except Nrc as e:
            if sid in (0x36, 0x37):
                self.xfer = None                       # real boot: any NRC to 36/37 ends the transfer [tested]
            if k:
                self.power_off()
                return
            if functional and e.nrc in (0x11, 0x12, 0x31):
                return
            self._respond(bytes([0x7F, sid, e.nrc]))
            return
        if k:
            self.power_off()
            return
        resp, dur, pending, after = res
        if pending:
            self.busy_until = self.t + dur
            self._emit(bytes([0x03, 0x7F, sid, 0x78]), TICK / 2)
            n = 1
            while 2.5 * n < dur:
                self._emit(bytes([0x03, 0x7F, sid, 0x78]), 2.5 * n)
                n += 1
        if resp is not None:
            self._respond(resp, max(dur, TICK))
        if after:
            self._at(max(dur, TICK) + 0.01, after)

    def _app(self, req):
        sid = req[0]
        if sid == 0x22 and len(req) == 3:
            did = (req[1] << 8) | req[2]
            if did == 0xF188:
                pn = b'KSD5-3210X-' + bytes([self.flash[V.PN_AT]]) + b'-00' + bytes(9)
                return b'\x62\xF1\x88' + pn, 0, False, None
            if did == 0xF111:
                return b'\x62\xF1\x11' + b'KSD5-3210X-A-' + bytes(11), 0, False, None
            if did == 0xD100:
                return b'\x62\xD1\x00\x01', 0, False, None
            raise Nrc(0x31)
        if sid == 0x10 and len(req) == 2:
            if req[1] == 0x02:
                if not self.app_conditions_ok:
                    raise Nrc(0x22)

                def handover():
                    self.df6000 = REQ
                    self._note('app: wrote 0xAA551002, reset')
                    self._reset()
                return None, 0, False, handover
            if req[1] in (0x01, 0x03):
                return bytes([0x50, req[1], 0x00, 0x32, 0x01, 0xF4]), 0, False, None
            raise Nrc(0x12)
        if sid == 0x11 and len(req) == 2 and req[1] == 0x01:
            return b'\x51\x01', 0, False, self._reset
        if sid == 0x3E and len(req) == 2:
            return b'\x7E\x00', 0, False, None
        if sid in (0x27, 0x34, 0x35, 0x36, 0x37):
            raise Nrc(0x7F)
        raise Nrc(0x11)

    def _boot(self, req, k):
        sid = req[0]
        if sid in (0x27, 0x31, 0x34, 0x35, 0x36, 0x37) and self.session != 2:
            raise Nrc(0x7F)
        h = {0x10: self._s10, 0x11: self._s11, 0x22: self._s22, 0x27: self._s27, 0x31: self._s31,
             0x34: self._s34, 0x36: self._s36, 0x37: self._s37, 0x3E: self._s3e}.get(sid)
        if h is None:
            raise Nrc(0x11)
        return h(req, k)

    def _s10(self, req, k):
        if len(req) != 2:
            raise Nrc(0x13)
        sub = req[1] & 0x7F
        if sub == 0x01:
            return bytes([0x50, 0x01, 0x00, 0x32, 0x01, 0xF4]), 0, False, self._reset
        if sub == 0x02:
            self.sec, self.seed = 0, None
            self.driver_ready = False
            self.driver_ram = bytearray(V.DRIVER_MAX)
            self.driver_len, self.driver_role = 0, None
            self.erased_session = set()
            self.dl_mode, self.seg_count, self.xfer, self.session = 1, 0, None, 2
            return bytes([0x50, 0x02, 0x00, 0x19, 0x01, 0xF4]), 0, False, None
        raise Nrc(0x12)

    def _s11(self, req, k):
        if len(req) != 2:
            raise Nrc(0x13)
        if req[1] & 0x7F != 0x01:
            raise Nrc(0x12)
        return b'\x51\x01', 0, False, self._reset

    def _s22(self, req, k):
        if len(req) != 3:
            raise Nrc(0x13)
        did = (req[1] << 8) | req[2]
        if did == 0xD100:
            v = bytes([self.session])
        elif did in BOOT_DIDS:
            v = BOOT_DIDS[did]
        else:
            raise Nrc(0x31)
        return bytes([0x62, req[1], req[2]]) + v, 0, False, None

    def _s3e(self, req, k):
        if len(req) != 2:
            raise Nrc(0x13)
        if req[1] & 0x7F:
            raise Nrc(0x12)
        return (None if req[1] & 0x80 else b'\x7E\x00'), 0, False, None

    def _gen_seed(self):
        if self.fixed_seed is not None:
            return bytes(self.fixed_seed)
        self._seed_ctr = (self._seed_ctr * 0x1D + 3) & 0xFFFFFF
        s = self._seed_ctr.to_bytes(3, 'big')
        return s if s != b'\0\0\0' else b'\x03\x1D\x65'

    def _s27(self, req, k):
        if len(req) < 2:
            raise Nrc(0x13)
        sub = req[1] & 0x7F
        if (sub + 1) >> 1 != 1:
            raise Nrc(0x12)
        if sub == 0x01:
            if len(req) != 2:
                raise Nrc(0x13)
            if self.sec == 2:
                return b'\x67\x01\x00\x00\x00', 0, False, None
            self.seed, self.sec = self._gen_seed(), 1
            return b'\x67\x01' + self.seed, 0, False, None
        if len(req) != 5:
            raise Nrc(0x13)
        if self.sec != 1:
            raise Nrc(0x24)
        if bytes(req[2:5]) == self.secrets.key(self.seed):
            self.sec = 2
            return b'\x67\x02', 0, False, None
        self.sec, self.seed = 0, None
        raise Nrc(0x35)

    @staticmethod
    def _range_ok(addr, n):
        if n == 0:
            return False
        i, j = V.table_index(addr), V.table_index(addr + n - 1)
        return i >= 0 and j >= 0 and j >= i

    def _crc_flash(self, a, n):
        return V.crc16(V.to_file_form(a, bytes(self.flash[a:a + n]), self.secrets))

    def _erase(self, a, n):
        self.flash[a:a + n] = b'\xFF' * n

    def _s31(self, req, k):
        if self.sec != 2:
            raise Nrc(0x33)
        if len(req) < 4:
            raise Nrc(0x13)
        if req[1] != 0x01:
            raise Nrc(0x12)
        rid = (req[2] << 8) | req[3]
        if rid == 0x0301:
            if len(req) != 8:
                raise Nrc(0x13)
            r = self.driver_ram
            if (r[0], r[2], r[3]) != (0x01, 0x50, 0x22):
                raise Nrc(0x22)
            role = V.driver_role(bytes(r[:self.driver_len]), test_only=True)
            if role.startswith('diag:pim'):             # product-MAT device name check
                if self.device != 'R5F72A0' + role[-1]:
                    raise Nrc(0x22)
                stage = 3
            else:
                stage = int(role[5:]) if role.startswith('diag:') else 8
            if self.init_fails_at is not None and stage >= self.init_fails_at:
                raise Nrc(0x22)                         # driver init returned an error (code stays in driver RAM)
            if role == 'guard':                         # init erases 0x50000 (no data-flash access)
                if k == 'mid':
                    self._erase_partial(0x50000, 0x10000)
                    return None, 0, False, None         # power is cut by the caller
                self._erase(0x50000, 0x10000)
                self.erased_session.add(0x50000)
                self.pe_cycles[0x50000] = self.pe_cycles.get(0x50000, 0) + 1
                self._note('guard driver init: 0x50000 erased')
                self.driver_ready, self.dl_mode, self.driver_role = True, 2, role
                return b'\x71\x01\x03\x01\x10', 0.45, True, None
            self.driver_ready, self.dl_mode, self.driver_role = True, 2, role
            return b'\x71\x01\x03\x01\x10', 0, False, None
        if rid in (0xFF00, 0xFF01):
            if len(req) != 12:
                raise Nrc(0x13)
            if not self.driver_ready:
                raise Nrc(0x22)
            a, n = struct.unpack('>II', req[4:12])
            if rid == 0xFF00:
                # boot 0x21F8, before the range check [tested on the real boot]: blank-check 0x6008 (0x17AC);
                # not blank -> erase the flag block (no Writ from here) -> program Writ (0x18F4)
                window = self.df6008 is not None
                if window:
                    self._flag_erase()
                    self.windows = getattr(self, 'windows', 0) + 1
                if k == 'mid_writ':
                    if not window:
                        self.df6008 = b'Wr\xff\xff\xff\xff\xff\xff'    # Writ program cut: neither blank nor Writ
                    return None, 0, False, None
                self.df6008 = WRIT
            if not self._range_ok(a, n):
                raise Nrc(0x31)
            if rid == 0xFF01:
                c = self._crc_flash(a, n)
                return b'\x71\x01\xFF\x01\x10' + struct.pack('>H', c), 0.02 + n / 0x10000 * 0.83, True, None
            if self.driver_role and self.driver_role.startswith('diag'):
                raise Nrc(0x72)                         # diagnostic driver: policy window empty
            self._note('Writ set; erase 0x%05X+0x%X' % (a, n))
            self.erased_session.add(a)
            self.pe_cycles[a] = self.pe_cycles.get(a, 0) + 1
            if k == 'mid':
                self._erase_partial(a, n)
            else:
                self._erase(a, n)
            return b'\x71\x01\xFF\x00\x10', 0.03 + max(0.05, self.erase_s * n / 0x10000), True, None
        if rid == 0x0304:
            if len(req) != 4:
                raise Nrc(0x13)
            if self.seg_count >= 2:
                self._flag_erase()
                self._note('Writ cleared')
            return b'\x71\x01\x03\x04\x10' + (b'\x02' if self.app_valid() else b'\x01'), 0.072, True, None
        raise Nrc(0x31)

    def _s34(self, req, k):
        if self.sec != 2:
            raise Nrc(0x33)
        if len(req) != 11:
            raise Nrc(0x13)
        if req[1] != 0x00 or req[2] != 0x44:
            raise Nrc(0x31)
        if self.xfer is not None:
            raise Nrc(0x22)
        a, n = struct.unpack('>II', req[3:11])
        if self.dl_mode == 1:
            if a != V.DRIVER_ADDR or not 0 < n <= V.DRIVER_MAX:
                raise Nrc(0x31)
        elif not self._range_ok(a, n):
            raise Nrc(0x31)
        if self.seg_count >= 8:
            raise Nrc(0x31)                            # real KJ01 boot [tested in sh2a-eps-emu]
        self.seg_count += 1
        if self.dl_mode == 1:
            self.driver_len = n
        self.xfer = {'start': a, 'len': n, 'addr': a, 'rem': n, 'exp': 1, 'prev': None, 'rep': 0,
                     'ram': self.dl_mode == 1}
        return b'\x74\x20\x04\x02', 0, False, None

    def _s36(self, req, k):
        x = self.xfer
        if x is None:
            raise Nrc(0x24)
        if len(req) < 2:
            raise Nrc(0x13)
        seq, data = req[1], bytes(req[2:])
        if len(data) > 0x400:
            raise Nrc(0x13)
        if seq != x['exp']:
            if seq == x['prev']:
                x['rep'] += 1
                if x['rep'] > 3:
                    raise Nrc(0x71)
                return bytes([0x76, seq]), 0, False, None
            raise Nrc(0x73)
        if len(data) > x['rem']:
            raise Nrc(0x71)
        a = x['addr']
        if x['ram']:
            off = a - V.DRIVER_ADDR
            self.driver_ram[off:off + len(data)] = data
            x['addr'] += len(data)
            dur, pend = 0, False
        else:
            if a % 0x100:
                raise Nrc(0x72)
            if self.driver_role and (self.driver_role.startswith('diag') or self.driver_role == 'guard'):
                raise Nrc(0x72)                         # no write in diagnostic / guard variants
            blk = V.MEM_TABLE[V.table_index(a)][0]
            if blk not in self.erased_session:          # manual p.981: never program twice; a blank read cannot
                self.program_without_erase.append(a)    #   tell a cut program from an erased page
            plain = V.to_flash_form(a, data, self.secrets)
            pad = (-(a + len(plain))) % 0x100
            plain += b'\xFF' * pad
            entry = V.MEM_TABLE[V.table_index(a)]
            plain = plain[:entry[1] - a]                              # clip to block end
            pages = [plain[i:i + 0x100] for i in range(0, len(plain), 0x100)]
            if k == 'mid':
                pages = pages[:len(pages) // 2]
            for i, pg in enumerate(pages):
                p = a + i * 0x100
                if self.flash[p:p + len(pg)] != b'\xFF' * len(pg):
                    raise Nrc(0x72)                                   # [model choice] programming a non-blank page
                self.flash[p:p + len(pg)] = pg
            x['addr'] += len(plain)
            dur, pend = len(pages) * self.page_s, True
        x['rem'] -= len(data)
        x['prev'], x['exp'], x['rep'] = seq, (seq + 1) & 0xFF, 0
        return bytes([0x76, seq]), dur, pend, None

    def _s37(self, req, k):
        x = self.xfer
        if x is None:
            raise Nrc(0x24)
        if len(req) != 1:
            raise Nrc(0x13)
        if x['rem']:
            raise Nrc(0x22)
        self.xfer = None
        if x['ram']:
            c, dur, pend = V.crc16(bytes(self.driver_ram[:x['len']])), 0, False
        else:
            c, dur, pend = self._crc_flash(x['start'], x['len']), 0.02 + x['len'] / 0x10000 * 0.83, True
        return b'\x77' + struct.pack('>H', c), dur, pend, None
