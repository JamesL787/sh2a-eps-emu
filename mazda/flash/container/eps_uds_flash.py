#!/usr/bin/env python3
"""UDS flasher for the KSD5 EPS through the KJ01 boot. Library + dry run.

Nothing in this file opens a CAN interface. The caller hands in a Transport. The only hardware
transport is transport_panda.py, which refuses to start without EPS_FLASH_I_HAVE_A_BENCH_UNIT=1.

  eps_uds_flash.py --dry-run --vbf APP.vbf --source SOURCE.bin --target-dump UNIT.bin (--driver-vbf DRV.vbf | --dummy-driver)
  eps_uds_flash.py --dry-run-recover

--dry-run runs the real code path against boot_model.BootModel (a pure-Python model of the boot,
primed with SOURCE) and prints every CAN frame both ways plus every UDS request/response.

Sequence (EpsFlasher.flash):
  offline  parse + verify both VBFs, rebuild the target image, check CRC-32s / sum / validity words;
           the unit's own dump must equal the VBF source in every block that will be erased
  1  22 F188 (+F111) in the application: must be the source part number (or, with allow_resume,
     the boot's KJ01 id because a previous flash was interrupted)
  2  10 02  -> 50 02 00 19 01 F4 (answered by the boot after the application's reset)
  3  22 F188 / F170 / D100 in the boot: KJ01-3210X-A-00, 05 03 00, 02
  4  27 01 / 27 02 key
  5  34 driver, 36.., 37 (CRC checked), 31 01 03 01
  6  31 01 FF 01 over all 9 table entries: blocks outside the VBF must equal the source (= target)
     there; blocks inside it must equal the source too unless allow_resume. Nothing erased before this.
  7  31 01 FF 00 per erase entry, in the VBF's erase order (guard block 0x50000 first)
  8  per block: 34, 36 x n, 37 (CRC must equal the VBF block CRC, else abort with "Writ" set)
  9  31 01 FF 01 over all 9 entries again: must equal the target image
  10 31 01 03 04 -> must be 10 02 (valid)
  11 11 01, then read F188 from the application (warning only)
"""
import argparse
import hashlib
import os
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eps_vbf as V  # noqa: E402

TX_ID, RX_ID, FUNC_ID = 0x730, 0x738, 0x7DF
BOOT_F188 = b'KJ01-3210X-A-00' + bytes(9)
BOOT_F170 = bytes([0x05, 0x03, 0x00])
APP_F111 = b'KSD5-3210X-A-' + bytes(11)
APP_PARTS = (b'KSD5-3210X-C-00' + bytes(9), b'KSD5-3210X-Z-00' + bytes(9))
RECOVERY_FRAME = bytes([0x02, 0x10, 0x02, 0, 0, 0, 0, 0])


class Transport:
    """Interface the emulator and the hardware transports implement. Keep it exactly like this."""

    def send(self, arb_id: int, data: bytes) -> None:
        raise NotImplementedError

    def recv(self, timeout_s: float):
        """Next frame as (arb_id, data), or None after timeout_s."""
        raise NotImplementedError

    def now(self) -> float:
        raise NotImplementedError

    def sleep(self, s: float) -> None:
        raise NotImplementedError


class FlashError(Exception):
    """Abort. `erased` tells whether any erase had been issued (ECU then sits in boot with "Writ")."""
    erased = False


class Timeout(FlashError):
    pass


class NegativeResponse(FlashError):
    def __init__(self, sid, nrc, msg=''):
        super().__init__('NRC 0x%02X to SID 0x%02X %s' % (nrc, sid, msg))
        self.sid, self.nrc = sid, nrc


def hx(b):
    return ' '.join('%02X' % x for x in b)


class Log:
    def __init__(self, sink=None, frames=False):
        self.sink, self.frames, self.lines = sink, frames, []

    def __call__(self, t, msg):
        line = '%9.4f %s' % (t, msg)
        self.lines.append(line)
        if self.sink:
            self.sink(line)

    def frame(self, t, d, arb_id, data):
        if self.frames:
            self(t, '  %s %03X  %s' % (d, arb_id, hx(data)))


class IsoTp:
    """ISO 15765-2 normal addressing, 8-byte frames padded with `pad` (the boot requires DLC 8)."""

    def __init__(self, tr, log, tx_id=TX_ID, rx_id=RX_ID, pad=0x00, cf_gap_s=0.001, n_bs_s=1.0, n_cr_s=1.0):
        self.tr, self.log = tr, log
        self.tx_id, self.rx_id, self.pad = tx_id, rx_id, pad
        self.cf_gap_s, self.n_bs_s, self.n_cr_s = cf_gap_s, n_bs_s, n_cr_s

    def _tx(self, arb_id, data):
        f = bytes(data) + bytes([self.pad]) * (8 - len(data))
        self.log.frame(self.tr.now(), 'TX', arb_id, f)
        self.tr.send(arb_id, f)

    def _rx(self, deadline):
        while True:
            left = deadline - self.tr.now()
            if left <= 0:
                return None
            r = self.tr.recv(left)
            if r is None:
                return None
            arb_id, data = r
            if arb_id == self.rx_id:
                self.log.frame(self.tr.now(), 'RX', arb_id, data)
                return bytes(data)

    def send_func(self, payload):
        """Functional single frame on 0x7DF."""
        assert len(payload) <= 7
        self._tx(FUNC_ID, bytes([len(payload)]) + bytes(payload))

    def send(self, payload):
        n = len(payload)
        if n <= 7:
            self._tx(self.tx_id, bytes([n]) + bytes(payload))
            return
        if n > 0xFFF:
            raise FlashError('ISO-TP payload too long')
        self._tx(self.tx_id, bytes([0x10 | (n >> 8), n & 0xFF]) + bytes(payload[:6]))
        idx, sn = 6, 1
        while idx < n:
            bs, stmin = self._wait_fc()
            gap = max(self.cf_gap_s, stmin / 1000.0 if stmin <= 0x7F else (stmin - 0xF0) / 10000.0 if 0xF1 <= stmin <= 0xF9 else 0.127)
            sent = 0
            while idx < n and (bs == 0 or sent < bs):
                self.tr.sleep(gap)
                self._tx(self.tx_id, bytes([0x20 | sn]) + bytes(payload[idx:idx + 7]))
                idx += 7
                sn = (sn + 1) & 0xF
                sent += 1

    def _wait_fc(self):
        deadline = self.tr.now() + self.n_bs_s
        waits = 0
        while True:
            f = self._rx(deadline)
            if f is None:
                raise Timeout('no flow control from 0x%03X' % self.rx_id)
            if f[0] >> 4 != 3:
                raise FlashError('expected flow control, got %s' % hx(f))
            if f[0] == 0x30:
                return f[1], f[2]
            if f[0] == 0x31:
                waits += 1
                if waits > 10:
                    raise FlashError('too many FC WAIT')
                deadline = self.tr.now() + self.n_bs_s
                continue
            raise FlashError('flow control overflow/abort %s' % hx(f))

    def recv(self, timeout_s):
        deadline = self.tr.now() + timeout_s
        while True:
            f = self._rx(deadline)
            if f is None:
                return None
            pci = f[0] >> 4
            if pci == 0:
                n = f[0] & 0xF
                if 1 <= n <= 7:
                    return f[1:1 + n]
            elif pci == 1:
                n = ((f[0] & 0xF) << 8) | f[1]
                buf = bytearray(f[2:8])
                self._tx(self.tx_id, bytes([0x30, 0x00, 0x00]))
                sn = 1
                while len(buf) < n:
                    c = self._rx(self.tr.now() + self.n_cr_s)
                    if c is None:
                        raise Timeout('consecutive frame timeout')
                    if c[0] != (0x20 | sn):
                        raise FlashError('consecutive frame sequence %s' % hx(c[:1]))
                    buf += c[1:8]
                    sn = (sn + 1) & 0xF
                return bytes(buf[:n])
            # stray CF/FC from the ECU: ignore


class Uds:
    def __init__(self, tr, log, cf_gap_s=0.001, p2_s=0.5, p2star_s=3.0, max_pending_s=180.0, keepalive_s=2.0):
        # p2star_s: the boot's S3 is 5 s [tested]; a lost final response after 7F xx 78 must be noticed and the
        # request resent before S3 expires. Longest boot operation measured: 64 KB erase 1.19 s at Table 30.25 max.
        self.tr, self.log = tr, log
        self.tp = IsoTp(tr, log, cf_gap_s=cf_gap_s)
        self.p2_s, self.p2star_s, self.max_pending_s, self.keepalive_s = p2_s, p2star_s, max_pending_s, keepalive_s
        self.last = tr.now()
        self.keepalive_on = False      # set once the ECU is in a session with an S3 timer

    def request(self, req, p2_s=None, quiet=False, retries=0):
        """retries: resend the identical request after a timeout (lost CAN frame or lost response). Only for
        requests the KJ01 boot handles idempotently: 22, 3E, 31 FF01, and 36 (a repeated block sequence counter is
        re-acknowledged without writing, up to 3 times) [tested on the real boot code in the emulator]."""
        req = bytes(req)
        if self.keepalive_on and self.tr.now() - self.last >= self.keepalive_s:
            self._tester_present()
        while True:
            try:
                return self._request(req, p2_s or self.p2_s, quiet)
            except Timeout:
                if retries <= 0:
                    raise
                retries -= 1
                self.log(self.tr.now(), 'timeout, resending %s (%d retries left)' % (hx(req[:4]), retries))
                self.tr.sleep(0.3)     # let the boot's ISO-TP receiver drop a partial message (N_Cr)

    def _request(self, req, p2_s, quiet=False):
        t0 = self.tr.now()
        if not quiet:
            self.log(t0, 'REQ %s' % (hx(req) if len(req) <= 16 else hx(req[:16]) + ' ... (%d bytes)' % len(req)))
        self.tp.send(req)
        deadline = self.tr.now() + p2_s
        hard = self.tr.now() + self.max_pending_s
        while True:
            r = self.tp.recv(max(0.0, min(deadline, hard) - self.tr.now()))
            if r is None:
                raise Timeout('no response to %s' % hx(req[:4]))
            self.last = self.tr.now()
            if r[0] == 0x7F and len(r) >= 3 and r[1] == req[0]:
                if r[2] == 0x78:
                    if not quiet:
                        self.log(self.tr.now(), 'RSP 7F %02X 78 (pending)' % req[0])
                    deadline = self.tr.now() + self.p2star_s
                    continue
                self.log(self.tr.now(), 'RSP %s  NEGATIVE' % hx(r))
                raise NegativeResponse(r[1], r[2])
            if r[0] == (req[0] + 0x40) & 0xFF:
                if not quiet:
                    self.log(self.tr.now(), 'RSP %s' % (hx(r) if len(r) <= 16 else hx(r[:16]) + ' ...'))
                return r
            self.log(self.tr.now(), 'RSP %s  unexpected, ignored' % hx(r))

    def _tester_present(self):
        self._request(b'\x3E\x00', self.p2_s)

    def idle(self, seconds, period_s=1.5):
        """Wait while keeping the boot's S3 (5 s) alive."""
        end = self.tr.now() + seconds
        while self.tr.now() < end:
            self.tr.sleep(min(period_s, end - self.tr.now()))
            if self.keepalive_on:
                self._tester_present()


def expect(resp, prefix, what):
    if resp[:len(prefix)] != bytes(prefix):
        raise FlashError('%s: got %s, want %s..' % (what, hx(resp), hx(prefix)))


class Plan:
    """Everything the flash needs, verified offline before any frame is sent."""

    def __init__(self, vbf_bytes, driver_vbf_bytes, source_img):
        self.vbf = V.parse_vbf(vbf_bytes)
        self.drv = V.parse_vbf(driver_vbf_bytes)
        src = bytes(source_img)
        p = V.image_problems(src, 'source')
        if p:
            raise FlashError('; '.join(p))
        try:
            self.secrets = V.use_image(src)      # key and byte cipher from the source image's boot block
        except V.BuildError as e:
            raise FlashError(str(e))
        if self.vbf.sha('from') and self.vbf.sha('from') != hashlib.sha256(src).hexdigest():
            raise FlashError('source image is not the one this VBF was built from')
        if int(self.vbf.fields.get('ecu_address', '0'), 16) != TX_ID:
            raise FlashError('VBF ecu_address is not 0x730')
        # driver
        if len(self.drv.blocks) != 1 or self.drv.blocks[0][0] != V.DRIVER_ADDR:
            raise FlashError('driver VBF must hold one block at 0xFFF80000')
        dp = V.driver_problems(self.drv.blocks[0][1])
        if dp:
            raise FlashError('; '.join(dp))
        # application blocks
        blocks = self.vbf.blocks
        if not 1 <= len(blocks) <= V.MAX_DATA_DOWNLOADS:
            raise FlashError('%d data blocks; 1..%d allowed' % (len(blocks), V.MAX_DATA_DOWNLOADS))
        tgt = bytearray(src)
        for a, d, _ in blocks:
            if not V.is_table_entry(a, len(d)):
                raise FlashError('block 0x%X+0x%X is not exactly one memory-table entry' % (a, len(d)))
            if a < V.OBF_LO:
                raise FlashError('block 0x%X is below 0xC000' % a)
            tgt[a:a + len(d)] = V.to_flash_form(a, d)
        if len({a for a, _, _ in blocks}) != len(blocks):
            raise FlashError('duplicate blocks')
        erase = self.vbf.erase_list()
        data = [(a, a + len(d)) for a, d, _ in blocks]
        if sorted(erase) != sorted(data):
            raise FlashError('erase list does not match the data blocks')
        if erase[0] != V.GUARD or data[-1] != V.GUARD:
            raise FlashError('block 0x50000-0x5FFFF (validity word 0x5FFFE) must be erased first and written last')
        tgt = bytes(tgt)
        p = V.image_problems(tgt, 'target')
        if p:
            raise FlashError('; '.join(p))
        if src[:V.BOOT_END] != tgt[:V.BOOT_END]:
            raise FlashError('internal: boot block differs')
        if self.vbf.sha('to') and self.vbf.sha('to') != hashlib.sha256(tgt).hexdigest():
            raise FlashError('rebuilt target does not match the VBF target sha256')
        if V.part_number(tgt) != self.vbf.part:
            raise FlashError('VBF part number %s != target image %s' % (self.vbf.part, V.part_number(tgt)))
        self.src, self.tgt = src, tgt
        self.src_pn, self.tgt_pn = V.part_number(src), V.part_number(tgt)
        self.erase, self.data = erase, data
        self.src_crc = {e: V.crc16(V.to_file_form(e[0], src[e[0]:e[1]])) for e in V.MEM_TABLE}
        self.tgt_crc = {e: V.crc16(V.to_file_form(e[0], tgt[e[0]:e[1]])) for e in V.MEM_TABLE}


def dump_problems(plan, dump):
    """Offline check of the unit's own dump against the plan. Empty list = OK."""
    if dump is None:
        return ['no target dump: a full read of this unit is required']
    dump = bytes(dump)
    if len(dump) != V.SIZE:
        return ['target dump is 0x%X bytes, want 0x%X' % (len(dump), V.SIZE)]
    out = ['target dump: %s' % x for x in V.image_problems(dump, 'dump')]
    for a, b in plan.erase:
        if dump[a:b] != plan.src[a:b]:
            n = sum(1 for i in range(a, b) if dump[i] != plan.src[i])
            out.append('target dump differs from the VBF source in 0x%05X-0x%05X (%d bytes): rebuild the '
                       'VBF from the dump (eps_vbf.py app DUMP TARGET)' % (a, b - 1, n))
    return out


class EpsFlasher:
    def __init__(self, transport, log_sink=print, frames=False, cf_gap_s=0.001):
        self.tr = transport
        self.log = Log(log_sink, frames)
        self.uds = Uds(transport, self.log, cf_gap_s=cf_gap_s)
        self.erased = False

    def say(self, msg):
        self.log(self.tr.now(), '== ' + msg)

    def _fail(self, msg):
        e = FlashError(msg)
        e.erased = self.erased
        self.say('ABORT: %s%s' % (msg, ' (erase done: ECU stays in boot, "Writ" set; re-run with allow_resume)'
                                   if self.erased else ' (nothing erased)'))
        raise e

    def read_did(self, did, n=None):
        r = self.uds.request(bytes([0x22, did >> 8, did & 0xFF]))
        expect(r, [0x62, did >> 8, did & 0xFF], 'DID %04X' % did)
        return r[3:]

    def identify(self):
        """Returns ('app', part) or ('boot', None)."""
        f188 = self.read_did(0xF188)
        if f188 == BOOT_F188:
            return 'boot', None
        if f188 in APP_PARTS:
            f111 = self.read_did(0xF111)
            if f111 != APP_F111:
                self._fail('application F111 %r, want %r' % (f111, APP_F111))
            return 'app', f188.rstrip(b'\0').decode()
        self._fail('unknown F188 %r' % f188)

    def enter_programming(self):
        r = self.uds.request(b'\x10\x02', p2_s=5.0)   # app resets; the boot answers 50 02 after start-up
        expect(r, [0x50, 0x02, 0x00, 0x19, 0x01, 0xF4], '10 02')
        self.uds.keepalive_on = True

    def check_boot(self):
        if self.read_did(0xF188) != BOOT_F188:
            self._fail('not in the KJ01 boot after 10 02')
        if self.read_did(0xF170) != BOOT_F170:
            self._fail('boot version F170 is not 05 03 00')
        if self.read_did(0xD100) != b'\x02':
            self._fail('boot not in the programming session')

    def unlock(self):
        r = self.uds.request(b'\x27\x01')
        expect(r, [0x67, 0x01], '27 01')
        seed = r[2:5]
        if len(seed) != 3:
            self._fail('seed length')
        if seed == b'\0\0\0':
            return
        key = V.secrets().key(seed)
        r = self.uds.request(b'\x27\x02' + key)
        expect(r, [0x67, 0x02], '27 02')

    def download(self, addr, data, crc_expect, what):
        r = self.uds.request(b'\x34\x00\x44' + struct.pack('>II', addr, len(data)))
        expect(r, [0x74], '34 ' + what)
        lfi = r[1] >> 4
        if not 1 <= lfi <= 4 or len(r) < 2 + lfi:
            self._fail('bad 74 response')
        maxlen = int.from_bytes(r[2:2 + lfi], 'big')
        chunk = min(0x400, maxlen - 2)
        chunk -= chunk % 0x100      # every 36 payload must start on a page boundary
        if chunk <= 0:
            self._fail('maxNumberOfBlockLength %d too small' % maxlen)
        seq = 1
        for off in range(0, len(data), chunk):
            # Any negative response to 36 ends the boot's transfer (later 36 -> NRC 0x24), so only timeouts are retried.
            r = self.uds.request(bytes([0x36, seq]) + data[off:off + chunk], retries=2)
            expect(r, [0x76, seq], '36 %s seq %d' % (what, seq))
            seq = (seq + 1) & 0xFF
        try:
            r = self.uds.request(b'\x37')
        except Timeout:
            # Either the 37 was lost (transfer still open: a resend is answered) or only its response was lost
            # (transfer closed: a resend gets 7F 37 24). In the second case verify the block by FF01.
            self.say('%s: 37 timed out, resending' % what)
            try:
                r = self.uds.request(b'\x37')
            except NegativeResponse as e:
                if e.nrc != 0x24 or addr == V.DRIVER_ADDR:
                    raise
                crc = self.range_crc(addr, addr + len(data))
                self.say('%s: transfer already closed; FF01 CRC-16 %04X, expected %04X' % (what, crc, crc_expect))
                if crc != crc_expect:
                    self._fail('%s: transfer CRC mismatch' % what)
                return
        expect(r, [0x77], '37 ' + what)
        crc = struct.unpack('>H', r[1:3])[0]
        self.say('%s: ECU CRC-16 %04X, expected %04X' % (what, crc, crc_expect))
        if crc != crc_expect:
            self._fail('%s: transfer CRC mismatch' % what)

    def range_crc(self, a, b):
        r = self.uds.request(b'\x31\x01\xFF\x01' + struct.pack('>II', a, b - a), retries=1)
        expect(r, [0x71, 0x01, 0xFF, 0x01, 0x10], 'FF01')
        return struct.unpack('>H', r[5:7])[0]

    def flash(self, vbf_bytes, driver_vbf_bytes, source_img, target_dump, allow_resume=False, confirm=None):
        """Flash. `target_dump` is a full 384 KB read of this very unit (CCP), mandatory: every block
        that will be erased must be identical in the dump and in the VBF's source image, because those
        blocks are rewritten whole from an image that may come from another car. `confirm(plan)` is
        called after the pre-flight checks and before the first erase; it must return True or the flash
        stops there (nothing erased)."""
        p = Plan(vbf_bytes, driver_vbf_bytes, source_img)
        for msg in dump_problems(p, target_dump):
            self._fail(msg)
        self.say('target dump sha256 %s matches the source in every block to be erased'
                 % hashlib.sha256(bytes(target_dump)).hexdigest()[:16])
        self.say('plan: %s -> %s, blocks %s, erase order %s' % (
            p.src_pn, p.tgt_pn, ', '.join('0x%05X' % a for a, _ in p.data), ', '.join('0x%05X' % a for a, _ in p.erase)))
        where, part = self.identify()
        if where == 'app':
            self.say('application reports %s' % part)
            if part != p.src_pn:
                self._fail('ECU reports %s, this VBF expects %s' % (part, p.src_pn))
        else:
            self.say('ECU is already in the boot (KJ01): earlier flash interrupted?')
            if not allow_resume:
                self._fail('ECU in boot; use allow_resume after checking why')
        self.enter_programming()
        self.check_boot()
        self.unlock()
        drv_addr, drv, drv_crc = p.drv.blocks[0]
        self.download(drv_addr, drv, drv_crc, 'driver')
        r = self.uds.request(b'\x31\x01\x03\x01\x00\x00\x00\x00')
        expect(r, [0x71, 0x01, 0x03, 0x01, 0x10], '0301 driver init')
        # pre-flight over the whole erasable flash, before any erase
        written = set(p.data)
        for e in V.MEM_TABLE:
            c = self.range_crc(*e)
            if e not in written:
                if c != p.src_crc[e]:
                    self._fail('0x%05X-0x%05X holds unexpected content (CRC %04X, want %04X); refusing' % (e[0], e[1] - 1, c, p.src_crc[e]))
            elif c != p.src_crc[e]:
                state = 'target' if c == p.tgt_crc[e] else 'unknown'
                if not allow_resume:
                    self._fail('0x%05X-0x%05X is not the source image (%s content)' % (e[0], e[1] - 1, state))
                self.say('resume: 0x%05X-0x%05X holds %s content, will be rewritten' % (e[0], e[1] - 1, state))
        self.say('pre-flight passed: ECU flash matches the expected source')
        if confirm is not None and not confirm(p):
            self._fail('not confirmed')
        for a, b in p.erase:
            self.erased = True
            r = self.uds.request(b'\x31\x01\xFF\x00' + struct.pack('>II', a, b - a))
            expect(r, [0x71, 0x01, 0xFF, 0x00, 0x10], 'FF00 erase')
        for (a, d, c) in p.vbf.blocks:
            self.download(a, d, c, 'block 0x%05X' % a)
        for e in V.MEM_TABLE:
            c = self.range_crc(*e)
            if c != p.tgt_crc[e]:
                self._fail('post-verify 0x%05X-0x%05X CRC %04X, want %04X' % (e[0], e[1] - 1, c, p.tgt_crc[e]))
        r = self.uds.request(b'\x31\x01\x03\x04')
        expect(r, [0x71, 0x01, 0x03, 0x04, 0x10], '0304')
        if r[5:6] != b'\x02':
            self._fail('0304 reports the application invalid (%s); not resetting' % hx(r[5:6]))
        r = self.uds.request(b'\x11\x01')
        expect(r, [0x51, 0x01], '11 01')
        self.uds.keepalive_on = False
        self.say('flashed; ECU reset')
        return p

    def check_after(self, part, wait_s=30.0):
        """Poll F188 until the application answers. Warning only: the flash itself is complete."""
        end = self.tr.now() + wait_s
        self.tr.sleep(1.0)            # let the reset happen; the boot may still answer just after 51 01
        while self.tr.now() < end:
            try:
                got = self.read_did(0xF188)
                if got.rstrip(b'\0').decode('latin1') == part:
                    self.say('application reports %s' % part)
                    return True
                self.say('F188 %r' % got)
            except FlashError:
                pass
            self.tr.sleep(1.0)
        self.say('WARNING: application did not report %s within %.0f s' % (part, wait_s))
        return False


def recover(tr, timeout_s=60.0, period_s=0.002, log_sink=print):
    """Spam `02 10 02` on 0x730 while the ECU is power-cycled. Returns True once
    `50 02` arrives; the ECU is then in the boot's programming session (S3 running: continue with
    EpsFlasher.flash(..., allow_resume=True) within 5 s, or call Uds.idle)."""
    log = Log(log_sink)
    log(tr.now(), '== recovery: sending 02 10 02 every %.1f ms for up to %.0f s; power-cycle the EPS now' % (period_s * 1e3, timeout_s))
    end = tr.now() + timeout_s
    n = 0
    while tr.now() < end:
        tr.send(TX_ID, RECOVERY_FRAME)
        n += 1
        slot = tr.now() + period_s
        while True:
            left = slot - tr.now()
            if left <= 0:
                break
            r = tr.recv(left)
            if r is None:
                break
            if r[0] == RX_ID and r[1][:3] == bytes([0x06, 0x50, 0x02]):
                log(tr.now(), '== recovery: %s after %d frames' % (hx(r[1]), n))
                return True
    log(tr.now(), '== recovery: no answer')
    return False


def _dummy_driver():
    """Header-only placeholder for dry runs against the model. Never flash this."""
    blob = bytearray(b'\x01\x00\x50\x22') + struct.pack('>IIII', 0xFFF80014, 0xFFF80016, 0xFFF80018, 0xFFF8001A)
    blob += b'\x00\x0B\x00\x09' * 2 + b'\x00\x0B\x00\x09'   # rts/nop placeholders
    return bytes(blob)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dry-run', action='store_true', help='flash against boot_model and print every frame')
    ap.add_argument('--dry-run-recover', action='store_true', help='recovery spam against the model with a broken app')
    ap.add_argument('--vbf'); ap.add_argument('--driver-vbf'); ap.add_argument('--source')
    ap.add_argument('--target-dump', help='full read of the actual unit (required); the model is primed with it')
    ap.add_argument('--dummy-driver', action='store_true', help='placeholder driver (dry run only)')
    ap.add_argument('--resume', action='store_true')
    ap.add_argument('--no-frames', action='store_true', help='UDS level only')
    a = ap.parse_args(argv)
    import boot_model
    if a.dry_run_recover:
        sys.path.insert(0, os.path.dirname(HERE))
        import inputs
        img = inputs.read('SH2A_IMAGE', inputs.IMAGE_WHAT)
        m = boot_model.BootModel(img, app_alive=False, powered=False)
        m.schedule_power_on(0.5)
        ok = recover(m, timeout_s=3.0)
        print('in boot:', ok, 'state', m.state)
        return 0 if ok else 1
    if not a.dry_run:
        ap.error('only --dry-run / --dry-run-recover exist here; real hardware goes through transport_panda.py')
    if not a.target_dump:
        ap.error('--target-dump is required')
    src = open(a.source, 'rb').read()
    dump = open(a.target_dump, 'rb').read()
    vbf = open(a.vbf, 'rb').read()
    drv = V.build_driver_vbf(_dummy_driver()) if a.dummy_driver else open(a.driver_vbf, 'rb').read()
    m = boot_model.BootModel(dump)
    m.advance(0.5)                 # ECU powered and in the application
    f = EpsFlasher(m, frames=not a.no_frames)
    p = f.flash(vbf, drv, src, dump, allow_resume=a.resume)
    m.sleep(3.0)
    f.check_after(p.tgt_pn)
    ok = bytes(m.flash) == p.tgt
    print('== model flash equals target image: %s; frames sent %d, simulated time %.1f s' % (ok, m.frames_in, m.now()))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
