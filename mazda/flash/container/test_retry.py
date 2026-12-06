"""
Tests for the flasher's timeout retries (lost frames and responses), against boot_model.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eps_vbf as V  # noqa: E402
import eps_uds_flash as F  # noqa: E402
import boot_model as B  # noqa: E402
from test_flash import stock_path, stock, patched, drv_vbf, patch_vbf  # noqa: E402,F401


class Lossy(F.Transport):
    """Drops the n-th sent frame matching `tx` or the n-th received frame matching `rx`."""

    def __init__(self, inner, tx=None, rx=None, n=0):
        self.i, self.tx, self.rx, self.n = inner, tx, rx, n
        self.seen_tx = self.seen_rx = 0
        self.dropped = 0

    def send(self, arb_id, data):
        if self.tx and self.tx(data):
            self.seen_tx += 1
            if self.seen_tx - 1 == self.n:
                self.dropped += 1
                return
        self.i.send(arb_id, data)

    def recv(self, t):
        while True:
            r = self.i.recv(t)
            if r and self.rx and self.rx(r[1]):
                self.seen_rx += 1
                if self.seen_rx - 1 == self.n:
                    self.dropped += 1
                    continue
            return r

    def now(self):
        return self.i.now()

    def sleep(self, s):
        self.i.sleep(s)


def _run(stock, patch_vbf, drv_vbf, tr, m):
    m.advance(0.5)
    F.EpsFlasher(tr, log_sink=None).flash(patch_vbf, drv_vbf, stock, stock)


def test_lost_consecutive_frame_is_retried(stock, patched, patch_vbf, drv_vbf):
    m = B.BootModel(stock)
    tr = Lossy(m, tx=lambda d: d[0] >> 4 == 2, n=5000)          # a CF deep inside a 36
    _run(stock, patch_vbf, drv_vbf, tr, m)
    assert tr.dropped == 1 and bytes(m.flash) == patched


def test_lost_36_response_is_retried(stock, patched, patch_vbf, drv_vbf):
    m = B.BootModel(stock)
    tr = Lossy(m, rx=lambda d: d[0] == 0x02 and d[1] == 0x76, n=70)
    _run(stock, patch_vbf, drv_vbf, tr, m)
    assert tr.dropped == 1 and bytes(m.flash) == patched


def test_lost_37_response_verified_by_ff01(stock, patched, patch_vbf, drv_vbf):
    m = B.BootModel(stock)
    tr = Lossy(m, rx=lambda d: d[0] == 0x03 and d[1] == 0x77, n=1)   # first data block's 77
    _run(stock, patch_vbf, drv_vbf, tr, m)
    assert tr.dropped == 1 and bytes(m.flash) == patched


def test_lost_37_request_is_resent(stock, patched, patch_vbf, drv_vbf):
    m = B.BootModel(stock)
    tr = Lossy(m, tx=lambda d: d[:2] == b'\x01\x37', n=2)
    _run(stock, patch_vbf, drv_vbf, tr, m)
    assert tr.dropped == 1 and bytes(m.flash) == patched
