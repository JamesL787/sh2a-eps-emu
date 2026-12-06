"""
Small raw-UDS client used by the probe / campaign scripts (emulator only).
"""
import struct

import emu_common as C


class Raw:
    def __init__(self, h, cf_gap_s=0.0):
        self.h = h
        self.tr = C.EmuTransport(h) if hasattr(h, "transport") else h   # FlashHarness or boot_model.BootModel
        self.log = C.U.Log(None)
        self.tp = C.U.IsoTp(self.tr, self.log, cf_gap_s=cf_gap_s)

    def req(self, payload, timeout=1.0, p2star=6.0):
        """-> list of responses (bytes) up to the first non-78 one, or ending with None on timeout."""
        payload = bytes(payload)
        self.tp.send(payload)
        out, to = [], timeout
        while True:
            r = self.tp.recv(to)
            out.append(r)
            if r is None:
                return out
            if len(r) >= 3 and r[0] == 0x7F and r[2] == 0x78:
                to = p2star
                continue
            return out

    def final(self, payload, timeout=1.0):
        return self.req(payload, timeout)[-1]

    def enter_from_app(self):
        if self.tr.now() < 1.5:
            self.tr.sleep(1.5 - self.tr.now())
        r = self.final(b"\x10\x02", timeout=5.0)
        assert r and r[:2] == b"\x50\x02", r
        return r

    def unlock(self, key_fn=None):
        r = self.final(b"\x27\x01")
        seed = bytes(r[2:5])
        if seed == b"\0\0\0":
            return r
        k = (key_fn or C.V.use_image(C.stock()).key)(seed)
        return self.final(b"\x27\x02" + k)

    def download(self, addr, data, seq0=1, chunk=0x400):
        r = self.final(b"\x34\x00\x44" + struct.pack(">II", addr, len(data)))
        if not r or r[0] != 0x74:
            return ("34", r)
        seq = seq0
        for k in range(0, len(data), chunk):
            r = self.final(bytes([0x36, seq & 0xFF]) + data[k:k + chunk], timeout=2.0)
            if r != bytes([0x76, seq & 0xFF]):
                return ("36", seq, r)
            seq += 1
        return ("37", self.final(b"\x37", timeout=2.0))

    def driver(self, vbf_bytes):
        d = C.V.parse_vbf(vbf_bytes).blocks[0]
        r = self.download(d[0], d[1])
        assert r[0] == "37" and r[1][0] == 0x77, r
        return self.final(b"\x31\x01\x03\x01\x00\x00\x00\x00")

    def ff00(self, a, n):
        return self.final(b"\x31\x01\xFF\x00" + struct.pack(">II", a, n), timeout=3.0)

    def ff01(self, a, n):
        return self.final(b"\x31\x01\xFF\x01" + struct.pack(">II", a, n), timeout=3.0)


def hx(r):
    return "None" if r is None else r.hex(" ")
