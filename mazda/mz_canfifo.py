"""Mazda-only extension of sh2a_emu's PYTHON CAN model (periph.CANChannel): FIFO mailbox mode (CTLR.MBM=1),
per SH72A0 HW manual R01UH0164EJ0100 §20 (Table 20.10, §20.3.4, §20.3.9-12, §20.7):
  * mailboxes 0-55 stay normal; 56-59 = transmit FIFO (window CiMB56, CiTFCR H'54A, CiTFPCR H'54B);
    60-63 = receive FIFO (window CiMB60, CiRFCR H'548, CiRFPCR H'549), 4 stages each;
  * RX FIFO acceptance: frame matches (FIDCR0 under MKR8) OR (FIDCR1 under MKR9); IDE compared in mixed mode, RTR compared;
  * RX FIFO interrupt vector 330+6i if CiMIER1 b28 (b29=1 -> only at 3 unread, here: every frame when b29=0, at 3 when 1);
  * TX FIFO: writing H'FF to CiTFPCR with TFE=1 queues MB56; completes one CAN_FRAME_TIME later (logged, on_tx hook);
    TX FIFO interrupt vector 331+6i if CiMIER1 b24.
Placeholders as in the base model (no arbitration/errors). Import BEFORE constructing boot.Boot; sets periph.C_PERIPH=False."""
import sys, collections
import os
EMU = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sh2a_emu")
if EMU not in sys.path: sys.path.insert(0, EMU)
import periph
periph.C_PERIPH = False
C = periph.CANChannel
_orig_init, _orig_receive, _orig_read, _orig_write, _orig_advance, _orig_reset = C.__init__, C.receive, C.read, C.write, C.advance, C._reset_regs
_orig_next = getattr(C, "next_event", None)

def __init__(self, m, i):
    self.rxf = collections.deque(); self.txf = collections.deque(); self.txf_busy = None
    self.rxf_lost = 0; self.rxf_frames = []
    _orig_init(self, m, i)
def _reset_regs(self):
    self.rxf = collections.deque(); self.txf = collections.deque(); self.txf_busy = None
    _orig_reset(self)
def _rfcr(self):
    rfe = self.regs.get(0x548, 0x80) & 1; n = len(self.rxf) if rfe else 0
    return (0x80 if n == 0 else 0) | (0x40 if n == 3 else 0) | (0x20 if n == 4 else 0) | (self.regs.get(0x548, 0) & 0x10) | (n << 1) | rfe
def _tfcr(self):
    tfe = self.regs.get(0x54A, 0x80) & 1; n = (len(self.txf) + (1 if self.txf_busy else 0)) if tfe else 0
    return (0x80 if n == 0 else 0) | (0x40 if n == 4 else 0) | (n << 1) | tfe
def receive(self, t, ident, ext, rtr, data, tag=None):
    if not (self.ctlr & 1): return _orig_receive(self, t, ident, ext, rtr, data, tag)
    key = (ident, ext); self.rx_log[key] += 1
    if self.mode != "operation" or self.slp: self.rx_dropped[key] += 1; return None
    idfm = (self.ctlr >> 1) & 3
    if (idfm == 0 and ext) or (idfm == 1 and not ext): self.rx_unmatched[key] += 1; return None
    fid = (ident & 0x1FFFFFFF) if ext else ((ident & 0x7FF) << 18)
    base_mask = 0x1FFFFFFF if ext else 0x1FFC0000
    for j in range(56):                                   # normal mailboxes first (lowest number wins)
        ctl = self.mctl[j]
        if j < 32:
            if not (ctl & 0x40): continue
        elif (ctl & 0xC0) != 0x40: continue
        if j in self.oneshot_done: continue
        mb = int.from_bytes(bytes(self.mem.get(16 * j + k, 0) for k in range(4)), "big")   # EID half may be never-written (std-ID 16-bit write): only SID bits compared for std frames
        if idfm == 2 and ((mb >> 31) & 1) != int(ext): continue
        if ((mb >> 30) & 1) != int(rtr): continue
        cm = base_mask
        if not self._bit32(0x438, 0x428, j): cm &= self._m32(self._mkr_off(j))
        if (fid ^ mb) & cm: continue
        return self._store(j, t, ident, ext, rtr, data, fid, mb)
    if self.regs.get(0x548, 0) & 1:                       # receive FIFO enabled
        hit = False
        for fo, mo in ((0x420, 0x418), (0x424, 0x41C)):   # FIDCR0/MKR8, FIDCR1/MKR9
            fd = self._m32(fo); mk = self._m32(mo)
            if idfm == 2 and ((fd >> 31) & 1) != int(ext): continue
            if ((fd >> 30) & 1) != int(rtr): continue
            if (fid ^ fd) & base_mask & mk: continue
            hit = True; break
        if hit:
            if len(self.rxf) >= 4:
                self.regs[0x548] = self.regs.get(0x548, 0) | 0x10; self.rx_lost[key] += 1
                if self.ctlr & 0x08: return 60
                self.rxf.popleft()
            rec = bytearray(16)
            newid = (int(ext) << 31) | (int(rtr) << 30) | fid
            rec[0:4] = newid.to_bytes(4, "big"); rec[5] = min(len(data), 8)
            rec[6:6 + min(len(data), 8)] = bytes(data[:8]); ts = self.tsr(t); rec[14] = ts >> 8; rec[15] = ts & 0xFF
            self.rxf.append(bytes(rec)); self.rx_stored[key] += 1
            mier1 = self._m32(0x42C) if all((0x42C + k) in self.mem for k in range(4)) else 0
            if (mier1 >> 28) & 1 and (not (mier1 >> 29) & 1 or len(self.rxf) == 3):
                self.m.intc.request(330 + 6 * self.i)
            return 60
    self.rx_unmatched[key] += 1
    return None
def read(self, a, n):
    o = a - self.base
    if self.ctlr & 1:
        if 0x3C0 <= o < 0x3D0:
            rec = self.rxf[0] if self.rxf else bytes(16)
            return int.from_bytes(rec[o - 0x3C0:o - 0x3C0 + n], "big")
        if o == 0x548 and n == 1: return _rfcr(self)
        if o == 0x54A and n == 1: return _tfcr(self)
        if o == 0x548 and n == 2: return (_rfcr(self) << 8) | (self.regs.get(0x549, 0))
        if o == 0x54A and n == 2: return (_tfcr(self) << 8) | (self.regs.get(0x54B, 0))
    return _orig_read(self, a, n)
def write(self, a, n, v):
    o = a - self.base
    if o in (0x548, 0x549, 0x54A, 0x54B) or (o == 0x548 and n >= 2):
        for k in range(n):
            oo = o + k; b = (v >> (8 * (n - 1 - k))) & 0xFF
            if oo == 0x548:
                old = self.regs.get(0x548, 0)
                nv = (b & 1) | (old & 0x10 & b)
                if not (b & 1): self.rxf.clear()
                self.regs[0x548] = nv
            elif oo == 0x549:
                if b == 0xFF and self.rxf: self.rxf.popleft()
            elif oo == 0x54A:
                if not (b & 1): self.txf.clear()
                self.regs[0x54A] = b & 1
            elif oo == 0x54B:
                if b == 0xFF and (self.regs.get(0x54A, 0) & 1) and len(self.txf) < 4 and self.mode == "operation":
                    mb = bytes(self.mem.get(0x380 + q, 0) for q in range(16))
                    self.txf.append(mb)
                    if self.txf_busy is None: self._txf_start()
        return
    return _orig_write(self, a, n, v)
def _txf_start(self):
    if not self.txf: self.txf_busy = None; return
    mb = self.txf.popleft(); now = self.m.now()
    self.tx_log.append((now, 56, mb.hex()))
    if self.on_tx: self.on_tx(now, 56, mb)
    self.txf_busy = now + int(periph.CAN_FRAME_TIME * periph.F_SYS)
def advance(self, now):
    while self.txf_busy is not None and now >= self.txf_busy:
        self.txf_busy = None
        mier1 = self._m32(0x42C) if all((0x42C + k) in self.mem for k in range(4)) else 0
        if (mier1 >> 24) & 1: self.m.intc.request(331 + 6 * self.i)
        self._txf_start()
    return _orig_advance(self, now)
def next_event(self):
    t = _orig_next(self) if _orig_next else None
    if self.txf_busy is not None: t = self.txf_busy if t is None else min(t, self.txf_busy)
    return t
C.__init__ = __init__; C._reset_regs = _reset_regs; C.receive = receive; C.read = read; C.write = write
C._txf_start = _txf_start; C.advance = advance; C.next_event = next_event
