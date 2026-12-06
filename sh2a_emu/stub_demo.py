"""Hand-driven UDS reprogramming session against the real KJ01 boot block, with the EMU stub driver.

Runs the experiments behind FLASH_EMU.md §"Boot behaviour measured with the harness". Every number printed comes from
running the boot code in the emulator (the flash itself is done by the stub, i.e. by the harness).

    python3 sh2a_emu/mazda_flash_harness.py stub-demo [--out DIR]
"""
import os, sys, struct, collections, hashlib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mazda_flash_harness as M
import stub_driver
sys.path.insert(0, M.FLASH_TOOLS)
from image_secrets import crc16

DF = 0x80100000


def ok(r, prefix):
    if not isinstance(r, (bytes, bytearray)) or not r.startswith(prefix):
        raise M.HarnessStop(f"expected {prefix.hex()} got {r.hex() if isinstance(r, (bytes, bytearray)) else r}")
    return r


class Session:
    def __init__(self, h, sk):
        self.h, self.sk = h, sk
        self.tp = h.transport(); self.uds = M.IsoTp(self.tp)

    def req(self, payload, tag=None, timeout=1.0):
        r = self.uds.request(bytes(payload), timeout=timeout)
        if tag is not None: M._show(tag, payload[:12], r if not isinstance(r, bytes) or len(r) < 16 else r[:16] + b"..")
        return r

    def prog_session_via_app(self):
        r = self.req(b"\x10\x02", "10 02 (to the application)", timeout=2.0)
        return ok(r, b"\x50\x02")

    def unlock(self): M.unlock(self.uds, self.sk)

    def download(self, addr, data, tag="", seq0=1):
        r = self.req(b"\x34\x00\x44" + struct.pack(">II", addr, len(data)), f"34 {addr:#x}+{len(data):#x} {tag}")
        if not r or r[0] != 0x74: return r
        seq = seq0
        for k in range(0, len(data), 0x400):
            r = self.req(bytes([0x36, seq & 0xFF]) + data[k:k + 0x400], timeout=2.0)
            if r != bytes([0x76, seq & 0xFF]):
                M._show(f"36 {seq:02x}", bytes([0x36, seq]), r); return r
            seq += 1
        r = self.req(b"\x37", "37")
        return r

    def df(self, off, n):
        """Data flash bytes as stored by the FCU model (None = erased/unknown)."""
        f = self.h.b.m.fcu
        return bytes(f.eep[off + k] if f.written[off + k] else 0x100 - 1 for k in range(n)), all(f.written[off:off + n])

    def writ(self):
        d, w = self.df(0x6008, 4)
        return d == b"Writ" and w


def df_ops(h, i0):
    """Data-flash commands issued since cmd_log index i0: list of (t, op, addr)."""
    f = h.b.m.fcu; out = []
    L = f.cmd_log; T = f.cmd_t
    i = i0
    while i < len(L):
        st, pc, a, n, v = L[i]
        if not (M.periph.EEP_BASE <= a < M.periph.EEP_END): i += 1; continue
        c = v & 0xFF
        if n == 1 and c == 0x20 and i + 1 < len(L) and L[i + 1][4] & 0xFF == 0xD0:
            out.append((T[i + 1], "erase", L[i + 1][2] - DF)); i += 2; continue
        if n == 1 and c == 0xE8 and i + 1 < len(L):
            nw = L[i + 1][4] & 0xFF
            words = [L[i + 2 + k][4] & 0xFFFF for k in range(nw)] if i + 2 + nw < len(L) else []
            data = b"".join(w.to_bytes(2, "big") for w in words)
            out.append((T[i + 2 + nw] if i + 2 + nw < len(T) else None, f"program {data.hex()} ({data!r})", L[i + 2][2] - DF))
            i += 3 + nw; continue
        if n == 1 and c == 0x71: out.append((T[i], "blank-check", a - DF))
        i += 1
    return out


def show_df(h, i0, title):
    print(f"  data-flash operations during {title}:")
    for t, op, a in df_ops(h, i0):
        print(f"    t={(h._t_base + t / M.F) if t is not None else float('nan'):.6f}  {op:40s} @ data flash {a:#06x}")


def main(a):
    blob = stub_driver.build(); stub_driver.check(blob)
    out = a.out or os.path.join(os.getcwd(), "stub_demo_out")
    os.makedirs(out, exist_ok=True)
    h = M.FlashHarness(a.img, a.sram, a.eeprom, stub_driver=True, verbose=a.verbose)
    sk = M.image_secrets(h)
    img0 = h.code_flash()
    s = Session(h, sk)
    h.run_for(1.5)

    print("== Q6: 10 02 through the running application")
    t0 = h.now(); s.prog_session_via_app(); t1 = h.now()
    print(f"  50 02 arrived {(t1 - t0) * 1e3:.1f} ms after the request (external watchdog timeout {h.ext_wdt_timeout * 1e3:.0f} ms "
          "[inferred]); harness events: " + str([e for e in h.events if e[1] in ('EXT_WDT_RESET', 'WDT_RESET', 'reset')]))
    s.unlock()
    print(f"  Writ at 0x6008 after entry: {s.writ()}; 0x6000 = {s.df(0x6000, 8)}")

    print("== driver download + 31 01 03 01")
    cnt = lambda: h.b.cpu.read(0xFFF80CAC, 1)
    r = s.download(0xFFF80000, blob, "(EMU stub driver)")
    print(f"  37 CRC {r.hex() if r else r}; crc16(blob) = {crc16(blob):04x}; segment counter 0xFFF80CAC = {cnt()}")
    ok(s.req(b"\x31\x01\x03\x01\x00\x00\x00\x00", "31 01 0301"), b"\x71\x01\x03\x01")
    print(f"  stub calls: {h.stub_calls}")

    print("== Q1/Q8: 31 01 FF00 (erase 0x8000+0x2000), twice")
    for k in range(2):
        i0 = len(h.b.m.fcu.cmd_log); t0 = h.now()
        r = s.req(b"\x31\x01\xFF\x00" + struct.pack(">II", 0x8000, 0x2000), f"31 01 FF00 #{k + 1}", timeout=3.0)
        show_df(h, i0, f"FF00 #{k + 1}")
        print(f"  Writ now {s.writ()}; stub calls {h.stub_calls[-1:]}; response after {(h.now() - t0) * 1e3:.1f} ms")
    ops = df_ops(h, 0)

    print("== Q2: one data segment (0x8000+0x2000 in one 34) then 31 01 03 04")
    r = s.download(0x8000, img0[0x8000:0xA000], "(original bytes)")
    print(f"  37 -> {r.hex() if r else r}; crc16(sent) = {crc16(img0[0x8000:0xA000]):04x}; segment counter = {cnt()}")
    i0 = len(h.b.m.fcu.cmd_log)
    r = s.req(b"\x31\x01\x03\x04", "31 01 0304")
    show_df(h, i0, "0304")
    print(f"  Writ after 0304: {s.writ()}")
    q2_one = (r, s.writ())

    print("== Q2b: second data segment in the same session, then 0304 again")
    if r and r[:4] == b"\x71\x01\x03\x04" and s.writ():
        ok(s.req(b"\x31\x01\xFF\x00" + struct.pack(">II", 0xA000, 0x2000), "31 01 FF00 0xA000"), b"\x71\x01\xFF\x00")
        r = s.download(0xA000, img0[0xA000:0xC000], "(original bytes)")
        print(f"  37 -> {r.hex() if r else r}; segment counter = {cnt()}")
        i0 = len(h.b.m.fcu.cmd_log)
        r = s.req(b"\x31\x01\x03\x04", "31 01 0304")
        show_df(h, i0, "0304")
        print(f"  Writ after 0304: {s.writ()}")

    print("== Q4: FF01 CRC over 0x8000+0x4000 vs file-form bytes")
    r = s.req(b"\x31\x01\xFF\x01" + struct.pack(">II", 0x8000, 0x4000), "31 01 FF01")
    print(f"  crc16(image 0x8000-0xBFFF) = {crc16(img0[0x8000:0xC000]):04x}")

    print("== Q3: count downloads in one session (fresh 10 02 resets the count)")
    h.power_cycle(why="Q3: fresh session")
    r, dt = M.enter_via_window(h, s.tp)
    print(f"  window entry: {r}; Writ={s.writ()}")
    s.unlock()
    print(f"  segment counter after 10 02 = {cnt()}")
    r = s.download(0xFFF80000, blob, "(driver, #1)")
    ok(s.req(b"\x31\x01\x03\x01\x00\x00\x00\x00", "31 01 0301"), b"\x71\x01\x03\x01")
    ok(s.req(b"\x31\x01\xFF\x00" + struct.pack(">II", 0x8000, 0x2000), "31 01 FF00 0x8000", timeout=3.0), b"\x71\x01\xFF\x00")
    n = 1; page = 0x8000; q3 = None
    while page < 0xA000:
        r = s.download(page, img0[page:page + 0x100], f"(#{n + 1})")
        if not r or r[0] != 0x77:
            q3 = (n + 1, r); print(f"  download #{n + 1} refused: {r.hex() if isinstance(r, bytes) else r}"); break
        n += 1; page += 0x100
    print(f"  segment counter = {cnt()}")
    # finish the block in a further session: 10 02 resets the count but also wipes the driver
    if page < 0xA000:
        ok(s.req(b"\x10\x02", "10 02 (in boot)"), b"\x50\x02"); s.unlock()
        s.download(0xFFF80000, blob, "(driver)")
        ok(s.req(b"\x31\x01\x03\x01\x00\x00\x00\x00", "31 01 0301"), b"\x71\x01\x03\x01")
        r = s.download(page, img0[page:0xA000], "(rest of the block)")
        print(f"  37 -> {r.hex() if r else r}")
    r = s.req(b"\x31\x01\x03\x04", "31 01 0304")
    print(f"  Writ={s.writ()}  code flash == original: {h.code_flash() == img0}")

    print("== Q4b: FF01 right after 10 02 (driver wiped)")
    ok(s.req(b"\x10\x02", "10 02"), b"\x50\x02"); s.unlock()
    r = s.req(b"\x31\x01\xFF\x01" + struct.pack(">II", 0x8000, 0x100), "31 01 FF01 (no driver)")

    print("== 11 01 -> application from the (re)programmed flash")
    r = s.req(b"\x11\x01", "11 01")
    n0 = len(h.tx_log); h.run_for(1.0)
    print(f"  TX ids after reset: {sorted(collections.Counter(i for t, i, d in h.tx_log[n0:]).items())}")
    h.dump_code_flash(os.path.join(out, "code_flash.bin")); h.dump_data_flash(os.path.join(out, "data_flash.bin"))
    print(f"  dumps in {out}; code flash sha256 {h.rom.sha256()[:16]} (original {hashlib.sha256(img0).hexdigest()[:16]})")
    print(f"  boot_block_touched = {h.rom.boot_block_touched}; erased data-flash reads: {dict(h.b.m.fcu.erased_reads)}")
    print("events:"); [print("  ", e) for e in h.events]
    return h
