#!/usr/bin/env python3
"""
Read-only backup of a Mazda CX-5 EPS (KSD5-3210X-C, MCU R5F72A07, 384 KB) over CCP.

    python3 ccp_eps_backup.py --dump code_1.bin        # code flash 0..0x5FFFF, checked by its own CRCs/sum
    python3 ccp_eps_backup.py --dflash dflash_1.bin    # data flash 0x80100000, 32 KB (per-unit data)
    python3 ccp_eps_backup.py --compare dflash_1.bin dflash_2.bin   # offline, per 2 KB block

Take every dump twice with fresh file names; the two code-flash passes must be identical
and pass ../fix_checksums.py (CRC-32 A/B, sum, validity words).
Start a data-flash pass at least 10 s after ignition on: while the EPS is busy
with its own NVM, reads there return a status byte, not data (emulator, 12-05).
Data flash has no reference: two passes must agree; erased 2 KB blocks may read
back differently between passes (manual 25.6.2), --compare lists them.
Follows the known keyless CCP dumpers. Sends only CONNECT, SET_MTA,
UPLOAD, EXCHANGE_ID and GET_VERSION. A failed pass keeps its confirmed bytes.
"""
import argparse
import hashlib
import os
import sys
import time
from pathlib import Path

for _p in ("/data/openpilot", "/data/pythonpath", os.path.expanduser("~/openpilot")):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)
try:
    from panda import Panda
except Exception as e:  # noqa: BLE001
    Panda, _PANDA_ERR = None, e   # --compare works offline; the dump modes stop in CCP.__init__


def _safety_mode(attr, enum_name, fallback):
    v = getattr(Panda, attr, None)
    if v is not None:
        return int(v)
    for mod in ("opendbc.car.structs", "cereal.car"):
        try:
            CarParams = __import__(mod, fromlist=["CarParams"]).CarParams
            return int(getattr(CarParams.SafetyModel, enum_name))
        except Exception:  # noqa: BLE001
            continue
    return fallback


ALLOUTPUT = _safety_mode("SAFETY_ALLOUTPUT", "allOutput", 17)
SILENT    = _safety_mode("SAFETY_SILENT",    "silent",    0)

# ---------------- Mazda EPS CCP config ----------------
CRO_TRY  = [0x06B0]        # Mazda EPS CRO (answers CONNECT). DTO 0x6B1 is auto-discovered.
BUSES_TRY = [0, 1, 2]      # which panda bus the EPS is on - sweep all
STATIONS = [0x1711]        # CONNECT station address
CHUNK = 5                  # bytes per read (max data per CCP DTO frame)

FLASH_SIZE = 0x60000
KSD5_SHA256 = "a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c"  # KSD5-3210X-C-00 / KJ01-3210X-A-00
SRAM  = (0xFFF80000, 0x00010000)   # 64 KB on-chip RAM (live state)
DFLASH = (0x80100000, 0x00008000)  # 32 KB data flash, 2 KB erase blocks
DF_BLOCK = 0x800

# command codes actually sent (all read-only)
C_CONNECT, C_SET_MTA, C_UPLOAD = 0x01, 0x02, 0x04
C_EXCHANGE_ID, C_GET_VERSION = 0x17, 0x1B


class CCP:
    def __init__(self, bus, cro_try=None, stations=None, ext=0x00, verbose=True):
        self.bus = bus
        self.cro_try = cro_try or CRO_TRY
        self.stations = stations or STATIONS
        self.ext = ext            # CCP address extension for reads
        self.verbose = verbose
        self.ctr = 0
        self.dto = None           # locked after discovery; None = accept any id
        self.cro = self.cro_try[0]
        if Panda is None:
            sys.exit(f"could not import panda ({_PANDA_ERR}). Run on the comma:\n"
                     "  cd /data/openpilot && python3 <path>/ccp_eps_backup.py ...")
        self.p = Panda()
        self.p.set_safety_mode(ALLOUTPUT)
        self._assert_alloutput()
        self.p.can_clear(0xFFFF)

    def _assert_alloutput(self):
        time.sleep(0.15)
        try:
            mode = self.p.health().get("safety_mode")
        except Exception:  # noqa: BLE001
            return
        if mode is not None and int(mode) != ALLOUTPUT:
            raise SystemExit(
                f"\n*** ABORT: panda safety is {mode} (ALLOUTPUT={ALLOUTPUT}), not ALLOUTPUT.\n"
                f"    openpilot/pandad is still running and re-asserting it -> it will DROP the\n"
                f"    CRO (the 'no DTO' failure). Stop it first:  sudo systemctl stop comma\n")

    def close(self):
        try:
            self.p.set_safety_mode(SILENT)
        except Exception:  # noqa: BLE001
            pass

    def _next_ctr(self):
        self.ctr = (self.ctr + 1) & 0xFF
        return self.ctr

    def _drain(self, maxit=1000):
        for _ in range(maxit):
            if not self.p.can_recv():
                return

    def xfer(self, body, timeout=0.05, retries=6):
        """Send CRO (we own byte[1]=counter), drain first, then spin-recv for the
        matching CRM `FF 00 <ctr> ...`. Returns (dto_id, frame) or (None, None)."""
        for _ in range(retries):
            c = self._next_ctr()
            frame = bytearray((bytes(body) + b"\x00" * 8)[:8])
            frame[1] = c
            self._drain()
            self.p.can_send(self.cro, bytes(frame), self.bus)
            deadline = time.time() + timeout
            while time.time() < deadline:
                for msg in self.p.can_recv():
                    addr, dat, src = _unpack(msg)
                    if (src & 0x80) or (src & 0x7F) != self.bus:
                        continue
                    if len(dat) >= 3 and dat[0] == 0xFF and dat[1] == 0x00 and dat[2] == c:
                        if self.dto is None or addr == self.dto:
                            return addr, bytes(dat)
        return None, None

    def connect(self):
        self.dto = None
        for cro in self.cro_try:
            self.cro = cro
            for station in self.stations:
                addr, _ = self.xfer([C_CONNECT, 0, station & 0xFF, (station >> 8) & 0xFF], retries=4)
                if addr is not None:
                    self.dto = addr
                    if self.verbose:
                        print(f"  bus {self.bus}: CONNECT (CRO {cro:#06x}, station {station:#06x}) "
                              f"-> CRM on {addr:#06x}  [locked CRO={cro:#06x} DTO={addr:#06x}]")
                    return True
        self.cro = self.cro_try[0]
        if self.verbose:
            print(f"  bus {self.bus}: CONNECT -> no reply "
                  f"(CROs {[hex(x) for x in self.cro_try]}, stations {[hex(x) for x in self.stations]})")
        return False

    # ---- read primitives (address-extension aware) ----
    def set_mta(self, addr, ext=None):
        e = self.ext if ext is None else ext
        _, r = self.xfer([C_SET_MTA, 0, 0x00, e & 0xFF] + list(addr.to_bytes(4, "big")))
        return r is not None

    def upload(self, n=CHUNK):
        _, r = self.xfer([C_UPLOAD, 0, n], retries=1)
        return r[3:3 + n] if r else None

    # ---- id / version (read-only) ----
    def get_version(self, main=2, release=1):
        _, r = self.xfer([C_GET_VERSION, 0, main, release])
        return (r[3], r[4]) if r and len(r) >= 5 else None

    def exchange_id(self):
        _, r = self.xfer([C_EXCHANGE_ID, 0, 0, 0, 0, 0, 0, 0])
        if not r or len(r) < 7:
            return None
        return {"id_len": r[3], "dtype": r[4], "res_avail": r[5], "res_prot": r[6]}


def _unpack(msg):
    if len(msg) == 4:
        addr, _bt, dat, src = msg
    else:
        addr, dat, src = msg[0], msg[-2], msg[-1]
    return addr, bytes(dat), int(src)


def _ascii(b):
    return "".join(chr(x) if 32 <= x < 127 else "." for x in (b or b""))


def _rmask(m):
    bits = []
    if m & 0x01: bits.append("CAL")
    if m & 0x02: bits.append("DAQ")
    if m & 0x40: bits.append("PGM")
    return "+".join(bits) if bits else "none"


# ---------------- modes ----------------
def do_id(buses, cro_try, stations):
    print(f"[id] CCP CONNECT + version + device id — CROs {[hex(x) for x in cro_try]}, "
          f"stations {[hex(x) for x in stations]}")
    for bus in buses:
        c = CCP(bus, cro_try, stations)
        try:
            if not c.connect():
                c.close(); continue
            ver = c.get_version()
            if ver:
                print(f"  CCP version = {ver[0]}.{ver[1]}")
            ex = c.exchange_id()
            if ex:
                print(f"  EXCHANGE_ID: id_len={ex['id_len']} dtype={ex['dtype']} "
                      f"res_avail=0x{ex['res_avail']:02x} ({_rmask(ex['res_avail'])}) "
                      f"res_prot=0x{ex['res_prot']:02x} ({_rmask(ex['res_prot'])})")
                # the slave sets MTA0 to its device-id; read it back
                idn = ex["id_len"] or 8
                got = b""
                while len(got) < idn:
                    chunk = c.upload(min(CHUNK, idn - len(got)))
                    if not chunk:
                        break
                    got += chunk
                print(f"  device id    = {got[:idn].hex(' ')}  '{_ascii(got[:idn])}'")
                prot = ex["res_prot"]
                if prot & 0x01:
                    print("  NOTE: CAL (read) shows PROTECTED — but your UPLOADs worked, so reads are open in practice.")
                else:
                    print("  CAL (read) NOT protected -> keyless dump OK.")
                if prot & 0x40:
                    print("  PGM (flash write) is protected (expected; we never write).")
            return 0
        finally:
            c.close()
    print("  no CONNECT on any bus. ignition ON? openpilot stopped?")
    return 1


def do_compare(a, b):
    x, y = Path(a).read_bytes(), Path(b).read_bytes()
    if len(x) != len(y):
        print(f"[compare] sizes differ: {len(x)} vs {len(y)}")
        return 2
    bad = [i for i in range(0, len(x), DF_BLOCK) if x[i:i + DF_BLOCK] != y[i:i + DF_BLOCK]]
    for i in bad:
        n = sum(p != q for p, q in zip(x[i:i + DF_BLOCK], y[i:i + DF_BLOCK]))
        print(f"  block {i:#07x}: {n} bytes differ (erased block, or a block the EPS rewrote between passes)")
    print(f"[compare] {len(x) // DF_BLOCK - len(bad)} of {len(x) // DF_BLOCK} blocks identical; "
          f"SHA-256 {hashlib.sha256(x).hexdigest()[:16]} / {hashlib.sha256(y).hexdigest()[:16]}")
    return 0 if not bad else 3


def do_dump(outpath, buses, cro_try, stations, *, region="code"):
    start, length = {"code": (0, FLASH_SIZE), "sram": SRAM, "dflash": DFLASH}[region]
    path = Path(outpath)
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        print(f"[dump] {path} exists. Use a fresh filename for a sequential pass.")
        return 1
    for bus in buses:
        c = CCP(bus, cro_try, stations)
        try:
            if not c.connect():
                continue
            if not c.set_mta(start):
                print(f"[dump] SET_MTA failed at {start:#010x}")
                return 1
            print(f"[dump] bus {bus}, sequential UPLOAD, {length} bytes from {start:#010x}")
            with path.open("xb") as stream:
                n = 0
                while n < length:
                    want = min(CHUNK, length - n)
                    data = c.upload(want)
                    if data is None or len(data) != want:
                        print(f"[dump] UPLOAD failed at {start+n:#010x}. Kept {n} confirmed bytes.")
                        return 1
                    stream.write(data)
                    n += want
                    if n % 8192 < CHUNK:
                        stream.flush()
                        print(f"  {n}/{length} ({100*n//length}%)", flush=True)
        finally:
            c.close()
        saved = path.read_bytes()
        digest = hashlib.sha256(saved).hexdigest()
        print(f"[dump] {path}  {len(saved)} bytes  SHA-256 {digest}")
        if len(saved) != length:
            print(f"[failed] expected {length} bytes")
            return 2
        if region == "code":
            sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
            import fix_checksums
            bad = [r[0] for r in fix_checksums.report(saved) if not r[-1]]
            if bad:
                print(f"[failed] the dump fails its own checks: {', '.join(bad)} (aliased or shifted read? dump again)")
                return 2
            print("[verified] CRC-32 A/B, sum and validity words check")
            if digest == KSD5_SHA256:
                print("[note] identical to the KSD5-3210X-C-00 / KJ01-3210X-A-00 image we know")
            else:
                print("[note] differs from the KSD5-3210X-C-00 image we know: build any update from this dump")
        else:
            print("[note] no reference for this region: take a second pass and run --compare")
        return 0
    print("No CCP connection.")
    return 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dump", metavar="OUT", help="read and verify exactly 384 KiB of flash")
    mode.add_argument("--id", action="store_true", help="read device identification")
    mode.add_argument("--sram", metavar="OUT", help="read live SRAM separately and print its SHA-256")
    mode.add_argument("--dflash", metavar="OUT", help="read the 32 KB data flash at 0x80100000")
    mode.add_argument("--compare", nargs=2, metavar=("A", "B"), help="compare two passes per 2 KB block (offline)")
    ap.add_argument("--upload", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--bus", type=int, default=None)
    ap.add_argument("--cro", type=lambda x: int(x, 0), default=None, help="pin a single CRO id (default 0x6B0)")
    ap.add_argument("--station", type=lambda x: int(x, 0), default=None, help="pin CONNECT station (default 0x1711)")
    # Accept the previously documented invocation for this exact range.
    ap.add_argument("--start", type=lambda x: int(x, 0), choices=[0], help=argparse.SUPPRESS)
    ap.add_argument("--len", type=lambda x: int(x, 0), choices=[FLASH_SIZE], help=argparse.SUPPRESS)
    a = ap.parse_args()
    buses = [a.bus] if a.bus is not None else BUSES_TRY
    cro_try = [a.cro] if a.cro is not None else CRO_TRY
    stations = [a.station] if a.station is not None else STATIONS

    if a.compare:
        return do_compare(*a.compare)
    print("=" * 70)
    print(" Mazda EPS CCP dump — READ-ONLY. Car PARKED, ignition ON, openpilot STOPPED")
    print(" (sudo systemctl stop comma). Ctrl-C safe (restores SILENT).")
    print("=" * 70)
    try:
        if a.id:   return do_id(buses, cro_try, stations)
        region = "sram" if a.sram else "dflash" if a.dflash else "code"
        return do_dump(a.dump or a.sram or a.dflash, buses, cro_try, stations, region=region)
    except KeyboardInterrupt:
        print("\n[abort] interrupted — bus left in SILENT mode.")
        return 130
    ap.print_help()
    return 1


# --- self-guard: every CCP command sent goes through xfer([<code>, ...]); the first
#     token at each xfer call-site must be one of the read-only command constants. ---
def _assert_read_only_source():
    import re
    src = open(os.path.abspath(__file__), "r", encoding="utf-8").read()
    allowed = {"C_CONNECT", "C_SET_MTA", "C_UPLOAD",
               "C_EXCHANGE_ID", "C_GET_VERSION"}
    firsts = set(re.findall(r"\.xfer\(\[\s*([A-Za-z0-9_]+)", src))
    bad = firsts - allowed
    assert not bad, f"READ-ONLY GUARD TRIPPED: non-read command(s) via xfer: {sorted(bad)}"
    # and make sure no write/erase/program command constant is even defined (tokens
    # built from parts so these guard lines are not themselves matches)
    for tok in ("C_" + "DNLOAD", "C_" + "PROGRAM", "C_" + "CLEAR_MEMORY",
                "C_" + "MOVE", "C_" + "DNLOAD6"):
        assert tok not in src, f"READ-ONLY GUARD TRIPPED: forbidden constant {tok}"


if __name__ == "__main__":
    _assert_read_only_source()
    sys.exit(main())
