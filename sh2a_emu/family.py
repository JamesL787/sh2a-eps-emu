"""Per-car setup for the SH-2A (SH72A0) Honda EPS family: chip image assembly (loader layouts), keyed EEPROM and the
THR-family bench. NO image, EEPROM or loader ships with this package; every file is yours (env vars below).

Families / flash layouts (image is always padded to 0x80000; the 0x60000-byte parts simply end earlier):
  civic : 0x60000 parts (Clarity, Civic)   app 0x4000-0x50000, lower loader 0-0x4000, upper loader 0x50000-0x60000
  crv   : 0x80000 parts (CR-V, Insight)    app 0x4000-0x70000, lower loader 0-0x4000, upper loader 0x70000-0x80000
  thr   : 0x80000 parts (THR family: TJB, THR, T5R, T7T, T7W, ...)  app 0xC000-0x80000, boot block [0,0x2000) +
          UART-user region [0x2000,0xC000) taken from donor files
A collection image whose loader areas are erased (all 0xFF) gets them from a donor image of the same family.
CR-V / Insight run with SH2A_XIN_HZ=12500000 (100 MHz f(SYS)); everything else at the 10 MHz default.

Environment:
  SH2A_IMG_<CAR>       your image for CAR (e.g. SH2A_IMG_C020=/path/app.bin)           (CAR names: see CARS)
  SH2A_LOADER_CIVIC    donor image providing the civic-family loaders (0-0x4000, 0x50000-0x60000)
  SH2A_LOADER_CRV      donor image providing the crv-family loaders   (0-0x4000, 0x70000-0x80000)
  SH2A_THR_BOOT        8 KiB THR boot block;  SH2A_THR_USER   THR user dump (>= 0xC000 bytes)
  SH2A_DONOR_EEPROM    a real 32 KiB EEPROM dump whose variant-key block (0x5800) is rewritten per car
"""
import os, ctypes
import paths, periph

# car -> (family, default variant key, note). The variant key (5 ASCII bytes in the EEPROM key block) selects the
# firmware's variant record (LKAS gate/row); a wrong or missing key gives the "00000" default record (LKAS off).
CARS = {
    "TRW":  ("civic", "TRWF4", "Clarity"),
    "C020": ("civic", "TBCA9", "Civic"), "C120": ("civic", "TBHC5", "Civic"), "A030": ("civic", "TBCA2", "Civic"),
    "TEG":  ("civic", "TEGA2", "Civic (JDM)"), "TGG": ("civic", "TGGA5", "Civic"),
    "H020": ("civic", "TETH0", "Civic 1.5T sedan, Asian market, with driver assistance"), "H510": ("civic", "TETH5", "Civic 1.5T sedan luxury, Asian market, no driver assistance"),
    "A040": ("crv", "TLAA1", "CR-V"), "A220": ("crv", "TLBA5", "CR-V"), "TXM": ("crv", "TXMA0", "Insight"),
    "THR":  ("thr", "THRA0", "Odyssey"), "TJB": ("thr", "TJBA0", "RDX"),
    "T5R":  ("thr", "T5RA0", "THR family"), "T7T": ("thr", "T7TM0", "THR family"), "T7W": ("thr", "T7WA0", "THR family"),
}
KEY_OFF = {"civic": 0x5800, "crv": 0x5800, "thr": 0x6800}
# Cars whose app requests each SBI0 partner frame on a port pin: it waits for the frame line (PG1) high, arms SBI0 +
# DMA, drives the request pin low and raises it again in the DMA-complete ISR. With a free-running placeholder master
# the app can arm mid-frame and receive every frame shifted by 0-2 words (A220: partner status byte jumps -> fault bit
# toggles -> event log churns the EEPROM mirror -> 10 verify retries -> EEPROM manager stops). Other cars measured
# aligned without it (TRW, A030, C020, H020, TEG, A040, TXM). (port read register, bit)
SPI_REQ_GATE = {"A220": (0xFF46400C, 2)}      # PG2


def _rd(p): return open(os.path.expanduser(p), "rb").read()
def nonff(b): return any(x != 0xFF for x in b)


def chip(car):
    """-> (path of the assembled 0x80000-byte image, loader source note)"""
    fam = CARS[car][0]
    app = _rd(paths.env_path("SH2A_IMG_" + car, "your image for car %s" % car)); app = app + b"\xff" * (0x80000 - len(app))
    if fam == "civic":
        d = _rd(paths.env_path("SH2A_LOADER_CIVIC", "a civic-family donor image (loaders)"))
        lo = app[:0x4000] if nonff(app[:0x4000]) else d[:0x4000]
        up = app[0x50000:0x60000] if nonff(app[0x50000:0x60000]) else d[0x50000:0x60000]
        img = lo + app[0x4000:0x50000] + up + app[0x60000:0x80000]
    elif fam == "crv":
        d = _rd(paths.env_path("SH2A_LOADER_CRV", "a CR-V-family donor image (loaders)"))
        up = app[0x70000:0x80000] if nonff(app[0x70000:0x80000]) else d[0x70000:0x80000]
        lo = app[:0x4000] if nonff(app[:0x4000]) else d[:0x4000]
        img = lo + app[0x4000:0x70000] + up
    else:
        b = _rd(paths.env_path("SH2A_THR_BOOT", "the 8 KiB THR boot block")); u = _rd(paths.env_path("SH2A_THR_USER", "a THR user dump"))
        assert len(b) == 0x2000
        img = b + u[0x2000:0xC000] + app[0xC000:]
    assert len(img) == 0x80000
    p = paths.out("img", "%s.chip.bin" % car); tmp = "%s.%d" % (p, os.getpid()); open(tmp, "wb").write(img); os.replace(tmp, p)
    return p, fam


def keyed_eeprom(car, key=None):
    """donor EEPROM with the variant-key block rewritten to `key` (55 AA | key | key | ~key | AA 55)"""
    fam, k0, _ = CARS[car]; key = key or k0
    d = bytearray(_rd(paths.env_path("SH2A_DONOR_EEPROM", "a real 32 KiB EEPROM dump")))
    k = key.encode(); assert len(k) == 5
    blk = bytearray(d[0x5800:0x5818]); assert blk[0:2] == b"\x55\xaa" and blk[0x11:0x13] == b"\xaa\x55", "donor has no key block at 0x5800"
    blk[2:0x11] = k + k + bytes(~x & 0xFF for x in k)
    d[KEY_OFF[fam]:KEY_OFF[fam] + 0x18] = blk
    p = paths.out("img", "eep_%s_%s.bin" % (car, key)); tmp = "%s.%d" % (p, os.getpid()); open(tmp, "wb").write(d); os.replace(tmp, p)
    return p


def setup_thr(b):
    """THR-family bench: PG2 = SBI0 partner frame line, SCI channels modelled (SCI1 echo peer placeholder), CPU writes
    into ROM space ignored and counted."""
    m = b.m
    m.ports.dynamic[("G", 2)] = m.sbi[0].pg01
    f = periph._L.pm_sci_enable; f.argtypes = [ctypes.c_void_p]; f.restype = None; f(m._p)
    g = periph._L.sh2a_romw_ignore; g.argtypes = [ctypes.c_void_p, ctypes.c_int]; g.restype = None; g(b.cpu._p, 1)


def setup_spi_gate(b, car):
    """Make the SBI0 placeholder master request-driven (periph_core.c pm_master_wait) for cars in SPI_REQ_GATE.
    Needs Boot(..., spi_master=True) on the C peripherals. Returns True if set."""
    gate = SPI_REQ_GATE.get(car)
    if not gate or b.m.sbi[0].master is None: return False
    if not hasattr(b.m, "_p"): raise SystemExit("setup_spi_gate needs the C peripherals (periph.C_PERIPH = True)")
    periph._L.pm_master_wait(b.m._p, 0, 1, gate[0], gate[1]); return True


def romw_count(b):
    f = periph._L.sh2a_romw_n; f.argtypes = [ctypes.c_void_p]; f.restype = ctypes.c_ulonglong; return f(b.cpu._p)
