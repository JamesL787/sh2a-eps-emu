"""
Glue between flash/container (EpsFlasher, eps_vbf) and the sh2a-eps-emu FlashHarness (real KJ01 boot code,
strict FCU model). Emulator only: nothing here opens a CAN interface; transport_panda is never imported.
"""
import hashlib
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FLASH = os.path.abspath(os.path.join(HERE, "..", ".."))             # mazda/flash
EMU = os.path.abspath(os.path.join(FLASH, "..", ".."))              # repository root
CONTAINER = os.path.join(FLASH, "container")
DRIVER_DIR = os.path.join(FLASH, "driver")
DRIVER_BIN = os.path.join(DRIVER_DIR, "flashdrv.bin")
WORK = os.path.join(HERE, "work")

sys.path.insert(0, os.path.join(EMU, "sh2a_emu"))
sys.path.insert(0, CONTAINER)
sys.path.insert(0, FLASH)
import inputs  # noqa: E402
import synth  # noqa: E402
import mazda_flash_harness as M  # noqa: E402
import stub_driver  # noqa: E402
import eps_vbf as V  # noqa: E402
import eps_uds_flash as U  # noqa: E402

# Your inputs (mazda/flash/inputs.py): the unit's code flash image, its RAM snapshot and its data flash.
STOCK = inputs.need("SH2A_IMAGE", inputs.IMAGE_WHAT)
SRAM = inputs.need("SH2A_SRAM_DUMP", "a 64 KiB RAM snapshot of the EPS")
DATAFLASH = inputs.need("SH2A_EEPROM", "a 32 KiB data flash dump of the EPS")

os.makedirs(WORK, exist_ok=True)


def sha(b):
    return hashlib.sha256(bytes(b)).hexdigest()


def stock():
    return open(STOCK, "rb").read()


def patched():
    """The image flashed in these runs: MAZDA_TARGET_IMAGE if set, else synth.make_target(stock())."""
    p = inputs.path("MAZDA_TARGET_IMAGE")
    return open(p, "rb").read() if p else synth.make_target(stock())


STOCK_SHA = sha(stock())
PATCHED_SHA = sha(patched())
TARGET_PN = patched()[0x37F17:0x37F18].decode()       # F188 revision letter of the target


def app_vbf(src, dst):
    return V.build_app_vbf(src, dst, mode="minimal")


def stub_vbf():
    blob = stub_driver.build(); stub_driver.check(blob)
    return V.build_driver_vbf(blob, part="EMU-STUB", test_only=True)     # test-only, never hardware


def real_driver_vbf():
    return V.build_driver_vbf(open(DRIVER_BIN, "rb").read())


def variant_vbf(name):
    """../../driver/<name>.bin (flashdrv_guard; the diagnostic variants after `python3 build.py`), allow-listed."""
    p = os.path.join(DRIVER_DIR, name + ".bin")
    if not os.path.exists(p):
        sys.path.insert(0, DRIVER_DIR)
        import build
        return V.build_driver_vbf(build.build(name)[0])
    return V.build_driver_vbf(open(p, "rb").read())


def lock_bits(spec):
    """'unlocked' = every block's lock bit erased (not protected); 'locked:0x50000,0x10000' = those protected,
    others not. Only matters for a driver that leaves FPROTR.FPROTCN = 0 (the real flashdrv does)."""
    from flash_model import BLOCKS
    if spec == "unlocked":
        return {a: 1 for a, n in BLOCKS}
    if spec.startswith("locked:"):
        prot = {int(x, 16) for x in spec[7:].split(",")}
        return {a: (0 if a in prot else 1) for a, n in BLOCKS}
    raise ValueError(spec)


def harness(img, stub=True, **kw):
    if "workdir" not in kw:           # one directory per harness: parallel workers must not share code_flash_current.bin
        import tempfile
        os.makedirs(os.path.join(WORK, "h"), exist_ok=True)
        kw["workdir"] = tempfile.mkdtemp(prefix=f"h{os.getpid()}_", dir=os.path.join(WORK, "h"))
    eep = kw.pop("eeprom", DATAFLASH)
    return M.FlashHarness(img, SRAM, eep, stub_driver=stub, **kw)


class EmuTransport(U.Transport):
    """The container's Transport over the emulator harness. The harness Transport already has the same four
    methods on emulated time; this wrapper only pins the interface and counts frames."""

    def __init__(self, h, rx_ids=(0x738,)):
        self.h = h
        self.t = h.transport(rx_ids)
        self.sent = 0
        self.hardware = False

    def send(self, arb_id, data):
        self.sent += 1
        self.t.send(arb_id, bytes(data))

    def recv(self, timeout_s):
        return self.t.recv(timeout_s)

    def now(self):
        return self.t.now()

    def sleep(self, s):
        self.t.sleep(s)


def writ(h):
    """True if data flash 0x6008 holds "Writ" (live FCU model state)."""
    df = h.data_flash()
    return df[0x6008:0x600C] == b"Writ"


def blocks_changed(a, b):
    return [(x, y) for x, y in V.MEM_TABLE if a[x:y] != b[x:y]] + ([(0, 0x8000)] if a[:0x8000] != b[:0x8000] else [])


def flash(h, src, dst, drv_vbf, log=None, allow_resume=False, cf_gap_s=0.001, frames=False, settle=1.5):
    """Run EpsFlasher.flash on the harness. Returns (flasher, transport). `src` is also the target dump."""
    tr = EmuTransport(h)
    lines = []
    f = U.EpsFlasher(tr, log_sink=(log or lines.append), frames=frames, cf_gap_s=cf_gap_s, allow_test_driver=True)
    if settle and h.now() < settle:
        h.run_for(settle - h.now())
    f.flash(app_vbf(src, dst), drv_vbf, src, src, allow_resume=allow_resume, guard_driver_vbf=variant_vbf("flashdrv_guard"))
    return f, tr
