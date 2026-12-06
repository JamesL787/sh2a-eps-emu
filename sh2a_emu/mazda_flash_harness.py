"""Boot-mode UDS harness for the Mazda CX-5 2022 EPS (boot KJ01-3210X-A-00, app KSD5-3210X-C-00) on the strict emulator.

Runs the real image (boot block + application) with the ROM P/E model (flash_model.RomFlash + periph.FCU ROM part) and
exposes the EPS's bus-0 CAN as a Transport, so a flasher written against real hardware can drive it unchanged:

    from mazda_flash_harness import FlashHarness
    h = FlashHarness()                           # SH2A_IMAGE / SH2A_SRAM_DUMP / SH2A_EEPROM; t = 0 is power-on
    tp = h.transport()                           # Transport: send / recv / now / sleep (emulated time)
    tp.send(0x730, bytes.fromhex("0210020000000000"))
    print(tp.recv(0.1))                          # (0x738, b'\\x06\\x50\\x02...') or None
    h.power_cycle(); h.schedule_power_cycle(t)   # resets at any instant; flash and data flash persist
    h.dump_code_flash("cf.bin"); h.dump_data_flash("df.bin"); h.save_image("img.bin")   # img.bin: replay.py --img

UDS ids (boot ROM tables 0x5A62/0x5A54 [read]): request 0x730 (physical), 0x7DF (functional), response
0x738. Boot frames must have DLC 8 (the boot drops shorter ones); the Transport sends exactly the bytes it is given.

Strictness: any FLASH strict stop (illegal FCU use, ROM read in P/E mode, programming a non-erased page, missing clock
notification, unknown lock bit, ...) raises FlashEmuError; any other emulator stop raises HarnessStop; touching the
boot block 0x0000-0x7FFF raises BootBlockTouched unless allow_boot_block=True (FlashHarness.rom.boot_block_touched
is the flag either way). Internal WDT underflow (§10, 131 ms with the boot's WDTCR0 = H'DE) is an MCU reset: the
harness resets the MCU (RAM kept) and logs it; an erase/program in progress at that moment leaves its target
indeterminate (see flash_model.RomFlash).

Inputs are yours (the repository ships none): SH2A_IMAGE (code flash, 0x60000 bytes), SH2A_SRAM_DUMP (64 KiB RAM
snapshot) and SH2A_EEPROM (32 KiB data flash), or the matching constructor arguments. The smoke client and the stub demo
take the security-access key from the image itself (mazda/flash/image_secrets.py).

CLI:  python3 mazda_flash_harness.py smoke  [--img ... --sram ... --eeprom ...]
      python3 mazda_flash_harness.py stub-demo [--out DIR]
See FLASH_EMU.md (repository root).
"""
import os, sys, struct, time, collections, hashlib, tempfile, argparse, ctypes

H = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, H)
import boot, periph, flash_model, paths
from flash_model import FlashModelError

F = periph.F_SYS
FLASH_TOOLS = os.path.join(os.path.dirname(H), "mazda", "flash")
UDS_REQ, UDS_FUNC, UDS_RESP = 0x730, 0x7DF, 0x738
PARAM = 0xFFF80D94                      # HIS parameter block (boot 0x3BF0) [read]
STUB_BASE = 0xFFF80000                  # flash driver RAM address (boot 0x3122) [read]
XW_STEP = 0.3e-3                        # external watchdog sampling step (boot toggles PA5 every 1 ms: sample faster)
BIT_TIME = 2e-6                         # 500 kbit/s (boot CAN bit timing at f(PBA) = 10 MHz) [read]


class HarnessStop(Exception):
    """The emulator stopped for a reason that is not a modeled reset."""


class FlashEmuError(HarnessStop):
    """A FLASH strict stop: something the real flash controller would reject or that is not modeled."""


class BootBlockTouched(FlashEmuError):
    """Erase or program inside 0x0000-0x7FFF (the boot block)."""


def frame_time(dlc):
    """Bus time of a standard data frame without stuff bits: 47 + 8*dlc bits [inferred, 500 kbit/s]."""
    return (47 + 8 * dlc) * BIT_TIME


class Transport:
    """The interface the flasher is written against. Time is emulated seconds since the harness's first power-on.
    recv() returns frames the EPS transmitted on bus 0 whose id is in rx_ids (default: the UDS response 0x738 only;
    rx_ids=None returns everything, including the application's cyclic 0x086/0x240/0x241)."""
    def __init__(self, harness, rx_ids=(UDS_RESP,)):
        self.h = harness
        self.rx_ids = None if rx_ids is None else set(rx_ids)
        self._q = collections.deque()
        harness._sinks.append(self)

    def _push(self, t, arb_id, data):
        if self.rx_ids is None or arb_id in self.rx_ids: self._q.append((t, arb_id, data))

    def send(self, arb_id: int, data: bytes):
        self.h.send(arb_id, bytes(data))

    def recv(self, timeout_s: float):
        """-> (arb_id, data) | None. Advances emulated time until a frame arrives or timeout_s has elapsed."""
        deadline = self.h.now() + max(0.0, timeout_s)
        while True:
            if self._q:
                t, a, d = self._q.popleft()
                return (a, d)
            if self.h.now() >= deadline - 1e-12: return None    # same tolerance as advance_to
            self.h.advance_to(min(deadline, self.h.now() + self.h.poll_step))

    def recv_t(self, timeout_s: float):
        """Like recv, but -> (t_bus, arb_id, data) | None (t_bus = emulated time the frame was sent)."""
        deadline = self.h.now() + max(0.0, timeout_s)
        while True:
            if self._q: return self._q.popleft()
            if self.h.now() >= deadline - 1e-12: return None    # same tolerance as advance_to
            self.h.advance_to(min(deadline, self.h.now() + self.h.poll_step))

    def now(self) -> float:
        return self.h.now()

    def sleep(self, s: float):
        self.h.advance_to(self.h.now() + max(0.0, s))


class FlashHarness:
    def __init__(self, img=None, sram=None, eeprom=None, *, timing="typ", strict=True,
                 allow_boot_block=False, indeterminate="strict", lock_bits=None, companion=True, power=True,
                 stub_driver=False, workdir=None, poll_step=0.25e-3, ext_wdt_timeout=50e-3, eeprom_erased_read=0xFF, stub_corrupt=False,
                 verbose=False):
        """img/eeprom: path or bytes. timing: 'typ' | 'max' (Table 30.25) | 'fast' (1/100 of typ, test only).
        strict: FCU errors raise (False: latch the error bits like hardware and record them in rom.errors).
        indeterminate: what cells interrupted mid-erase/program read as at the next power-up: 'strict' (raise),
        'erased', 'keep', 'zero'. stub_driver: intercept the EMU stub driver's entry points (stub_driver.bin)."""
        img = img if img is not None else paths.env_path("SH2A_IMAGE", "the EPS code flash image (0x60000 bytes)")
        sram = sram if sram is not None else paths.env_path("SH2A_SRAM_DUMP", "a 64 KiB RAM snapshot of the EPS")
        eeprom = eeprom if eeprom is not None else paths.env_path("SH2A_EEPROM", "the 32 KiB data flash dump")
        img_b = img if isinstance(img, (bytes, bytearray)) else open(os.path.expanduser(img), "rb").read()
        eep_b = eeprom if isinstance(eeprom, (bytes, bytearray)) else open(os.path.expanduser(eeprom), "rb").read()
        if len(eep_b) != 0x8000: raise ValueError("data flash image must be 32 KiB")
        self.sram = sram
        self.rom = flash_model.RomFlash(img_b, timing=timing, strict=strict, lock_bits=lock_bits,
                                        allow_boot_block=allow_boot_block)
        self.rom.clock = self.now
        self.eep = bytearray(eep_b)
        self.indeterminate = indeterminate
        self.use_companion, self.use_power = companion, power
        self.stub_driver = stub_driver
        self.workdir = workdir or tempfile.mkdtemp(prefix="mazda_flash_")
        self.poll_step = poll_step
        self.ext_wdt_timeout = ext_wdt_timeout
        self.eeprom_erased_read = eeprom_erased_read   # None = strict stop on reading erased data flash
        self.stub_corrupt = stub_corrupt               # test only: stub writes byte 0 of each page inverted
        self.verbose = verbose
        self.events = []                # (t, kind, detail): harness-level (power, resets, stops)
        self.tx_log = []                # (t, arb_id, data) every EPS bus-0 transmission
        self.rx_log = []                # (t, arb_id, data) every frame the harness put on the bus
        self.stub_calls = []            # (t, fn, addr, len) intercepted stub driver calls
        self._sinks = []
        self._answers = {}              # companion answers by image sha
        self._t_base = 0.0
        self._bus_free = 0.0
        self._sched = []                # [(t, kind)] scheduled resets
        self.b = None
        self._power_on(ram=None, why="initial power-on")

    # ------------------------------------------------------------------ time
    def now(self):
        if self.b is None: return self._t_base
        return self._t_base + self.b.m.now() / F

    def _log(self, kind, detail=""):
        self.events.append((round(self.now(), 6), kind, detail))
        if self.verbose: print(f"[{self.now():10.6f}] {kind} {detail}", flush=True)

    # ------------------------------------------------------------------ instance management
    def _sync_eep_out(self):
        """Copy the live data flash out of the FCU model (bytes never written / erased read back as H'FF)."""
        if self.b is None: return
        f = self.b.m.fcu
        if f.eep is not None:
            self.eep = bytearray(f.eep[k] if f.written[k] else 0xFF for k in range(0x8000))

    def _power_off(self, why):
        if self.b is None: return
        f = self.b.m.fcu
        if f.busy_until is not None:
            if f.rom_op is None:
                raise FlashEmuError(f"FLASH: {why} while a data-flash command is in progress: data-flash indeterminate "
                                    "state is not modeled")
            self.rom.abort(f"{why} during {f.rom_op}")
            self._log("ABORT", f"{why} during {f.rom_op}")
        self._sync_eep_out()
        self._t_base = self.now()
        self.b = None

    def _learn_answers(self, path):
        sha = self.rom.sha256()
        if sha in self._answers: return self._answers[sha]
        import mazda_companion
        def scratch():
            try:
                periph.MOTOR_ON = False
                return boot.Boot(path, target="mazda-cx5", sram_path=self.sram)
            finally:
                periph.MOTOR_ON = True
        try:
            ans = mazda_companion.learn_answers(scratch)
        except (RuntimeError, periph.StrictStop) as e:
            ans = None
            self._log("companion", f"answers not learned for this image ({e}); application will not get a companion")
        self._answers[sha] = ans
        return ans

    def _power_on(self, ram, why):
        try:
            rng = self.rom.resolve_indeterminate(self.indeterminate)
        except FlashModelError as e:
            raise FlashEmuError(f"FLASH: {e} (set h.indeterminate and call h.power_cycle() again)")
        if rng: self._log("indeterminate", f"{self.indeterminate}: {[(hex(a), hex(b)) for a, b in rng]}")
        path = os.path.join(self.workdir, "code_flash_current.bin")
        open(path, "wb").write(bytes(self.rom.data))
        periph.EEPROM_IMAGE = bytes(self.eep); periph.EEPROM_ERASED_READ = self.eeprom_erased_read
        motor_on = periph.MOTOR_ON
        try:
            periph.MOTOR_ON = False
            b = boot.Boot(path, target="mazda-cx5", sram_path=self.sram, sci1_snapshot=True)
        finally:
            periph.MOTOR_ON = motor_on
        if ram is not None:
            ctypes.memmove(b.ram, bytes(ram), len(ram))
        b.m.fcu.attach_rom(self.rom); self.rom.clock = self.now
        self.rom.attach(b.cpu._bufs[0])
        if self.use_companion:
            ans = self._learn_answers(path)
            if ans is not None:
                import mazda_companion, mazda_power
                b.power = mazda_power.PowerStage(b.m, None) if self.use_power else None
                b.motor_drive = mazda_power.MotorDrive(b.m, b.cpu, None, b.power) if self.use_power else None
                b.companion = mazda_companion.Companion(b.m, b.cpu, ans, power=b.power, motor=b.motor_drive)
        b.m.can[0].on_tx = self._on_tx
        self._xw_val = None; self._xw_changes = 0; self._xw_last = self._t_base
        b.stops = [STUB_BASE + o for o in STUB_TRAPS] if self.stub_driver else []
        self.b = b
        self._log("power_on" if ram is None else "reset", why)

    def _on_tx(self, t, j, mb):
        mb = bytes(mb)
        ide = mb[0] & 0x80
        if ide: ident = int.from_bytes(mb[0:4], "big") & 0x1FFFFFFF
        else: ident = (int.from_bytes(mb[0:2], "big") >> 2) & 0x7FF
        dlc = mb[5] & 0x0F
        data = mb[6:6 + min(dlc, 8)]
        tt = self._t_base + t / F
        self.tx_log.append((tt, ident, data))
        for s in self._sinks: s._push(tt, ident, data)

    # ------------------------------------------------------------------ resets
    def power_cycle(self, off_s=0.1, why="power cycle"):
        """Power off now (an erase/program in progress is interrupted), stay off off_s, power on from reset. RAM is
        re-seeded from the SRAM snapshot (as for every replay); code and data flash keep their contents."""
        self._power_off(why)
        self._t_base += off_s
        self._bus_free = max(self._bus_free, self._t_base)
        self._power_on(ram=None, why=why)

    def reset(self, why="external reset"):
        """MCU reset with RAM retained (watchdog / RESET# pin); flash interrupted like a power cycle."""
        ram = bytes(self.b.ram)
        self._power_off(why)
        self._power_on(ram=ram, why=why)

    def schedule_power_cycle(self, t, off_s=0.1):
        """Power-cycle at emulated time t (seconds), whatever the flasher is doing then."""
        self._sched.append((t, "power", off_s)); self._sched.sort()

    def schedule_reset(self, t):
        self._sched.append((t, "reset", 0.0)); self._sched.sort()

    # ------------------------------------------------------------------ running
    def _on_stop(self, b, pc):
        off = pc - STUB_BASE
        if self.stub_driver and off in STUB_TRAPS:
            self._stub_call(STUB_TRAPS[off])
            b.cpu.s.pc = pc + 2          # continue at the stub's rts (the trapa is not executed)
        return True

    def advance_to(self, t_target):
        while self.now() < t_target - 1e-12:
            if self._sched and self._sched[0][0] <= self.now():
                t, kind, off = self._sched.pop(0)
                if kind == "power": self.power_cycle(off, why=f"scheduled power cycle at {t:.6f}")
                else: self.reset(why=f"scheduled reset at {t:.6f}")
                continue
            end = t_target
            if self._sched: end = min(end, max(self._sched[0][0], self.now()))
            if end <= self.now(): continue
            if self.ext_wdt_timeout: end = min(end, self.now() + XW_STEP)
            b = self.b
            r = b.run(10**12, int(round((end - self._t_base) * F)), on_stop=self._on_stop)
            self._check_flags()
            if self.ext_wdt_timeout and r == "virtual-time budget reached" and self._ext_wdt():
                continue
            if r == "virtual-time budget reached": continue
            if r and "WDT underflow" in r:
                self._log("WDT_RESET", r)
                self.reset(why="internal WDT underflow (MCU reset)")
                continue
            if r and ("FLASH" in r or "blocked" in r):
                self._log("STOP", r); raise FlashEmuError(r)
            self._log("STOP", r); raise HarnessStop(r)

    def _ext_wdt(self):
        """External watchdog on PA5 (FF464000 bit 5), toggled by the application's 0x30C36 together with the internal
        WDT refresh; the application stops toggling it to reset itself (shutdown_latch) [read]. The
        watchdog IC itself is not documented: armed by the second level change after reset, MCU reset after ext_wdt_timeout
        without a toggle [inferred]. The boot block toggles PA5 every 1 ms tick as well [tested: emulator trace], so the
        harness samples PA5 every XW_STEP (< half the toggle period)."""
        v = (self.b.cpu.read(0xFF464000, 2) >> 5) & 1
        if self._xw_val is not None and v != self._xw_val:
            self._xw_changes += 1; self._xw_last = self.now()
        self._xw_val = v
        if self._xw_changes >= 2 and self.now() - self._xw_last > self.ext_wdt_timeout:
            self._log("EXT_WDT_RESET", f"PA5 not toggled for {self.ext_wdt_timeout * 1e3:.0f} ms")
            self.reset(why="external watchdog (PA5) timeout")
            return True
        return False

    def _check_flags(self):
        if self.rom.boot_block_touched and not self.rom.allow_boot_block:
            raise BootBlockTouched("boot block 0x0000-0x7FFF erased/programmed: "
                                   + "; ".join(d for t, k, d in self.rom.events if k == "BOOT_BLOCK_TOUCHED"))

    def run_for(self, s): self.advance_to(self.now() + s)

    # ------------------------------------------------------------------ CAN
    def send(self, arb_id, data):
        """Put one frame on bus 0; it completes (is offered to the EPS) one frame time after the bus is free."""
        if len(data) > 8: raise ValueError("CAN frame data > 8 bytes")
        t_end = max(self.now(), self._bus_free) + frame_time(len(data))
        self._bus_free = t_end
        self.rx_log.append((t_end, arb_id, bytes(data)))
        tv = int(round((t_end - self._t_base) * F))
        self.b.m.can[0].inject_rx([(tv, arb_id, arb_id > 0x7FF, False, bytes(data))])

    def transport(self, rx_ids=(UDS_RESP,)):
        return Transport(self, rx_ids)

    # ------------------------------------------------------------------ dumps
    def code_flash(self): return bytes(self.rom.data)

    def data_flash(self):
        self._sync_eep_out(); return bytes(self.eep)

    def dump_code_flash(self, path):
        open(path, "wb").write(self.code_flash()); return path

    def dump_data_flash(self, path):
        open(path, "wb").write(self.data_flash()); return path

    save_image = dump_code_flash         # 384 KiB, usable as replay.py --img

    def ram(self, a, n):
        return bytes(self.b.cpu.read(a + k, 1) for k in range(n))

    # ------------------------------------------------------------------ EMU stub driver
    def _stub_call(self, fn):
        rd = lambda a: self.b.cpu.read(a, 4)
        addr, ln, ptr = rd(PARAM + 8), rd(PARAM + 0xC), rd(PARAM + 0x10)
        self.stub_calls.append((round(self.now(), 6), fn, addr, ln))
        try:
            if fn == "erase":
                a = addr; end = addr + ln
                done = []
                while a < end:
                    blk = flash_model.RomFlash.block_of(a)
                    if blk is None: raise FlashModelError(f"stub erase outside the flash: {a:#x}")
                    if blk[0] != a or blk[0] + blk[1] > end:
                        raise FlashModelError(f"stub erase {addr:#x}+{ln:#x} does not cover whole erase blocks (block "
                                              f"{blk[0]:#x}+{blk[1]:#x}); a real driver must decide what to do, the stub refuses")
                    self.rom.begin("erase", blk[0]); self.rom.finish_erase(blk[0]); done.append(blk[0])
                    a = blk[0] + blk[1]
                self.rom.event("stub_erase", f"{addr:#x}+{ln:#x} -> blocks {[hex(x) for x in done]}")
            elif fn == "write":
                if ln != 0x100 or addr % 0x100: raise FlashModelError(f"stub write {addr:#x}+{ln:#x}: not one page")
                data = bytes(self.b.cpu.read(ptr + k, 1) for k in range(0x100))
                if self.stub_corrupt: data = bytes([data[0] ^ 0xFF]) + data[1:]
                self.rom.begin("program", addr); self.rom.finish_program(addr, data)
        except FlashModelError as e:
            raise FlashEmuError(f"FLASH (stub driver {fn}): {e}")
        self._check_flags()
        self.b.cpu.write(PARAM + 4, 2, 0)            # error code 0 = ok
        self.b.cpu.s.r[0] = 0


# Stub driver entry points (offsets from 0xFFF80000), see stub_driver.py
STUB_TRAPS = {0x40: "init", 0x48: "deinit", 0x50: "erase", 0x58: "write"}


# ====================================================================================================== smoke client
def image_secrets(h):
    """Security-access key and download cipher of the image the harness runs, read from that image at run time."""
    if FLASH_TOOLS not in sys.path: sys.path.insert(0, FLASH_TOOLS)
    import image_secrets as I
    return I.ImageSecrets(h.code_flash())


class IsoTp:
    """Minimal ISO-TP (ISO 15765-2) client over a Transport: SF/FF/CF/FC, padding 0x00 to 8 bytes."""
    def __init__(self, tp, tx=UDS_REQ, rx=UDS_RESP, pad=0x00):
        self.tp, self.tx, self.rx, self.pad = tp, tx, rx, pad
        self.trace = []

    def _send(self, b):
        b = bytes(b).ljust(8, bytes([self.pad])); self.trace.append((self.tp.now(), ">", b.hex())); self.tp.send(self.tx, b)

    def _recv(self, timeout):
        r = self.tp.recv(timeout)
        while r is not None and r[0] != self.rx: r = self.tp.recv(timeout)
        if r is not None: self.trace.append((self.tp.now(), "<", r[1].hex()))
        return r

    def send(self, payload, fc_timeout=1.0):
        n = len(payload)
        if n <= 7:
            self._send(bytes([n]) + payload); return True
        self._send(bytes([0x10 | (n >> 8), n & 0xFF]) + payload[:6])
        r = self._recv(fc_timeout)
        if r is None or r[1][0] >> 4 != 3: raise HarnessStop(f"no flow control (got {r})")
        if r[1][0] & 0xF != 0: raise HarnessStop(f"flow control status {r[1][0]:#x}")
        bs, st = r[1][1], r[1][2]
        st_s = st / 1000 if st <= 0x7F else (st - 0xF0) / 1e4 if 0xF1 <= st <= 0xF9 else 0.127
        pos, sn, blk = 6, 1, 0
        while pos < n:
            self._send(bytes([0x20 | sn]) + payload[pos:pos + 7]); pos += 7; sn = (sn + 1) & 0xF; blk += 1
            if bs and blk == bs and pos < n:
                r = self._recv(fc_timeout)
                if r is None or r[1][0] >> 4 != 3: raise HarnessStop("no flow control")
                blk = 0
            if st_s and pos < n: self.tp.sleep(st_s)
        return True

    def recv(self, timeout=1.0):
        r = self._recv(timeout)
        if r is None: return None
        d = r[1]; t = d[0] >> 4
        if t == 0: return d[1:1 + (d[0] & 0xF)]
        if t != 1: return ("unexpected", d)
        n = ((d[0] & 0xF) << 8) | d[1]; out = bytearray(d[2:8])
        self._send(b"\x30\x00\x00")
        sn = 1
        while len(out) < n:
            r = self._recv(1.0)
            if r is None: raise HarnessStop("consecutive frame timeout")
            if r[1][0] != 0x20 | sn: raise HarnessStop(f"CF sequence {r[1][0]:#x} != {0x20 | sn:#x}")
            out += r[1][1:8]; sn = (sn + 1) & 0xF
        return bytes(out[:n])

    def request(self, payload, timeout=1.0, pending_max=30.0):
        """Send a UDS request, return the final response (handles 7F xx 78)."""
        self.send(bytes(payload))
        t_end = self.tp.now() + pending_max
        while True:
            r = self.recv(timeout)
            if r is None: return None
            if len(r) >= 3 and r[0] == 0x7F and r[2] == 0x78:
                if self.tp.now() > t_end: raise HarnessStop("response pending too long")
                timeout = 5.5; continue
            return r


def _show(tag, req, rsp):
    print(f"  {tag:34s} {bytes(req).hex(' '):40s} -> {rsp.hex(' ') if isinstance(rsp, (bytes, bytearray)) else rsp}", flush=True)


def unlock(uds, sk):
    r = uds.request(b"\x27\x01"); _show("27 01 (seed)", b"\x27\x01", r)
    if not r or r[0] != 0x67: raise HarnessStop(f"no seed: {r}")
    key = sk.key(bytes(r[2:5]))
    r2 = uds.request(b"\x27\x02" + key); _show(f"27 02 (key {key.hex()})", b"\x27\x02" + key, r2)
    if r2 != b"\x67\x02": raise HarnessStop(f"key rejected: {r2}")


def enter_via_window(h, tp, period=1e-3, max_s=3.0):
    """Power-cycle and keep sending 02 10 02 on 0x730 until the boot answers in its start-up window."""
    h.power_cycle(why="enter boot via start-up window")
    t0 = h.now()
    while h.now() - t0 < max_s:
        tp.send(UDS_REQ, bytes.fromhex("0210020000000000"))
        r = tp.recv(period)
        if r is not None:
            return r, h.now() - t0
    return None, h.now() - t0


def smoke(a):
    h = FlashHarness(a.img, a.sram, a.eeprom, verbose=a.verbose)
    sk = image_secrets(h)
    tp = h.transport()
    uds = IsoTp(tp)
    print("== 1. application running, 10 02 through the application", flush=True)
    h.run_for(1.5)
    app_ids = collections.Counter(i for t, i, d in h.tx_log)
    print(f"  t={h.now():.3f}s app TX ids: {sorted((hex(k), v) for k, v in app_ids.items())}")
    r = uds.request(b"\x22\xF1\x88"); _show("22 F188 (app)", b"\x22\xF1\x88", r)
    t_req = h.now()
    r = uds.request(b"\x10\x02", timeout=2.0); _show("10 02 (via app)", b"\x10\x02", r)
    print(f"  answered {h.now() - t_req:.3f}s after the request; events: "
          f"{[e for e in h.events if e[1] in ('reset', 'WDT_RESET', 'power_on')][-3:]}")
    r = uds.request(b"\x22\xD1\x00"); _show("22 D100 (active session)", b"\x22\xD1\x00", r)
    unlock(uds, sk)
    r = uds.request(b"\x3E\x00"); _show("3E 00", b"\x3E\x00", r)
    r = uds.request(b"\x22\xF1\x88"); _show("22 F188 (boot)", b"\x22\xF1\x88", r)
    print("== 2. start-up window after reset", flush=True)
    r, dt = enter_via_window(h, tp)
    print(f"  boot answered {r[1].hex(' ') if r else None} {dt * 1e3:.2f} ms after power-on", flush=True)
    unlock(uds, sk)
    r = uds.request(b"\x3E\x00"); _show("3E 00", b"\x3E\x00", r)
    print("== 3. 11 01 -> application again", flush=True)
    r = uds.request(b"\x11\x01"); _show("11 01", b"\x11\x01", r)
    n0 = len(h.tx_log); h.run_for(1.0)
    ids = collections.Counter(i for t, i, d in h.tx_log[n0:])
    print(f"  after reset: TX ids {sorted((hex(k), v) for k, v in ids.items())}")
    print("events:"); [print("  ", e) for e in h.events]
    return h


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("smoke", "stub-demo"))
    ap.add_argument("--img", default=None, help="default $SH2A_IMAGE"); ap.add_argument("--sram", default=None, help="default $SH2A_SRAM_DUMP")
    ap.add_argument("--eeprom", default=None, help="default $SH2A_EEPROM"); ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--out", default=None, help="stub-demo: directory for dumps")
    a = ap.parse_args()
    t0 = time.time()
    if a.cmd == "smoke": smoke(a)
    else:
        import stub_demo
        stub_demo.main(a)
    print(f"wall {time.time() - t0:.1f}s")
