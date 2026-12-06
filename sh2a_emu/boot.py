"""Boot an EPS image from the reset vector on the strict C core with the SH72A0 peripheral
models in periph.py, servicing timers/interrupts in virtual time.

Usage: python3 boot.py [--target mazda-cx5] [--img PATH] [--sram-init PATH] [--no-spi-master] [--steps N] [--ms T]
The run stops on: a strict stop (unmodeled register/behaviour), a stall (unchanged poll), a core fault, the step or
virtual-time budget, or SLEEP into a non-CPU-sleep power mode.
"""
import os, sys, struct, time, argparse, collections
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sh2a, periph

H = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(H, "..", "..", ".."))
import paths
IMG_OVERLAY = None      # default image: env SH2A_IMAGE (resolved in main)
TARGETS = ("generic", "mazda-cx5")
FLASH_SIZE = 0x80000
RAM_BASE, RAM_SIZE = 0xFFF80000, 0x10000
MAZDA_FLASH_SIZE, MAZDA_SRAM_DATA_SIZE = 0x60000, 0xC000
MAZDA_SBI0_RX_OFFSET = 0xA826  # DMA4 destination relative to RAM_BASE
MAZDA_SBI0_FRAME_WORDS = 13    # DMA4 transfers 0x1A bytes in 16-bit units
MAZDA_SCI1_RX_OFFSET = 0xA8C9
MAZDA_SCI1_REPLY_BYTES = 37
MAZDA_SENSOR_SUPPLY_RAW = round(5.0 / 6.1 * 65536)


def load_names():
    names = {}
    p = os.environ.get("SH2A_NAMES")
    if not p or not os.path.exists(p): return names
    for line in open(p, errors="replace"):
        q = line.split()
        if len(q) >= 2 and q[-1].startswith("0x"): names[int(q[-1], 16)] = " ".join(q[:-1])
    return names


class Boot:
    def __init__(self, img_path=None, stops=(), watch=(), spi_master=None, *, target="generic",
                 sram_path=None, sci1_snapshot=False):
        if target not in TARGETS:
            raise ValueError(f"unknown boot target: {target}")
        mazda = target == "mazda-cx5"
        img_path = img_path or paths.env_path("SH2A_IMAGE", "your flash image (<= 0x80000 bytes)")
        img = Path(img_path).expanduser().read_bytes()
        if mazda:
            if len(img) != MAZDA_FLASH_SIZE:
                raise ValueError(f"Mazda CX-5 flash dump must be 384 KiB, got {len(img)} bytes")
            pc, sp = struct.unpack_from(">II", img)
            valid_pc = 8 <= pc < len(img) and pc % 2 == 0
            valid_sp = RAM_BASE < sp <= RAM_BASE + RAM_SIZE and sp % 4 == 0
            if not (valid_pc and valid_sp):
                raise ValueError(f"invalid Mazda CX-5 reset vectors (PC={pc:#x}, SP={sp:#x})")
            self.img = img
        else:
            self.img = img[:FLASH_SIZE].ljust(FLASH_SIZE, b"\xff")

        ram = b""
        if sram_path is not None:
            ram = Path(sram_path).expanduser().read_bytes()
            if mazda:
                if len(ram) not in (MAZDA_SRAM_DATA_SIZE, RAM_SIZE):
                    raise ValueError(f"Mazda CX-5 SRAM dump must be 48 or 64 KiB, got {len(ram)} bytes")
                # The captured bytes above the reset stack are a repeated word.
                ram = ram[:MAZDA_SRAM_DATA_SIZE]
            elif len(ram) != RAM_SIZE:
                raise ValueError(f"SRAM dump must be 64 KiB, got {len(ram)} bytes")

        if spi_master is None:
            spi_master = mazda
        if sci1_snapshot and (not mazda or not ram or not periph.C_PERIPH):
            raise ValueError("SCI1 snapshot replay requires the Mazda CX-5 target, an SRAM dump and the C peripheral backend")
        frame = None
        if mazda and spi_master:
            size = MAZDA_SBI0_FRAME_WORDS
            # Keep a copy for the peer. Firmware initialization clears the receive buffer in CPU RAM.
            frame = struct.unpack_from(f">{size}H", ram, MAZDA_SBI0_RX_OFFSET) if ram else (0,) * size

        c = self.cpu = sh2a.CPU(flat=False, exceptions=True)
        c.add_region(0, self.img, readonly=True)
        self.ram = c.add_region(RAM_BASE, ram, size=RAM_SIZE)
        self.m = periph.Machine(c, load_names(), spi_master=spi_master,
                               sbi0_frame=frame, sbi0_ready_bit=2 if mazda else 1)
        if mazda and periph.C_PERIPH:
            # Sample the resolver interrupt conversion at its own conversion end. Without this about one sample
            # in twenty lands on the wrong excitation half and the firmware's angle snaps for one pass.
            periph._L.pm_tjb_adcsync(self.m._p, 1)
            if not os.environ.get("SH2A_ADC_LIVE"):
                # Sensor supply monitor (0x30528: AD1DR17 x 0x61A >> 16, 1/256 V, 6.1 V full scale). The firmware
                # faults outside 4.70..5.30 V (0x1459E), so mid-scale (3.05 V) is not a usable default.
                periph._L.pm_adc_live(self.m._p, 1, 17, MAZDA_SENSOR_SUPPLY_RAW & 0xFFF0)
        if sci1_snapshot:
            end = MAZDA_SCI1_RX_OFFSET + MAZDA_SCI1_REPLY_BYTES
            self.m.set_sci_reply(1, ram[MAZDA_SCI1_RX_OFFSET:end])
        elif mazda and periph.C_PERIPH:
            # SCI1 is a clock-synchronous master (0x37614/0x37680, a RAM monitor port). The MCU supplies the
            # clock, so a receive completes with nothing connected; an idle RXD line reads as 0xFF.
            self.m.set_sci_reply(1, b"\xff" * MAZDA_SCI1_REPLY_BYTES)
        c.s.pc, c.s.r[15] = struct.unpack_from(">II", self.img)         # §6.2 reset: PC = @H'0, SP = @H'4
        c.s.sr = 0xF0; c.s.vbr = 0                                      # Table 2.2: SR.I = 1111, VBR = 0
        self.stops = sorted(set(stops))                                 # PCs to count (hit counter + timestamps)
        self.hits = collections.defaultdict(list)
        self.events = []
        self.reason = None

    def ram32(self, a): return self.cpu.read(a, 4)

    def run(self, max_steps=50_000_000, max_sys=None, on_stop=None, quiet=False):
        if getattr(self.m, "c_periph", False): return self._run_c(max_steps, max_sys, on_stop)
        c, m = self.cpu, self.m
        stops = self.stops
        c.stops(stops)
        end_steps = c.s.steps + max_steps
        m.max_sys = max_sys
        while True:
            try:
                m.sync()
                m.reschedule()
            except periph.StrictStop as e:
                self.reason = f"STRICT: {e} (pc={c.s.pc:#x})"; break
            st = c.run(max(1, end_steps - c.s.steps))
            name = c.status_name
            if name == "cycle_limit":
                if max_sys is not None and m.now() >= max_sys:
                    self.reason = "virtual-time budget reached"; break
                continue
            if name == "irq_accepted":
                info = c.irq_info(); m.on_irq_accepted(info[1]); continue
            if name == "stop_pc":
                pc = c.s.pc
                self.hits[pc].append(m.now())
                if on_stop and on_stop(self, pc) is False:
                    self.reason = f"stop at {pc:#x}"; break
                # step over the stop PC
                c.stops([]); c.cycle_limit(0)
                st2 = c.step()
                c.stops(stops)
                if c.status_name not in ("ok",):
                    if c.status_name == "sleep": continue
                    self.reason = f"core stop while stepping over {pc:#x}: {c.status_name} {c.msg}"; break
                continue
            if name == "sleep":
                if getattr(m.fcu, "fentry", 0) & 1:      # FLASH: §24.9.2 (7) no SLEEP while the ROM is in P/E mode
                    self.reason = f"STRICT: FLASH: SLEEP at {c.s.pc - 2:#x} while FENTRY0=1 (§24.9.2 (7))"; break
                slcr0 = m._reg_read(0xFF46E840) if 0xFF46E840 in m.regdb else 0
                if slcr0 & 0x8000:
                    self.reason = (f"SLEEP at {c.s.pc - 2:#x} with SLCR0.SSBY=1 -> standby/power-down mode (§5.5.1.2-4) "
                                   "not modeled"); break
                continue
            if name == "sleep_idle":
                self.reason = f"CPU sleep with no pending event source (pc={c.s.pc:#x})"; break
            if name == "maxsteps":
                self.reason = "step budget reached"; break
            if name == "hoststop":
                self.reason = m.stop_reason or "host stop"; break
            self.reason = f"core: {name} {c.msg} {m.stop_reason or ''}"; break
        return self.reason

    def _run_c(self, max_steps, max_sys, on_stop):
        """SPEED: the loop above with sync / reschedule / cycle-limit / interrupt-acceptance handled inside
        periph_core.c pm_run (same order of operations); returns to Python only for the cases below."""
        c, m = self.cpu, self.m
        stops = self.stops
        c.stops(stops)
        end_steps = c.s.steps + max_steps
        m.max_sys = max_sys
        while True:
            st = m.pm_run(end_steps)
            if st == periph.PM_ST_STRICT:
                e = m._c_err(); self.reason = f"STRICT: {e[1] if e else '?'} (pc={c.s.pc:#x})"; break
            if st == periph.PM_ST_WDT:
                try:
                    m.wdt.advance(m.now())
                except periph.StrictStop as e:
                    self.reason = f"STRICT: {e} (pc={c.s.pc:#x})"; break
                continue
            name = c.status_name
            if name == "cycle_limit":
                if max_sys is not None and m.now() >= max_sys:
                    self.reason = "virtual-time budget reached"; break
                continue
            if name == "irq_accepted":
                info = c.irq_info(); m.on_irq_accepted(info[1]); continue
            if name == "stop_pc":
                pc = c.s.pc
                self.hits[pc].append(m.now())
                if on_stop and on_stop(self, pc) is False:
                    self.reason = f"stop at {pc:#x}"; break
                c.stops([]); c.cycle_limit(0)
                st2 = c.step()
                c.stops(stops)
                m._post_run()
                if c.status_name not in ("ok",):
                    if c.status_name == "sleep": continue
                    self.reason = f"core stop while stepping over {pc:#x}: {c.status_name} {c.msg}"; break
                continue
            if name == "sleep":
                if getattr(m.fcu, "fentry", 0) & 1:      # FLASH: §24.9.2 (7) no SLEEP while the ROM is in P/E mode
                    self.reason = f"STRICT: FLASH: SLEEP at {c.s.pc - 2:#x} while FENTRY0=1 (§24.9.2 (7))"; break
                slcr0 = m._reg_read(0xFF46E840) if 0xFF46E840 in m.regdb else 0
                if slcr0 & 0x8000:
                    self.reason = (f"SLEEP at {c.s.pc - 2:#x} with SLCR0.SSBY=1 -> standby/power-down mode (§5.5.1.2-4) "
                                   "not modeled"); break
                continue
            if name == "sleep_idle":
                self.reason = f"CPU sleep with no pending event source (pc={c.s.pc:#x})"; break
            if name == "maxsteps":
                self.reason = "step budget reached"; break
            if name == "hoststop":
                self.reason = m.stop_reason or "host stop"; break
            self.reason = f"core: {name} {c.msg} {m.stop_reason or ''}"; break
        return self.reason

    def report(self, top=60):
        c, m = self.cpu, self.m
        print(f"stop: {self.reason}")
        print(f"pc={c.s.pc:#x} steps={c.s.steps} cycles={c.s.cycles} sys_ticks={m.now()} "
              f"t={m.now() / periph.F_SYS * 1e3:.3f} ms sp={c.s.r[15]:#x} vbr={c.s.vbr:#x} sr={c.s.sr:#x} bn={c.bn()}")
        for st, pc, s in m.notes: print(f"  note step {st} pc {pc:#x}: {s}")
        print("interrupts accepted:", dict(m.intc.accepted))
        print("last peripheral accesses:")
        for st, pc, rw, a, n, v in list(m.log)[-25:]:
            print(f"  step {st:10d} pc {pc:#07x} {rw}{n} {a:#010x} {m.rname(a):12s} {v:#x}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--img", default=None)
    ap.add_argument("--target", choices=TARGETS, default="generic", help="select the flash and SRAM dump layout")
    ap.add_argument("--sram-init", metavar="PATH", help="seed CPU RAM from a dump before executing the reset vector")
    ap.add_argument("--steps", type=int, default=50_000_000)
    ap.add_argument("--ms", type=float, default=None)
    ap.add_argument("--regs", action="store_true", help="list peripheral registers touched")
    ap.add_argument("--spi-master", action=argparse.BooleanOptionalAction,
                    help="enable the placeholder external SPI master on SBI0 (default for mazda-cx5)")
    ap.add_argument("--companion", action=argparse.BooleanOptionalAction, default=True,
                    help="mazda-cx5: model the companion IC question/answer link on SBI0 (default on)")
    ap.add_argument("--eeprom", help="real EEPROM data-MAT dump (32 KiB, H'80100000-H'80107FFF)")
    ap.add_argument("--eeprom-ff", action="store_true", help="EXPERIMENTAL: erased EEPROM bytes read as H'FF instead of a strict stop")
    a = ap.parse_args()
    if a.eeprom_ff: periph.EEPROM_ERASED_READ = 0xFF
    if a.eeprom:
        periph.EEPROM_IMAGE = open(os.path.expanduser(a.eeprom), "rb").read(); periph.EEPROM_ERASED_READ = 0xFF
    try:
        mk = lambda: Boot(a.img, spi_master=a.spi_master, target=a.target, sram_path=a.sram_init)
        b = mk()
        if a.companion and a.target == "mazda-cx5" and b.m.sbi[0].master is not None and periph.C_PERIPH:
            import mazda_companion
            mazda_companion.install(b, mk)
    except (OSError, ValueError, RuntimeError) as e:
        ap.error(str(e))
    t0 = time.time()
    b.run(a.steps, None if a.ms is None else int(a.ms * 1e-3 * periph.F_SYS))
    dt = time.time() - t0
    b.report()
    print(f"wall {dt:.2f}s  steps/s {b.cpu.s.steps / max(dt, 1e-9):,.0f}  emulated/wall {b.m.now() / periph.F_SYS / max(dt, 1e-9):.4f}")
    if a.regs:
        m = b.m
        for addr, (st, pc, rw, n, v) in sorted(m.first.items(), key=lambda kv: kv[1][0]):
            print(f"  step {st:10d} pc {pc:#07x} {rw}{n} {addr:#010x} {m.rname(addr):14s} R{m.count[(addr, 'R')]} W{m.count[(addr, 'W')]} first={v:#x}")
