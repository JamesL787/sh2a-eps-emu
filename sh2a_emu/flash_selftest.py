"""Self-test of the FCU ROM P/E model against Mazda's own code-flash routines.

The CCP kernel stored in the image at 0x9000-0x9BFB is genuine Mazda code for this exact
MCU. This test copies it to RAM 0xFFF86000 (where Mazda runs it) inside a running emulated EPS and calls its
flash_init / flash_erase_block / flash_put_byte / flash_flush directly (interrupts masked, as the kernel runs).
A faithful model must accept that sequence under the application's clocks (f(PBA) = 40 MHz, the kernel notifies
PBAN = H'28) and must refuse the same code under the boot block's clocks (f(PBA) = 10 MHz) and every misuse below.

    python3 sh2a_emu/flash_selftest.py          # needs SH2A_IMAGE, SH2A_SRAM_DUMP, SH2A_EEPROM
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mazda_flash_harness as M

RAMK, SENT = 0xFFF86000, 0xFFF88F00
FLASH_INIT, ENTER_PE, FLUSH, PUT_BYTE, ERASE = 0xFFF869E8, 0xFFF868F6, 0xFFF86A18, 0xFFF86ADE, 0xFFF86B40


class Kernel:
    def __init__(self, t_start, **kw):
        h = self.h = M.FlashHarness(**kw)
        h.run_for(t_start)
        while h.b.m.fcu.busy_until is not None: h.run_for(1e-4)    # do not FRESET over an app data-flash write
        b, c = h.b, h.b.cpu
        self.img = h.code_flash()
        for k in range(0, 0xBFC, 2): c.write(RAMK + k, 2, int.from_bytes(self.img[0x9000 + k:0x9002 + k], "big"))
        c.write(SENT, 2, 0xAFFE); c.write(SENT + 2, 2, 0x0009)     # bra . ; nop  (return sentinel)
        b.stops = sorted(set(b.stops) | {SENT})

    def call(self, fn, *args, budget=3.0):
        h, b, c = self.h, self.h.b, self.h.b.cpu
        c.s.sr = c.s.sr | 0xF0
        for i, a in enumerate(args): c.s.r[4 + i] = a
        c.s.pr, c.s.pc, c.s.r[15] = SENT, fn, 0xFFF8BF00
        done = []
        def st(bb, pc):
            if pc == SENT: done.append(1); return False
            return h._on_stop(bb, pc)
        r = b.run(10**12, int(round((h.now() + budget - h._t_base) * M.F)), on_stop=st)
        h._check_flags()
        if not done: raise M.FlashEmuError(r)
        return c.s.r[0]


def expect_error(name, fn):
    try:
        fn()
    except (M.HarnessStop, SystemExit) as e:
        print(f"  ok   {name}: refused: {str(e)[:160]}"); return True
    print(f"  FAIL {name}: accepted"); return False


def main():
    ok = True
    print("== Mazda CCP kernel under the application's clocks (t = 1 s)")
    k = Kernel(1.0)
    print(f"  f(PBA) = {M.F / k.h.b.m.clock.pba_div / 1e6:g} MHz")
    k.call(FLASH_INIT)
    r = k.call(ERASE, 0xA000); print(f"  flash_erase_block(0xA000) -> {r}")
    for a in range(0xA000, 0xA100): k.call(PUT_BYTE, a, k.img[a])
    r = k.call(FLUSH); print(f"  flash_flush -> {r}")
    fl = k.h.code_flash()
    good = r == 1 and fl[0xA000:0xA100] == k.img[0xA000:0xA100] and set(fl[0xA100:0xC000]) == {0xFF}
    print(f"  page reprogrammed, rest of block erased: {good}")
    for e in k.h.rom.events: print("    ", e)
    ok &= good
    print("== misuse must be refused")
    k2 = Kernel(1.0); k2.call(FLASH_INIT)
    ok &= expect_error("program without erase (initial content)", lambda: [k2.call(PUT_BYTE, a, 0) for a in range(0xA000, 0xA100)])
    k3 = Kernel(1.0); k3.call(FLASH_INIT); k3.call(ERASE, 0xA000)
    def twice():
        for rep in range(2):
            for a in range(0xA000, 0xA100): k3.call(PUT_BYTE, a, 0)
    ok &= expect_error("program the same page twice", twice)
    k4 = Kernel(1.0); k4.call(FLASH_INIT); k4.call(ENTER_PE)
    ok &= expect_error("instruction fetch from ROM in P/E mode", lambda: k4.call(0x30C36))
    k5 = Kernel(1.0); k5.call(FLASH_INIT)
    ok &= expect_error("erase inside the boot block 0x0-0x7FFF", lambda: k5.call(ERASE, 0x6000))
    k6 = Kernel(0.01); k6.call(FLASH_INIT)
    ok &= expect_error("kernel PBAN=0x28 under the boot's f(PBA)=10 MHz", lambda: k6.call(ERASE, 0xA000))
    print("PASS" if ok else "FAIL")
    return ok


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
