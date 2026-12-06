"""Mazda EPS board models for sh2a_emu (harness side; sh2a_emu/periph.py untouched). 12-05.
install(m, car_sram) replaces two Clarity placeholders that raise Mazda hardware DTCs:

1. AD1 ch4/ch5 = excited sensor pair (DTCs 0x1c08c / 0x1c0a0, FUN_1463A windows).
   AD1ICEN0 = 0x10 -> ch4 is an AD1 *interrupt conversion* channel (not modeled by periph: never converted, reads 0);
   ch5 is in the scan. The AD1 scan-end ISR 0x3D65E samples by PGR bit 10 = TIOC0A (MTU0 output = excitation
   carrier) and DMA1 copies AD1DR4/5 into 0xFFF8A5A8/AA or 0xFFF8A5AC/AE (struct 0xFFF8A578 +0x30..0x36). The car
   SRAM holds one sample per phase: ch4 0x4EC0 / 0xB080, ch5 0x4440 / 0xBC40 (complementary). Model: ch4/ch5 =
   car value for the current TIOC0A level (level 0 -> A5A8/A5AA slot, verified: struct +0..+0xE then matches the
   car), ch4 converted with every AD1 scan (timing approximation of the interrupt conversion).
   AD0 ch0-5 = car standstill values (see CAR_AD0).
2. SBI0 SPI partner frame (DTC 0x1c168, error counter 0xFFF8A822). The firmware (0x5CC2C) sums the low bytes of the
   13 received words at 0xFFF8A826 and needs 0xFF; the Clarity placeholder replays a 28-word Clarity frame. Model:
   13 words from the car SRAM buffer 0xFFF8A826 with the last word set so the sum is 0xFF (the dump caught a frame
   mid-transfer: its sum is 0x82)."""
import math, os
import periph

CAR_AD1 = {4: (0x4EC0, 0xB080), 5: (0x4440, 0xBC40)}     # (TIOC0A=0 sample, TIOC0A=1 sample), car SRAM 0xFFF8A5A8..AE
# AD0 ch3/4/5 from the car's live DMA buffers (DMA3 AD0DR3.. -> 0xFFF8A60C: ch3 0x0050 / ch4 0x6580 interleaved;
# ch5 0x0040 copied to 0xFFF8A7FA..; all-channel table 0xFFF84C88 agrees). ch3/ch5 are cross-checked against the SPI
# partner's own reading (0x1c550 / 0x1c53c: RX value << 8 within +-0x1810 of the min/max of ch3/ch5, 0x5C1AC).
# ch0-2 = motor phase currents at standstill (DMA0 -> 0xFFF8A570: 0x0070 0x0140 0x0140); the Clarity motor model's
# mid-scale offsets fail the phase-sum check |i0 + i1 - i2| (getter 0x1438C, DTC 0x1c03c). LIMIT: constant = no
# current feedback when the firmware drives the motor (Mazda power stage / motor not modeled).
CAR_AD0 = {0: 0x0070, 1: 0x0140, 2: 0x0140, 3: 0x0050, 4: 0x6580, 5: 0x0040}
# AD1 static channels = car all-channel table 0xFFF84C88. ch17 -> 0xFFF8A600 (x0x61A>>16, routine 0x304B4) = third
# input of the phase-sum check 0x1438C: the Clarity default (~0xD1xx -> 0x4FF) sits in its 0x480..0x580 window and
# confirms DTC 0x1c03c; car 0x0040 -> 1.
CAR_AD1_STATIC = {16: 0x0040, 17: 0x0040, 24: 0x8500, 28: 0x55C0, 30: 0x6640, 31: 0x8540}
# ch17 = power-relay output voltage. FUN_30B20(on) drives PGR bit 11 (0xFF46400C) and sets 0xFFF8A85D bit 6; getter
# 0x145F8 (DTC 0x1c078) then needs A600 >= 0x280, the phase-sum check 0x1438C expects 0x480..0x580. The car dump was
# taken relay-off (A85D = 0x05) -> 0x0040. Relay on -> 0xCF60 (A600 = 0x4F0, mid-window). ASSUMPTION: battery level.
RELAY_ON_AD1_17 = 0xCF60
# ch16 = DC-link voltage (INFERENCE), 0xFFF8A5EE = raw x0x1E00>>16 (0x30508), 1/256 V (FUN_1463A normal window
# 0x800..0x1180 = 8..17.5 V). Power-up sequence of the power-stage manager FUN_34B0C (port log 12-05):
#   0x30900 pulses PC9 (on 5 ticks, off until tick 43, then on + 0xFFF8A85C bit 12);
#   discharge test, sub-state 0xFFF8B0B2: state 1 PG12+PD7 on (0x30782(1)), state 2 both off; in EACH FUN_12932 must
#     see A5EE <= 0x580 for 12 consecutive calls (> for 1250 calls -> fault byte 4 bit 2, code 0x52) -> state 3;
#   FUN_307D8(on) holds PC9 on and sets A85C bit 13; then FUN_129CC needs > 0x400 and steady FUN_12AA0 > 0x700
#     (<= for 500 calls -> fault byte 4 bit 7, 0x57). 0x52/0x57 are direct sets (0x12402, no DTC record) -> 5C12.
# Reading: PC9 = precharge switch (on through both discharge states, so it must charge slowly: state 2 needs <= 5.5 V
# for 48 ms -> tau >= 84 ms), PG12 = active discharge (dominates). Model: PG12 on -> toward 0 (LINK_DIS_TAU_S);
# else PC9 on -> toward LINK_V (LINK_TAU_S); else slow leak (LINK_LEAK_TAU_S). Taus are placeholders. Evidence
# against simpler models: constant 12.6 V -> stuck in state 1 (0x52 at 5.2 s); charge from PG11 -> stuck in state 2.
# Car (relay off, faulted dump): raw 0x0040.
LINK_V = 12.6; LINK_TAU_S = 0.150; LINK_DIS_TAU_S = 0.020; LINK_LEAK_TAU_S = 2.0
class LinkVoltage:
    def __init__(self, m): self.m = m; self.v = 0.0; self.t = None
    def raw(self, now):
        import math
        P = self.m.ports; pg = P.dr["G"] & P.pr["G"]; pc = P.dr["C"] & P.pr["C"]
        if (pg >> 12) & 1: tgt, tau = 0.0, LINK_DIS_TAU_S
        elif (pc >> 9) & 1: tgt, tau = LINK_V, LINK_TAU_S
        else: tgt, tau = 0.0, LINK_LEAK_TAU_S
        if self.t is not None: self.v += (tgt - self.v) * (1 - math.exp(-(now - self.t) / periph.F_SYS / tau))
        self.t = now
        return max(0x0040, min(0xFFC0, int(self.v * 256 * 65536 / 0x1E00)))
# ch3/ch5 = complementary TORQUE SENSOR main/sub (A5FC/A5FE, x0x500>>16), supplied from the relay rail (reads ~0 with
# the relay off). Relay on: getters 0x14122/0x142D0 need each in [cal 0x1D000 = 77, 0x500 - 77] and 0x1438C needs
# V3 + V5 = V17 +- cal 0x1D00C (114). Antisymmetric offset d (ch3 + d, ch5 - d) = driver torque: 0xFFF84284 =
# 156 * d / 0x400 and 0x240 STEER_TORQUE_SENSOR follows (perturbation 12-05; earlier read as motor terminals).
# Model: 50 % duty (V17/2 each, no torque). LIMIT: ignores the commanded PWM duty.
RELAY_ON_AD0_35 = 0x7E60
def relay_on(m): return (m.ports.dr["G"] >> 11) & (m.ports.pr["G"] >> 11) & 1
_installed = [False]
SPI_WORD_S = 16e-6; SPI_LEAD_S = 200e-6


def car_spi_frame(car):
    fr = [int.from_bytes(car[0xA826 + 2 * k:0xA828 + 2 * k], "big") for k in range(13)]
    fr[12] = (0xFF - sum(x & 0xFF for x in fr[:12])) & 0xFF
    return fr


# Q&A watchdog answer table ANS[q] = SIG(q) + T2[q] bytewise, where SIG(q) = sum of the 42 self-test fns (0x5B124 list,
# input = question word T1[q] = q*0x01010101, 0x5A000) and T2 = 0x5D65C. Taken from the MCU's own expected value
# (0xFFF84D84 after the compare at 0x5C846) for every q; car SRAM cross-check: q=1 exchange in progress shows
# RX 63 72 .. and expected .. 72 53 a8 (= ANS[1]); car RX buffer holds .. 09 52 82 (= ANS[11]).
ANS = [0x003027D8, 0x637253A8, 0xD6D1DBDC, 0x1B676026, 0xFF19F16F, 0xC2B6E9CD, 0x365D25B9, 0xFA3B1A5D,
       0x66271B3E, 0x4A0A84A4, 0x5E0EF188, 0x62095282, 0xC631C77D, 0x2920800B, 0x5D7D5D47]


class QAPartner:
    """Reactive SPI partner = question/answer watchdog (12-05). Frame = 13 words, byte = low byte of each word.
    RX (partner -> MCU, 0xFFF8A826.., parsed 0x5C6F8 / 0x5C72C / 0x5C776 / 0x5C7B4 / 0x5CC2C):
      b7 high nibble = question q (-> 0xFFF84D8B = Q&A index), must be the previous sampled q + 1 mod 15 (0x1c488,
      0x5C72C; the MCU samples every 4th frame), so the partner moves to the next question only once the MCU's TX
      echoes the current q in b3 high nibble (= answered);
      b7 low nibble == 0xF (0x1c49c); b3..b6 = ANS[q] (0x1c4b0, compared with the MCU's own SIG(q) + T2[q]);
      sum of the 13 bytes == 0xFF (0x1c168, error counter 0xFFF8A822).
    TX (MCU -> partner, built 0x5CB40.. at 0xFFF8A840): b3 high nibble = q echoed, b4..b7 = MCU answer, b12 = ~sum
    (not checked by this model). RX b10/b11 -> 0xFFF8A81C/D (0x5CD20) = the partner's own reading of the torque-sensor
    voltages (high byte), cross-checked vs AD0 ch3/ch5 (0x5C1AC, DTC 0x1c550/0x1c53c): follow the relay model.
    RX bytes 0-2 and 8-9 are not decoded yet: car SRAM values."""
    def __init__(self, m, car):
        self.m = m; self.ctr = 0; self.base = [w & 0xFF for w in car_spi_frame(car)]; self.frames = 0; self.answered = 0
    def frame(self, ms):
        s0 = self.m.sbi[0]; tx = [w & 0xFF for w in s0.tx_words[-13:]]; del s0.tx_words[:-64]
        if len(tx) == 13 and (tx[3] >> 4) == self.ctr: self.ctr = (self.ctr + 1) % 15; self.answered += 1
        q = self.ctr
        fr = list(self.base); fr[3:7] = list(ANS[q].to_bytes(4, "big")); fr[7] = (q << 4) | 0xF
        if relay_on(self.m): fr[10] = fr[11] = RELAY_ON_AD0_35 >> 8     # partner's own torque-sensor reading (rail level; no torque)
        fr[12] = (0xFF - sum(fr[:12])) & 0xFF
        ms["data"] = fr; self.frames += 1


def fix_pg2_fast_path(m):
    """Mazda SPI frame line = PG2 (mz_app moves the master's pg01 from ("G", 1) to ("G", 2)). periph Ports.fast_spec only
    adds the master's next frame-line event as the PGR cache expiry when ("G", 1) is dynamic, so with PG2 the cached
    PGR never expires until a PGR write: the wait-for-PG2 loop 0x5CDB6 (3 reads of 1 before an SPI transfer, called
    from 0x3C3E6) then spins forever -> WDT reset (seen at 1.66 s once the EPS left state 7). Instance-level fix."""
    orig = m.ports.fast_spec
    def fs(a, n, r):
        res = orig(a, n, r)
        if res and ("G", 2) in m.ports.dynamic and m.ports.by_addr[a] == ("G", "r"):
            t = m.sbi[0]._master_next()
            if t is not None: res = ("const", r, min(res[2], t) if res[2] else t)
        return res
    m.ports.fast_spec = fs


def install(m, car, adc=True, spi=True, plant=None):
    fix_pg2_fast_path(m)
    if adc:
        link = LinkVoltage(m)
        # ch3/ch5 = torque sensor. Driver torque comes from `plant` (mz_plant, PLANT=1 in mz_drive). Without a plant:
        # TQ_OFS=<raw> static torque offset; HANDS=<raw> +- 2 Hz wobble (old stand-in). The stock hands-off detector
        # (FUN_4A79C -> 0xFFF85C14 -> SM 6->3, BLOCK 2) watches the driver-torque word 0xFFF84284 (5-sample ring of ch3/ch5,
        # 0x28E76 -> 0xFFF8A7FA..) through 0xFFF8500A; equal static ch3/ch5 = "no hands". A +-HANDS antisymmetric 2 Hz
        # wobble (sum kept, so the phase-sum check holds) keeps it on; 256 proven to 10 s. No motor plant behind it.
        hands = float(os.environ.get("HANDS", "0")); tq_ofs = int(os.environ.get("TQ_OFS", "0"), 0)
        def ad0(ch, now):
            if ch in (3, 5) and relay_on(m):
                d = int(hands * math.sin(2 * math.pi * 2.0 * now / periph.F_SYS)) + tq_ofs
                if plant is not None: d += plant.torque_raw_offset(now)
                d = max(-RELAY_ON_AD0_35, min(0xFFC0 - RELAY_ON_AD0_35, d))
                return RELAY_ON_AD0_35 + (d if ch == 3 else -d)
            return CAR_AD0.get(ch)
        m.adcs[0].value_fn = ad0
        def ad1(ch, now):
            if ch in CAR_AD1:
                if plant is not None: return plant.resolver_pair(now)[ch - 4][m.mtu.tioc0a()]
                return CAR_AD1[ch][m.mtu.tioc0a()]
            if ch == 17 and relay_on(m): return RELAY_ON_AD1_17
            if ch == 16: return link.raw(now)
            return CAR_AD1_STATIC.get(ch)
        m.adcs[1].value_fn = ad1
        if not _installed[0]:
            _adv = periph.ADC.advance
            def adv(self, now):
                fire = self.unit == 1 and self.active_until is not None and now >= self.active_until
                _adv(self, now)
                if fire and self.value_fn is not None: self.data[4] = self._value(4)
            periph.ADC.advance = adv; _installed[0] = True
    if spi and m.sbi[0].master is not None:
        # Word time: the Clarity placeholder clocks a word every 2 us (13-word frame ~26 us). The Mazda start routine
        # 0x5CDA0 enables SBI0 (0x5CDF6) and only then sets busy 0xFFF8A8EE (0x5CE04); a ~100 us preemption in between
        # let the whole frame + DMA4-complete ISR (busy clear 0x5CF24) finish first -> busy stuck -> 0x5CE32 spins ->
        # WDT reset (1.67 s). 16 us/word = 16-bit frames at 1 Mbit/s (placeholder, real SPI clock unknown).
        # Lead (frame line PG2 high -> first word): the start routine enables SBI0 after 3 reads of PG2 = 1; with the
        # placeholder 50 us lead a preemption there let words clock before the enable -> frame received shifted by 2
        # words (0xFFF84D8E = RX b2 read 0x1F = b0) -> 0x1c4c4..0x1c514 + 0x1c488 at 1.25 s. 200 us (placeholder).
        m.sbi[0].master["word"] = int(SPI_WORD_S * periph.F_SYS); m.sbi[0].master["lead"] = int(SPI_LEAD_S * periph.F_SYS)
        # Hold the first word of a frame until the MCU has enabled the slave (frame line stays high meanwhile). The
        # placeholder's frame grid free-runs at 1 ms while the MCU starts a transfer from a 4 ms task; a late start
        # (1.253 s) enabled SBI0 after word 0 -> frame shifted by one word -> 0x1c4c4/0x1c4d8/0x1c500 + 0x1c488. The
        # real partner's sync is unknown; this keeps every MCU transfer frame-aligned.
        s0 = m.sbi[0]; _sbi_adv = s0.advance
        def sbi_adv(now):
            ms = s0.master
            if ms["phase"] == "active" and ms["k"] == 0 and not (s0.cr0 & 0x40) and s0._master_next() <= now:
                ms["frame_start"] = now - ms["lead"] + ms["word"]
            _sbi_adv(now)
        s0.advance = sbi_adv
        m.sbi[0].master["data"] = car_spi_frame(car)
        qa = QAPartner(m, car); m.sbi[0].master["on_frame"] = qa.frame; return qa
