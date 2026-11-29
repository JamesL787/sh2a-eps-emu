"""TJB (RDX TJB-A220 / THR family) power-stage feedback model for the sh2a_emu TJB bench.  OPT-IN: nothing changes
unless patch_attach()/install() is called (lab/ptm-family/TJB_POWER_STAGE_20261123/bench/common.py does it for
TJB_POWER=1).  Evidence, validation and stand-ins: lab/ptm-family/TJB_POWER_STAGE_20261123/REPORT.md.
Uses two opt-in periph_core.c exports added 2026-11-23: pm_motor_ext (bridge enable + Vbus from this model instead of
the Clarity enable cell 0xFFF8891A) and pm_port_latch (side-effect-free port latch read).  Recommended bench settings:
TJB_RES=1:5,4 (car's resolver order) and TJB_TK=6.6 (0x18F torque fit); TJB_RES=1:4,5 (older proofs) also works.
2026-11-24 (TJB_PLANT_20261123 REPORT §7), both opt-in, default off = bit-identical:
  TJB_ADCSYNC=1  emulator timing fix (periph_core.c pm_tjb_adcsync): exact MT0 TGRA compare count for TIOC0A and the AD1
                 interrupt conversion (resolver ch4) sampled at its conversion end.  Without it one resolver sample per ~1 ms
                 lands on the wrong excitation half, the firmware angle snaps every 5th current-loop pass and the current loop
                 limit-cycles at high command (DTC 0xF6/0xFB/0xF8/0xFA).  With it the car-matching order is TJB_RES=1:4,5
                 (0x18F rate sign), rotor alignment ALIGN_SYNC.
  TJB_ECHO=1     partner torque bytes (frame words 10/11) from the TJB torque map (AD0DR3 main / AD0DR5 sub, TJB_TK) instead
                 of replay.py's Clarity map (AD0DR5/AD1DR5, gain 16) -- removes DTC 0x70 (monitors 0x4A/0x4B).

Inputs the firmware reads (FACT, TJB-A220 image):
  AD1DR16 (0xFFFE8060) bridge / switched supply, D882 = raw*0x1E00>>16 (30 V full scale, 3.906 mV/count)  [0x27AE6]
  AD1DR28 (0xFFFE8078) D886 = raw*0x500>>16 (5 V full scale): window (0xCD,0x2FF) step C, >=0xC0 step E    [0x27902]
  SBI0 partner RX word 0: b6 -> DB0D b5 (switch-A sense), b5 -> DB0D b6 (switch-B echo), b7 -> DB0D b7
                          (gate-enable echo)                                                                  [0xEAEC]
  PE0 / PE4 (PER b0/b4): gate-driver status inputs, both 1 = OK                                               [0x27AE6]
Outputs it drives (FACT): PD7 + PG12 = switch A (FUN_27D50 / FUN_27C8E), PA3 = precharge (FUN_27DA6),
  PD6 = relay (FUN_27C64), PD0-5 = gate lines (PDnS 0x12 = MTU3/4 PWM, 0 = GPIO; 0x15 all off, 0x3F all low sides on),
  partner TX word 2 b3 = switch-B request (DB0C & 0x60), b4 = gate-enable request (DB0C b7)               [0xE9BA]
"""
import math, os

F_SYS = None
V_MAIN = None                 # V, battery at the bridge input: live AD1DR16 of the bench (14.56 V)
PRE = 0.85                    # precharge level / V_MAIN                 PLACEHOLDER (Clarity value)
TAU = dict(main=0.001, pre=0.010, dis=0.050)   # s                       PLACEHOLDERS (Clarity values)
K28_OFF = 0.153               # AD1DR28 V per bridge V, gate drive not enabled: 12.4 V precharge -> 1.9 V (window centre)
# TJB firmware electrical angle (0x2902A r4) vs the bench resolver angle theta_res = ke*angle + PHASE (FIT, coherence
# 1.0000, bench/current.py), per tjbsens resolver channel order TJB_RES (sin ch, cos ch on AD1):
#   "1:4,5": theta_e = +theta_res - 150.0   (opposite sign to Clarity; 0x18F rate anti-correlated with the car)
#   "1:5,4": theta_e = -theta_res -  60.0   (Clarity's sign; 0x18F rate correlated with the car)
ALIGN = {"1:4,5": (+1, -150.0), "1:5,4": (-1, -60.0)}
# With TJB_ADCSYNC=1 (exact TIOC0A + resolver sample time, TJB_PLANT_20261123 REPORT §7) the firmware angle is exact
# (coherence 1.00000, residual 0.03 deg, segment 00000003_10, 55000 samples):
ALIGN_SYNC = {"1:5,4": (+1, +120.0), "1:4,5": (-1, -150.0)}
V28_ON = 5.0                  # AD1DR28 V with gate drive enabled (Clarity running-car live value)   PLACEHOLDER
MOTOR = True                  # drive the C motor model's bridge enable + Vbus from this model (pm_motor_ext)
ZERO_I = 0x8000               # AD0DR0-2 raw at zero phase current (see install)
FAULT = {}                    # positive controls: e.g. {"no_switchA_sense": True}, {"pe4": 0}, {"v28": 0.2}

class TJBPower:
    def __init__(self, m):
        import periph, ctypes
        self.m = m; self.c = m.cpu; self.L = periph._L; self.st = None
        self.L.pm_port_latch.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int]; self.L.pm_port_latch.restype = ctypes.c_uint32
        self.L.pm_motor_ext.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_double]; self.L.pm_motor_ext.restype = None
        if MOTOR: self.L.pm_motor_ext(self.m._p, 1, 0.0)
        self.v = 0.0; self.t = 0
        self.log = []
    # ---- pins / partner bits (read from the MCU's output latches and TX frame) ----
    def pins(self):
        """Switch / request states from the MCU's port output latches (pm_port_latch: no pin evaluation, no side effects;
        a PGR read through the bus would evaluate PG2 = the SBI0 frame line and advance the partner) and its TX frame."""
        L = self.L; p = self.m._p
        pdr, pddr = L.pm_port_latch(p, 0xFF464006, 0), L.pm_port_latch(p, 0xFF464006, 1)
        pgr, pgdr = L.pm_port_latch(p, 0xFF46400C, 0), L.pm_port_latch(p, 0xFF46400C, 1)
        par, padr = L.pm_port_latch(p, 0xFF464000, 0), L.pm_port_latch(p, 0xFF464000, 1)
        A = bool((pdr & pddr & 0x80) and (pgr & pgdr & 0x1000))
        P = bool(par & padr & 0x08)
        R = bool(pdr & pddr & 0x40)
        tx2 = self.c.read(0xFFF8DAEC, 2)
        B = bool(tx2 & 0x08); G = bool(tx2 & 0x10)
        return A, B, P, R, G
    def partner_torque(self):
        """TJB torque echo (opt-in TJB_ECHO=1): partner frame words 10/11 = high bytes of the TJB torque sensor main (AD0 ch3)
        and sub (AD0 ch5) as the bench sensor model produces them now (tjbsens map, gain TJB_TK).  replay.py's torque_echo
        writes the Clarity map (AD0DR5 / AD1DR5, gain 16); the TJB firmware compares byte 10 with its AD0DR3 main
        (0xFFF8DAAA/AC) and byte 11 with its AD0DR5 sub (0xFFF8DAAE/B0) within +-0x1810 (FUN_E11A/FUN_E1A0, monitors
        0x4A/0x4B, DTC 0x70; bytes copied to 0xFFF8DAC4/C5 at 0xEBE0)."""
        fn = self.m.adcs[0].value_fn; now = self.m.now()
        mn = fn(3, now) if fn else None; sb = fn(5, now) if fn else None
        mn = 0x8000 if mn is None else int(mn); sb = 0x8000 if sb is None else int(sb)
        return (mn >> 8) & 0xFF, (sb >> 8) & 0xFF
    def vb(self, t):
        if t > self.t:
            A, B, P, R, G = self.pins()
            if FAULT.get("no_switchB"): B = False
            if FAULT.get("no_precharge"): P = False
            if FAULT.get("stuck_bridge"): tgt, tau = V_MAIN, TAU["main"]          # old bench: bridge always at battery
            elif A and B: tgt, tau = V_MAIN, TAU["main"]
            elif P: tgt, tau = V_MAIN * PRE, TAU["pre"]
            else: tgt, tau = 0.0, TAU["dis"]
            self.v = tgt + (self.v - tgt) * math.exp(-((t - self.t) / F_SYS) / tau)
            self.t = t
            en = G and R and not FAULT.get("no_gate_enable")
            if MOTOR: self.L.pm_motor_ext(self.m._p, 2 if en else 1, float(self.v))
            self.st = (A, B, P, R, G)
        return self.v
    def v28(self, t):
        if "v28" in FAULT: return FAULT["v28"]
        A, B, P, R, G = self.pins()
        return V28_ON if G else K28_OFF * self.vb(t)
    def ad1(self, ch, now):
        if ch == 16: return max(0, min(0xFFF0, int(round(self.vb(now) * 65536.0 / 30.0))))
        if ch == 28: return max(0, min(0xFFF0, int(round(self.v28(now) * 65536.0 / 5.0))))
        return None
    def partner_w0(self, w0):
        A, B, P, R, G = self.pins()
        if FAULT.get("no_switchA_sense"): A = False
        w0 &= ~0xE0
        if FAULT.get("no_switchB_echo"): B = False
        if FAULT.get("no_gate_echo"): G = False
        w0 |= (0x40 if A else 0) | (0x20 if B else 0) | (0x80 if G else 0)
        return w0

def install(m, tjbsens=None):
    """Attach the model to a TJB bench machine from reset (call at sensor-attach time, i.e. before the replay boots;
    see patch_attach).  Partner word-0 bits are applied inside tjbsens' frame hook, before its checksum re-balance."""
    global F_SYS, V_MAIN
    import periph
    F_SYS = periph.F_SYS
    V_MAIN = periph.ADC_LIVE[("AD1", 16)] * 30.0 / 65536.0
    pw = TJBPower(m)
    a1 = m.adcs[1].value_fn
    def ad1(ch, now, _a=a1):
        v = pw.ad1(ch, now)
        if v is not None: return v
        return _a(ch, now) if _a else None
    m.adcs[1].value_fn = ad1
    # PE0 / PE4: gate-driver status inputs (1 = OK; replay.py already holds them at 1).  A positive control
    # (FAULT pe0/pe4) must survive replay.setup's later PE0/PE4 = 1, so those keys are pinned on this machine.
    pins = {("E", 0): FAULT.get("pe0", 1), ("E", 4): FAULT.get("pe4", 1)}
    dyn = m.ports.dynamic; cls = type(dyn)
    class _Pinned(cls):
        def __setitem__(self, key, fn):
            if key in pins: fn = periph.const_pin(pins[key])
            cls.__setitem__(self, key, fn)
    dyn.__class__ = _Pinned
    for k_, v_ in pins.items(): dyn[k_] = periph.const_pin(v_)
    if tjbsens is not None and not getattr(tjbsens, "_tjbpower", False):
        bal0 = tjbsens.tjb_balance
        def bal(d, _b=bal0):
            pw_ = getattr(tjbsens, "_pw", None)
            if pw_ is not None: d[0] = pw_.partner_w0(d[0])
            if pw_ is not None and os.environ.get("TJB_ECHO") == "1": d[10], d[11] = pw_.partner_torque()
            _b(d)
        tjbsens.tjb_balance = bal; tjbsens._tjbpower = True
    if tjbsens is not None: tjbsens._pw = pw
    if MOTOR:
        # zero-current phase-shunt ADC value = 0x8000: the firmware's nominal zero (FUN_27786: I = -((raw*0x53B1 +
        # 0xD6278000) >> 16) = 0 at 0x8000) with the bench EEPROM's trims (offsets 0, gains 0x4000 at 0xFFF8DA70..7C).
        # The default live values 0x7E70/0x7EB0/0x80E0 are the Clarity unit's own shunt offsets.
        for ch in range(3): periph._L.pm_adc_live(m._p, 0, ch, ZERO_I)
    if os.environ.get("TJB_ADCSYNC") == "1":   # opt-in emulator timing fix (TJB_PLANT_20261123 REPORT §7): exact TIOC0A + IC sample time
        import ctypes
        periph._L.pm_tjb_adcsync.argtypes = [ctypes.c_void_p, ctypes.c_int]; periph._L.pm_tjb_adcsync(m._p, 1)
    m.tjb_power = pw
    return pw

def map_motor_angle(m, sens):
    """TJB rotor alignment for the C motor model.  The C model computes theta_e = mThOff - (mot_ke*angle + mot_phase)
    with mot_ke/mot_phase from pm_sens_params.  For sign -1 (ALIGN) that is native (mThOff = offset).  For sign +1 the
    C sensor parameters are pushed negated after every _push_sensors; they are otherwise used only by the vmode-1 ADC
    path, which the TJB bench does not use (tjbsens serves AD0/AD1 from Python, vmode 2)."""
    import os, periph, sensors as _S
    L = periph._L
    order = os.environ.get("TJB_RES", "")
    if order not in ALIGN: raise SystemExit(f"tjb_power: no fitted rotor alignment for TJB_RES={order!r} (have {list(ALIGN)})")
    tab = ALIGN_SYNC if os.environ.get("TJB_ADCSYNC") == "1" else ALIGN
    if order not in tab: raise SystemExit(f"tjb_power: no fitted rotor alignment for TJB_RES={order!r}")
    sign, off = tab[order]
    assert getattr(m.adcs[0].value_fn, "__self__", None) is not sens and getattr(m.adcs[1].value_fn, "__self__", None) is not sens
    L.pm_motor_params(m._p, int(periph.MOTOR_ON), periph.MOTOR_R, periph.MOTOR_L, periph.MOTOR_LAMBDA, periph.MOTOR_G,
                      off, periph.MOTOR_DT_MAX, periph.MOTOR_BRIDGE_MASK)
    if sign < 0: return
    p0 = m._push_sensors
    def push():
        p0()
        tm = sens.tmap
        L.pm_sens_params(m._p, float(-sens.ke), float(-_S.PHASE), float(_S.A_RES), float(sens.F), 0 if tm is None else 1,
                         float(tm.start if tm is not None else sens.start), float(tm.V0 if tm is not None else 0.0),
                         float(tm.K if tm is not None else 1.0), float(sens.boot), int(bool(sens.use_torque)), int(bool(sens.use_resolver)))
    m._push_sensors = push
    push()

def patch_attach(tjbsens):
    """Opt-in: install the model whenever the replay attaches sensors (after tjbsens.patch_attach())."""
    import sensors
    if getattr(sensors, "_tjbpower", False): return
    a0 = sensors.attach
    def attach(m, *k, **kw):
        s_ = a0(m, *k, **kw); install(m, tjbsens)
        if MOTOR: map_motor_angle(m, s_)
        return s_
    sensors.attach = attach; sensors._tjbpower = True
    import replay; replay.sensors = sensors
