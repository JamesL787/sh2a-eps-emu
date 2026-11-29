"""SH-2A family (Civic / CR-V / Insight layouts) phase-current model enable for lab/clarity/sh2a_emu.  OPT-IN.
The C motor model (CURRENT_RESULTS.md: PMSM on MTU3/4 duties, phase-shunt ADC AD0DR0-2) conducts only while the bridge
command cell has the run bits (mask 0x0218: b3|b4 series switches, b9 PWM run).  That cell is Clarity's 0xFFF8891A; on the
family images it lives elsewhere (code-literal homology, re/mapcells.py), so without this module the family benches never
conduct and the stock open-circuit monitor (Clarity FUN_DB14 homologs) latches at standstill.
install(m, car): points the C model at the image's own bridge-command cell (pm_motor_enaddr, opt-in export added 2026-11-23;
default 0 = Clarity's cell, so nothing changes unless this is called).  Opt in from a replay script with
`family_current.patch_attach(CAR)` after importing replay and before replay.setup().
Validation + evidence: lab/ptm-family/SH2A_CURRENT_MODEL_20261123/REPORT.md.  Rotor alignment: every image measured
theta_fw = -theta_res - 151.3..151.7 deg (coherence >= 0.9999), i.e. Clarity's MOTOR_THETA_OFF -152 applies, THETA_OFF empty.
Note: on A040/TXM the default (Clarity cell) sometimes conducts by accident (an unrelated cell with the run bits), so
enabling the model changes their current from spurious to modelled."""
# car -> (bridge command cell = homolog of 0xFFF8891A, Iq meas = homolog of 0xFFF886BC, theta_e fw = homolog of 0xFFF88550)
CELLS = {
    "TRW":  (0xFFF8891A, 0xFFF886BC, 0xFFF88550),
    "C020": (0xFFF89C1A, 0xFFF899BC, 0xFFF89858), "C120": (0xFFF89C1A, 0xFFF899BC, 0xFFF89858),
    "A030": (0xFFF888D2, 0xFFF88674, 0xFFF88508), "TEG":  (0xFFF888D2, 0xFFF88674, 0xFFF88508),
    "TGG":  (0xFFF888CE, 0xFFF88670, 0xFFF88504), "H020": (0xFFF888CE, 0xFFF88670, 0xFFF88504),
    "A040": (0xFFF8AA1A, 0xFFF8A7BC, 0xFFF8A650), "TXM":  (0xFFF8AA5A, 0xFFF8A7F8, 0xFFF8A694),
    "A220": (0xFFF8AA46, 0xFFF8A7E8, 0xFFF8A684),
}
THETA_OFF = {}          # car -> deg, only where the fit differs from Clarity's -152.0 (filled from bench/align.py)

def install(m, car):
    import ctypes, periph
    L = periph._L
    L.pm_motor_enaddr.argtypes = [ctypes.c_void_p, ctypes.c_uint32]; L.pm_motor_enaddr.restype = None
    if hasattr(m, "_p"): L.pm_motor_enaddr(m._p, CELLS[car][0])      # C model (periph_core.c mot_en_cell)
    m.motor_en_cell = CELLS[car][0]             # pure-Python reference twin (periph.Motor.bridge / Supply.v_bridge)
    if car in THETA_OFF and hasattr(m, "_p"):
        L.pm_motor_params(m._p, int(periph.MOTOR_ON), periph.MOTOR_R, periph.MOTOR_L, periph.MOTOR_LAMBDA, periph.MOTOR_G,
                          THETA_OFF[car], periph.MOTOR_DT_MAX, periph.MOTOR_BRIDGE_MASK)
    m.family_current = car

def patch_attach(car):
    """Opt-in hook: install whenever the replay attaches sensors (machine built, before boot)."""
    import sensors, replay
    if getattr(sensors, "_famcur", False): return
    a0 = sensors.attach
    def attach(m, *k, **kw):
        s_ = a0(m, *k, **kw); install(m, car); return s_
    sensors.attach = attach; sensors._famcur = True; replay.sensors = sensors
