"""Mazda EPS app in sh2a_emu with the car's config mirror + opendbc-encoded vehicle frames + op CAM_LKAS (12-05).
  python3 mazda/mz_drive.py [SECONDS] [REQ] [KPH]
1. Config mirror: RAM 0xFFF87900-0xFFF879FF (data-flash mirror: config record 0xFFF8793A.. + stored cal triplets)
   copied from the car SRAM dump right before the config loader reads it (stops 0x2618C, 0x261A8, and 0x261CC after the fallback BSR 0x26214 that refills it). The dump has no
   data flash, so without this the EPS runs unconfigured (cfg 0x00FFFFFF -> LKAS variant 7 -> state 7).
2. Vehicle frames packed from opendbc mazda_2017.dbc (minimal parser below; opendbc's CANPacker needs capnp).
3. op 0x243 exactly as opendbc mazdacan.create_steering_control (angle 0, camera bits 0): zero torque until T_REQ,
   then REQ.
Prints LKAS state machine (0xFFF85BFC), 0x241 decode and the gate inputs over time."""
import os, sys, re
SECS = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
REQ = int(sys.argv[2]) if len(sys.argv) > 2 else 300
KPH = float(sys.argv[3]) if len(sys.argv) > 3 else 80.0
T_REQ = float(os.environ.get("T_REQ", "1.5"))
PLANT = os.environ.get("PLANT", "0") == "1"   # mz_plant: torque sensor + resolver + 0x082 angle from a steering model
CAM_LKAS = int(os.environ.get("CAM_LKAS", "3"))   # 0x485 CAM_SETTINGS LKAS field (b2 bits 3:1); -1 = do not send
HERE = os.path.dirname(os.path.abspath(__file__))
DBC = os.environ.get("MAZDA_DBC", "mazda_2017.dbc")   # opendbc/dbc/mazda_2017.dbc
CAR_SRAM = os.environ.get("SH2A_SRAM_DUMP", "")   # car RAM dump (config mirror source)

sys.argv = [sys.argv[0], "0.0"]
exec(open(os.path.join(HERE, "mz_app.py")).read().split("b.run(10**15")[0])
c = m.can[0]

# ---------------------------------------------------------------- minimal DBC packer
def load_dbc(path):
    msgs = {}; cur = None
    for line in open(path, encoding="latin1"):
        mm = re.match(r"BO_ (\d+) (\w+): (\d+)", line)
        if mm: cur = msgs.setdefault(mm.group(2), {"id": int(mm.group(1)), "len": int(mm.group(3)), "sig": {}}); continue
        ms = re.match(r"\s+SG_ (\w+) : (\d+)\|(\d+)@([01])([+-]) \(([^,]+),([^)]+)\)", line)
        if ms and cur is not None:
            n, st, ln, en, sg, sc, of = ms.groups()
            cur["sig"][n] = (int(st), int(ln), en == "1", sg == "-", float(sc), float(of))
    return msgs
DB = load_dbc(DBC)
def pack(name, vals, base=None):
    msg = DB[name]; d = bytearray(base or bytes(msg["len"]))
    for s, v in vals.items():
        st, ln, intel, signed, sc, of = msg["sig"][s]
        raw = int(round((v - of) / sc)) & ((1 << ln) - 1)
        if intel:
            for k in range(ln):
                bit = st + k; d[bit // 8] = (d[bit // 8] & ~(1 << (bit % 8))) | (((raw >> k) & 1) << (bit % 8))
        else:
            bit = st
            for k in range(ln - 1, -1, -1):
                d[bit // 8] = (d[bit // 8] & ~(1 << (bit % 8))) | (((raw >> k) & 1) << (bit % 8))
                bit = bit - 1 if bit % 8 else bit + 15
    return bytes(d)

# ---------------------------------------------------------------- config mirror injection
car = open(CAR_SRAM, "rb").read()
HW = os.environ.get("HW", "1") == "1"   # mz_hw board models (AD1 excited sensor, SPI partner frame); HW=0 = Clarity placeholders
PL = None
if HW:
    sys.path.insert(0, HERE); import mz_hw
    if PLANT:
        import mz_plant; PL = mz_plant.Plant(m, KPH / 3.6, F=F)
    QA = mz_hw.install(m, car, plant=PL)
MIR = (0xFFF87900, 0xFFF87A00)
def inject(bb, pc):
    for a in range(*MIR): bb.cpu.write(a, 1, car[a - 0xFFF80000])
    inject.n += 1
inject.n = 0

# ---------------------------------------------------------------- frames
def lkas(k, req, b1=1):   # opendbc mazdacan.create_steering_control, angle 0, ERR bits 0, BIT_1 copied from camera (1)
    # EPS checksum (0x4833A): ~(ctr+hi+lo+b2+(b3>>6)<<4+W+(W>>8)+(ANG>>6)+((ANG&0x3F)<<2|b6b5:4)) with W=(b3&0x3F)<<6|b4>>2
    # (hidden 12-bit field, neutral 0x800; BIT_1 = its MSB) and ANG = STEERING_ANGLE raw. op's formula equals it only
    # when BIT_1 = 1, which the camera sends (car buffer b3 = 0x60).
    tmp = req + 2048; hi, lo, ctr = tmp >> 8, tmp & 0xFF, k % 16
    return bytes([(ctr << 4) | hi, lo, 0, b1 << 5, 0x02, 0, 0, (249 - ctr - hi - lo - (b1 << 5) - 2) % 256])
def steer_frame(k, angle_deg=0.0):
    d = bytearray(pack("STEER", {"STEER_ANGLE": angle_deg, "CTR": k % 16})); W = (d[2] << 7) | (d[3] >> 1)
    d[4] = ~(((W & 0x7F00) >> 8) + W + (d[5] & 0xF)) & 0xFF; return bytes(d)
def vehicle(name, k):
    if name == "ENGINE_DATA":   # EPS reads byte1 b1:0 as speed status (3 = valid, 0x22628); opendbc counts them in RPM
        d = bytearray(pack(name, {"SPEED": KPH, "RPM": 1500})); d[1] |= 3; return bytes(d)
    if name == "WHEEL_SPEEDS": return pack(name, {"FL": KPH, "FR": KPH, "RL": KPH, "RR": KPH})
    if name == "CRZ_CTRL": return pack(name, {"CRZ_AVAILABLE": 1, "CRZ_ACTIVE": 1, "MSG_1": 1, "MSG_1_COPY": 1})
    if name == "STEER":     # EPS checks (0x22490): CTR (b5 high nibble) must change; CHKSUM_MAYBE (b4) =
        # ~(((W & 0x7F00) >> 8) + W + (b5 & 0xF)) & 0xFF with W = b2 << 7 | b3 >> 1 (0x3D186). Else A0D0 bits 4/5.
        return steer_frame(k)
    if name == "CAM_SETTINGS":  # camera LKAS setting; EPS reads (b2>>1)&7 = DBC bits 17..19 -> 0xFFF8A0BE (0x21B92).
        # 3 (ILKAS_NTERVENTION_ON2=1, BIT3=1) arms the torque enable 0xFFF8A1C4 (0x240F0); 2 clears it; 0 never arms.
        v = CAM_LKAS; return pack(name, {"ILKAS_NTERVENTION_ON2": v & 1, "BIT3": (v >> 1) & 1}) if v < 4 else bytes(8)
    raise KeyError(name)
SCHED = [("ENGINE_DATA", 0.010), ("WHEEL_SPEEDS", 0.020), ("CRZ_CTRL", 0.020)] + ([] if PLANT else [("STEER", 0.010)])
if CAM_LKAS >= 0: SCHED.append(("CAM_SETTINGS", 0.100))   # period assumed (camera frame)
T0 = 0.05
for name, per in SCHED:
    for k in range(int((SECS - T0) / per)):
        c.rx_frames.append((int((T0 + k * per) * F), DB[name]["id"], False, False, vehicle(name, k), name))
# Other RX mailboxes the EPS configures (CAN0 mb0-18 upper ID halfword; listing 12-05). Without them the per-message
# RX timeouts (250 ticks, 0x222E0.. -> 0xFFF8A0D0 -> A14C bits 20-28) confirm DTCs 0x1c5b4/0x1c5dc.. (+0x10 -> 5C12).
# Contents mostly unknown (not in the car dump: it was taken with these timed out too). RX_OTHER=0 disables.
# 0x40A (mb5, multiplexed b0b1 = C000/C001/BF00/BF04, handler 0x22962) is left out: with this config the EPS counts
# every received 0x40A (arg R14 != 0) and after 50 sets A0D0 bit 2 -> DTC 0x1c758 -> flags61 bit 2 -> no state 4->6.
RX_OTHER = [int(x, 16) for x in os.environ.get("RX_OTHER", "025,078,079,09e,09f,130,211,242,49c").split(",") if x not in ("", "0")]
# 0x079 byte0 b7:6 = status, must be 1 or 3 (0x22444; 0/2 -> A0D0 bit 6 -> DTC 0x1c5f0).
def cam_lanetrack(k):   # 0x242 CAM_LANETRACK, parsed 0x48000 -> 0xFFF8A098. Once the EPS is in its R13==1 mode it
    # needs CTR (b0>>4) to change (A0D4 bit 22) and b7 = ~(CTR + W1 + W2 + W3 + sum((W & 0x300) >> 8) + f8 + f9) & 0xFF
    # (bit 23) with W1 = (b0&0xF)<<6|b1>>2, W2 = (b1&3)<<8|b2, W3 = b3<<2|b4>>6, f8 = (b4&0xF)<<3|b5>>5,
    # f9 = (b5&0x1F)<<2|b6>>6 (0x3CFBE..0x3D06E); else DTCs 0x1ca64/0x1ca78 -> SM state 7. Lane fields 0 (no lines).
    d = bytearray(8); d[0] = (k % 16) << 4
    W1 = ((d[0] & 0xF) << 6) | (d[1] >> 2); W2 = ((d[1] & 3) << 8) | d[2]; W3 = (d[3] << 2) | (d[4] >> 6)
    f8 = ((d[4] & 0xF) << 3) | (d[5] >> 5); f9 = ((d[5] & 0x1F) << 2) | (d[6] >> 6)
    d[7] = ~((k % 16) + W1 + W2 + W3 + ((W1 & 0x300) >> 8) + ((W2 & 0x300) >> 8) + ((W3 & 0x300) >> 8) + f8 + f9) & 0xFF
    return bytes(d)
# 0x09E byte0 b7:6 = status, must be 3 (0x22BB6 -> 0xFFF8A0C6; else A0D4 bit 17 after 50 -> DTC 0x1cadc).
RX_OTHER_DATA = {0x079: lambda k: bytes([0x40]) + bytes(7), 0x09E: lambda k: bytes([0xC0]) + bytes(7),
                 0x242: cam_lanetrack}
for ident in RX_OTHER:
    for k in range(int((SECS - T0) / 0.020)):
        dat = RX_OTHER_DATA[ident](k) if ident in RX_OTHER_DATA else bytes(8)
        c.rx_frames.append((int((T0 + k * 0.020) * F), ident, False, False, dat, "other"))
for k in range(int((SECS - T0) / 0.01)):
    t = T0 + k * 0.01
    c.rx_frames.append((int(t * F), 0x243, False, False, lkas(k, REQ if t >= T_REQ else 0), "op"))
c.rx_frames.sort(key=lambda f: f[0])

def be(d, start, n):
    v = 0; bit = start
    for _ in range(n):
        v = (v << 1) | ((d[bit // 8] >> (bit % 8)) & 1); bit = bit - 1 if bit % 8 else bit + 15
    return v
if __name__ == "__main__":
    b.stops = [0x2618C, 0x261A8, 0x261CC]
    rd = lambda a, n=1: b.cpu.read(a, n)
    prev = None; step = 0.01
    for i in range(1, int(SECS / step) + 1):
        if PL is not None:     # 0x082 from the plant's hand-side angle, one frame per 10 ms step
            c.inject_rx([(int((i - 1) * step * F) + 1, DB["STEER"]["id"], False, False, steer_frame(i, 0.0 if os.environ.get("SAS_FREEZE") else PL.sas_deg()), "STEER")])
        b.run(10**15, int(i * step * F), on_stop=inject)
        if PL is not None and i % 50 == 0: print("t=%.2f PLANT %s" % (i * step, PL.row()))
        if getattr(b, "reason", "").startswith("STRICT"): print("STOP", b.reason); break
        row = (rd(0xFFF85BFC), rd(0xFFF85BFE), rd(0xFFF85BFF), hex(rd(0xFFF85C61)), rd(0xFFF8504C), rd(0xFFF8A0C2),
               rd(0xFFF8A13E, 2), rd(0xFFF8A168), rd(0xFFF85C10), rd(0xFFF85C48), rd(0xFFF85C5C, 2), rd(0xFFF85008), rd(0xFFF85009))
        if row != prev:
            print("t=%.2f SM st=%d trk=%d blk=%d flags61=%s 504C=%d A0C2=%d spd=%d spdinv=%d mode=%d 5C48=%d 5C5C=%d 5008=%d 5009=%d" % ((i * step,) + row))
            prev = row
    print("config mirror injections:", inject.n, " cfg 0xFFF8AD64 = %#x" % rd(0xFFF8AD64, 4))
    last = None
    for t, mbx, h in c.tx_log:
        raw = bytes.fromhex(h); sid = (int.from_bytes(raw[:4], "big") >> 18) & 0x7FF; d = raw[6:14]
        if sid == 0x241:
            r = (be(d, 3, 12) - 2048, be(d, 39, 12) - 2048, be(d, 50, 1), be(d, 52, 1))
            if r != last: print("t=%.3f 0x241 LKAS_REQ=%d LKAS_EFF=%d BLOCK=%d TRACK=%d RATE=%.2f" % ((t / F,) + r + (be(d, 23, 16) * 0.25 - 8192,))); last = r
            if PL is not None and abs(t / F - round(t / F)) < 0.006: print("t=%.3f 0x241 RATE=%.2f deg/s" % (t / F, be(d, 23, 16) * 0.25 - 8192))
        if sid == 0x240 and t / F > SECS - 0.02: print("t=%.3f 0x240 %s" % (t / F, d.hex()))
