"""Run-time locations and user-supplied inputs. The package ships no firmware, dumps, calibration tables or car logs.

  SH2A_IMAGE        default flash image for boot.py / replay.py (up to 0x80000 bytes; shorter images are 0xFF-padded)
  SH2A_EEPROM       32 KiB data-MAT (EEPROM) dump, H'80100000-H'80107FFF
  SH2A_SRAM_DUMP    64 KiB RAM dump of the car, H'FFF80000-H'FFF8FFFF (SPI partner frame is read from offset 0x8880)
  SH2A_ADC_LIVE     JSON {"AD0:0": 32368, ...} constant ADC results (default: mid-scale 0x8000)
  SH2A_ANGLE_TABLE  JSON {"x": [...], "y": [...]} steering-angle map table for `replay --amap` (no default)
  SH2A_NAMES        optional Ghidra .dms address-name list (cosmetic)
  SH2A_DATA / SH2A_OUT   replay logs / outputs (default ./data, ./out)
  SH2A_XIN_HZ       main clock; 10000000 default (f(SYS)=80 MHz), 12500000 for 100 MHz parts
"""
import os

DATA = os.path.abspath(os.environ.get("SH2A_DATA", os.path.join(os.getcwd(), "data")))
OUT = os.path.abspath(os.environ.get("SH2A_OUT", os.path.join(os.getcwd(), "out")))


def env_path(name, what, required=True):
    v = os.environ.get(name)
    if v and os.path.exists(os.path.expanduser(v)): return os.path.expanduser(v)
    if required: raise SystemExit("set %s to %s (the package ships no firmware or dumps; see README)" % (name, what))
    return None


def out(*p):
    d = os.path.join(OUT, *p[:-1]) if p[:-1] else OUT
    os.makedirs(d, exist_ok=True)
    return os.path.join(OUT, *p)
