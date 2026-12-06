#!/usr/bin/env python3
"""
Operator commands for FIRST_CONTACT.md, one per checklist step, on top of eps_uds_flash.EpsFlasher.

  bench.py (--model IMAGE | --panda --bus N) STEP [args]

  --model IMAGE   dry run against boot_model primed with IMAGE (no hardware; for rehearsing the checklist)
  --panda --bus N real CAN through transport_panda.py. Needs EPS_FLASH_I_HAVE_A_BENCH_UNIT=1 and openpilot stopped.
  --image DUMP    this unit's own code flash dump (step 1). The security-access key is read from its boot block for
                  the steps that unlock without a source image (driver-only, device, diag); default: the --model image.

Steps (least to most destructive):
  read                       app F188 / F111, nothing else
  window [--n 10]            recover() through a power cycle you do by hand, boot ids, then 11 01; repeated n times
  driver-only                10 02, 27, download the production driver, compare the 37 CRC, 10 02 (no 0301)
  device                     PIM variants: product-MAT device name R5F72A07 / R5F72A08 / other
  diag                       init ladder s1..s7, then the production driver's 0301 (stage 8)
  verify SOURCE              production driver init, FF01 of all nine entries + validity words vs SOURCE
  flash VBF SOURCE DUMP      full flash (--resume, --recovered, guard driver always offered); confirm prompt
  release-writ SOURCE        L5 escape: Writ off without erasing, only if every entry equals SOURCE
Every step that downloads a driver uses ../driver/*.bin through the sha256 allow-list.
The erase-count manifest defaults to unit_cycles.json here (gitignored); keep one per physical unit.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eps_vbf as V  # noqa: E402
import eps_uds_flash as F  # noqa: E402

DRV = os.path.join(HERE, '..', 'driver')
MANIFEST = os.path.join(HERE, 'unit_cycles.json')


def dvbf(name):
    p = os.path.join(DRV, name + '.bin')
    if not os.path.exists(p):                       # diagnostic variants are not committed: build them
        sys.path.insert(0, DRV)
        import build
        return V.build_driver_vbf(build.build(name)[0])
    return V.build_driver_vbf(open(p, 'rb').read())


def transport(a):
    if a.model:
        import boot_model
        m = boot_model.BootModel(open(a.model, 'rb').read(), powered=not a.model_off)
        if a.model_off:
            m.schedule_power_on(1.0)        # the "operator" switches the bench supply on after 1 s
        else:
            m.advance(0.5)
        return m
    from transport_panda import PandaTransport       # guarded by EPS_FLASH_I_HAVE_A_BENCH_UNIT
    return PandaTransport(bus=a.bus)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--model'); g.add_argument('--panda', action='store_true')
    ap.add_argument('--bus', type=int)
    ap.add_argument('--model-off', action='store_true', help='model starts unpowered (window step)')
    ap.add_argument('--manifest', default=MANIFEST, help='per-unit erase-cycle file (manual p.1109)')
    ap.add_argument('--frames', action='store_true')
    ap.add_argument('--image', help="the unit's own code flash dump (key for driver-only / device / diag)")
    ap.add_argument('step')
    ap.add_argument('args', nargs='*')
    ap.add_argument('--n', type=int, default=1)
    ap.add_argument('--resume', action='store_true')
    ap.add_argument('--recovered', action='store_true')
    ap.add_argument('--yes', action='store_true', help='skip the confirm prompt (model runs only)')
    a = ap.parse_args(argv)
    if a.panda and a.bus is None:
        ap.error('--bus is required with --panda')
    if a.yes and a.panda:
        ap.error('--yes is for model runs only')
    img = a.image or a.model
    if a.step in ('driver-only', 'device', 'diag') and not img:
        ap.error('--image (the unit\'s own dump) is required for %s' % a.step)
    tr = transport(a)
    f = F.EpsFlasher(tr, frames=a.frames, manifest_path=a.manifest,
                     image=open(img, 'rb').read() if img else None)
    s = a.step
    if s == 'read':
        print('==', f.identify())
    elif s == 'window':
        for i in range(a.n):
            print('== attempt %d: switch the unit off and on now' % (i + 1))
            if not F.recover(tr, timeout_s=60.0):
                print('== window NOT caught: stop'); return 1
            f.check_boot()
            print('== D100', f.read_did(0xD100).hex())
            r = f.uds.request(b'\x11\x01'); F.expect(r, [0x51, 0x01], '11 01')
            f.uds.keepalive_on = False
            tr.sleep(2.0)
            print('== back in the application:', f.identify())
            if a.model and i + 1 < a.n:
                tr.power_off(); tr.schedule_power_on(tr.now() + 1.0)
    elif s == 'driver-only':
        f.enter_programming(); f.unlock()
        d = V.parse_vbf(dvbf('flashdrv'))
        f.download(*d.blocks[0], what='driver only (no 0301)')
        r = f.uds.request(b'\x10\x02'); F.expect(r, [0x50, 0x02], '10 02 (wipes the driver)')
        print('== driver downloaded, CRC matched, wiped; FCU untouched')
    elif s == 'device':
        f.enter_programming(); f.unlock()
        print('== device:', f.identify_device(dvbf('flashdrv_diag_pim07'), dvbf('flashdrv_diag_pim08')))
    elif s == 'diag':
        first, out = f.diagnose_init([dvbf('flashdrv_diag_s%d' % k) for k in range(1, 8)], dvbf('flashdrv'))
        print('== first failing init stage: %s; %s' % (first, out))
    elif s == 'verify':
        src = open(a.args[0], 'rb').read()
        V.use_image(src)
        f.enter_programming(); f.unlock(); f.load_driver(V.parse_vbf(dvbf('flashdrv')), 'production')
        bad = []
        for e in V.MEM_TABLE:
            c, want = f.range_crc(*e), V.crc16(V.to_file_form(e[0], src[e[0]:e[1]]))
            print('== 0x%05X-0x%05X CRC %04X %s' % (e[0], e[1] - 1, c, 'ok' if c == want else 'DIFFERS (want %04X)' % want))
            if c != want:
                bad.append(e)
        w = f.read_markers()
        print('== words 0xC000=%04X 0x5FFFE=%04X valid=%s' % (w[0], w[1], F.markers_valid(*w)))
        r = f.uds.request(b'\x10\x01'); F.expect(r, [0x50, 0x01], '10 01')
        r = f.uds.request(b'\x11\x01'); F.expect(r, [0x51, 0x01], '11 01')
        f.uds.keepalive_on = False
        return 1 if bad else 0
    elif s == 'flash':
        vbf, src, dump = (open(x, 'rb').read() for x in a.args[:3])
        confirm = (lambda p: True) if a.yes else (lambda p: input('erase now? type YES: ') == 'YES')
        p = f.flash(vbf, dvbf('flashdrv'), src, dump, allow_resume=a.resume, recovered=a.recovered,
                    confirm=confirm, guard_driver_vbf=dvbf('flashdrv_guard'))
        tr.sleep(3.0)
        f.check_after(p.tgt_pn)
    elif s == 'release-writ':
        f.release_writ_unchanged(dvbf('flashdrv'), open(a.args[0], 'rb').read())
    else:
        ap.error('unknown step %s' % s)
    return 0


if __name__ == '__main__':
    sys.exit(main())
