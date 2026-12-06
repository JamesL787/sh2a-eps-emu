"""pytest: VBF builder + UDS flasher against boot_model. Offline; no hardware.

    python3 -m pytest -q mazda/flash/container            # stand-in images (synth.py), no inputs needed
    SH2A_IMAGE=... python3 -m pytest -q mazda/flash/container   # the same tests on your image

`stock` is SH2A_IMAGE if set, else synth.synthetic_image(); `patched` is synth.make_target(stock) (F188 revision
letter Z and a spare word changed, checksums resealed). Set MAZDA_TARGET_IMAGE to use another target of your own.
"""
import hashlib
import os
import struct
import sys
import zlib

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eps_vbf as V  # noqa: E402
import eps_uds_flash as F  # noqa: E402
import boot_model as B  # noqa: E402
import fix_checksums as fc  # noqa: E402
import image_secrets  # noqa: E402
import inputs  # noqa: E402
import synth  # noqa: E402

DIFF = [(0x10000, 0x20000), (0x30000, 0x40000), (0x50000, 0x60000)]


# ---- fixtures ------------------------------------------------------------------------------------
@pytest.fixture(scope='session')
def stock_path(tmp_path_factory):
    p = inputs.path('SH2A_IMAGE')
    if p:
        return p
    out = tmp_path_factory.mktemp('s') / 'synthetic.bin'
    out.write_bytes(synth.synthetic_image())
    return str(out)


@pytest.fixture(scope='session')
def stock(stock_path):
    return open(stock_path, 'rb').read()


@pytest.fixture(scope='session')
def patched(stock):
    p = inputs.path('MAZDA_TARGET_IMAGE')
    return open(p, 'rb').read() if p else synth.make_target(stock)


DRIVER_DIR = os.path.join(HERE, '..', 'driver')


def driver_bin(name):
    return open(os.path.join(DRIVER_DIR, name + '.bin'), 'rb').read()


@pytest.fixture(scope='session')
def drv_vbf():
    """The allow-listed production driver (../driver/flashdrv.bin). The model emulates it by role."""
    return V.build_driver_vbf(driver_bin('flashdrv'))


@pytest.fixture(scope='session')
def guard_vbf():
    return V.build_driver_vbf(driver_bin('flashdrv_guard'))


@pytest.fixture(scope='session')
def patch_vbf(stock, patched):
    return V.build_app_vbf(stock, patched)


@pytest.fixture(scope='session')
def restore_vbf(stock, patched):
    return V.build_app_vbf(patched, stock)


def model(img, **kw):
    m = B.BootModel(img, **kw)
    m.advance(0.5)
    return m


def flasher(m):
    img = getattr(m, 'flash', None)                                 # key from the unit's own boot block
    return F.EpsFlasher(m, log_sink=None, image=bytes(img) if img is not None else None)


def with_changes(img, changes):
    """Change bytes and re-seal the checksums (a plausible other unit)."""
    b = bytearray(img)
    for a, v in changes.items():
        b[a] = v
    return fc.fix(b)


# ---- builder -------------------------------------------------------------------------------------
def test_target_diff(stock, patched):
    assert V.diff_entries(stock, patched) == DIFF
    assert not V.image_problems(stock, 'stock') and not V.image_problems(patched, 'target')


def test_cipher_comes_from_the_image(stock):
    s = V.use_image(stock)
    assert isinstance(s, image_secrets.ImageSecrets)
    data = bytes(range(256)) * 4
    assert V.to_file_form(0x20000, data) == bytes(s.enc(b) for b in data)
    assert V.to_flash_form(0x20000, V.to_file_form(0x20000, data)) == data
    assert fc.transfer_crc(stock, 0x20000, 0x400, s.enc) == V.crc16(V.to_file_form(0x20000, stock[0x20000:0x20400]))


def test_block_order(stock, patched):
    erase, data = V.plan(stock, patched)
    assert erase == [V.GUARD, (0x10000, 0x20000), (0x30000, 0x40000)]
    assert data == [(0x10000, 0x20000), (0x30000, 0x40000), V.GUARD]
    erase, data = V.plan(stock, patched, 'full')
    assert len(data) == 7 and erase[0] == V.GUARD and data[-1] == V.GUARD
    assert data[0] == (0xC000, 0xE000)


def test_vbf_roundtrip(patch_vbf, stock, patched):
    s = image_secrets.ImageSecrets(stock)
    v = V.parse_vbf(patch_vbf)
    assert [(a, a + len(d)) for a, d, _ in v.blocks] == DIFF
    for a, d, c in v.blocks:
        assert image_secrets.crc16(d) == c
        assert fc.transfer_crc(patched, a, len(d), s.enc) == c                 # independent CRC + cipher path
        assert bytes(s.dec(x) for x in d[:4096]) == patched[a:a + 4096]          # per-byte routine
        assert V.to_flash_form(a, d) == patched[a:a + len(d)]
    hdr_end = patch_vbf.index(b'file_checksum')
    body = patch_vbf[patch_vbf.index(b'}', hdr_end) + 1:]
    assert int(v.fields['file_checksum'], 16) == zlib.crc32(body)
    assert v.fields['ecu_address'] == '0x730' and v.part == 'KSD5-3210X-Z-00'
    assert v.erase_list() == [V.GUARD, (0x10000, 0x20000), (0x30000, 0x40000)]
    assert v.sha('from') == hashlib.sha256(stock).hexdigest() and v.sha('to') == hashlib.sha256(patched).hexdigest()


def test_ccp_area_plain_form(stock):
    s = V.use_image(stock)
    data = bytes(range(256)) * 2
    assert V.to_file_form(0xBF00, data)[:0x100] == data[:0x100]          # 0xBF00-0xBFFF plain
    assert V.to_file_form(0xBF00, data)[0x100:] == s.enc_bytes(data[0x100:])
    assert V.to_flash_form(0xBF00, V.to_file_form(0xBF00, data)) == data


def test_builder_refusals(stock, patched):
    with pytest.raises(V.BuildError, match='identical'):
        V.build_app_vbf(stock, stock)
    bad = bytearray(patched); bad[0x1D132] ^= 1                              # CRC-32 B no longer matches
    with pytest.raises(V.BuildError, match='CRC-32'):
        V.build_app_vbf(stock, bad)
    bad = bytearray(patched); bad[0x5FF80] ^= 1
    with pytest.raises(V.BuildError, match='SUM'):
        V.build_app_vbf(stock, bad)
    boot = bytearray(patched); boot[0x100] ^= 1
    with pytest.raises(V.BuildError, match='boot block'):
        V.build_app_vbf(stock, bytes(boot))
    # wrong validity word, checksums sealed around it
    w = bytearray(patched); struct.pack_into('>H', w, 0x5FFFE, 0x1234)
    for a, b, at in fc.CRC_BLOCKS:
        struct.pack_into('>I', w, at, fc.crc32_stored(w, a, b))
    struct.pack_into('>H', w, fc.SUM_AT, fc.sum16(w))
    with pytest.raises(V.BuildError, match='0x5FFFE'):
        V.build_app_vbf(stock, bytes(w))
    # every table entry differs -> 9 downloads
    many = with_changes(patched, {a + 0x100: 0x5A for a, _ in V.MEM_TABLE})
    with pytest.raises(V.BuildError, match='CCP kernel'):
        V.build_app_vbf(stock, many)
    with pytest.raises(V.BuildError, match='downloads'):
        V.build_app_vbf(stock, many, allow_ccp_block=True)
    with pytest.raises(V.BuildError, match='header'):
        V.build_driver_vbf(b'\x02\x00\x50\x22' + bytes(0x40))
    with pytest.raises(V.BuildError, match='size'):
        V.build_driver_vbf(F._dummy_driver() + bytes(0x800), test_only=True)


def test_plan_refuses_block_outside_table(stock, drv_vbf):
    lines = ['vbf_version = 2.4;', 'header {', '    ecu_address = 0x730;',
             '    erase = { { 0x00050000, 0x00000100 } };']
    for addr in (0x50000, 0x60000):
        vb = V._assemble(lines, [(addr, b'\xFF' * 0x100)])
        with pytest.raises(F.FlashError, match='memory-table entry'):
            F.Plan(vb, drv_vbf, stock)


# ---- flashing through the model ------------------------------------------------------------------
def test_flash_stock_to_patched(stock, patched, patch_vbf, drv_vbf):
    m = model(stock)
    f = flasher(m)
    f.flash(patch_vbf, drv_vbf, stock, stock)
    assert bytes(m.flash) == patched
    assert not m.writ
    m.sleep(1.0)
    assert m.state == 'app' and f.check_after('KSD5-3210X-Z-00')


def test_flash_patched_to_stock(stock, patched, restore_vbf, drv_vbf):
    m = model(patched)
    flasher(m).flash(restore_vbf, drv_vbf, patched, patched)
    assert bytes(m.flash) == stock
    m.sleep(1.0)
    assert m.state == 'app'


def test_flash_full_mode(stock, patched, drv_vbf):
    vb = V.build_app_vbf(stock, patched, 'full')
    m = model(stock)
    flasher(m).flash(vb, drv_vbf, stock, stock)
    assert bytes(m.flash) == patched


def test_dry_run_cli(tmp_path, stock_path, patch_vbf, capsys):
    p = tmp_path / 'p.vbf'; p.write_bytes(patch_vbf)
    rc = F.main(['--dry-run', '--vbf', str(p), '--source', stock_path, '--target-dump', stock_path, '--dummy-driver'])
    out = capsys.readouterr().out
    assert rc == 0 and 'model flash equals target image: True' in out and 'TX 730' in out


def test_dry_run_recover_cli(stock_path, monkeypatch, capsys):
    monkeypatch.setenv('SH2A_IMAGE', stock_path)
    assert F.main(['--dry-run-recover']) == 0


# ---- target dump (unit not proven identical to the base image) -----------------------------------
def test_refuses_dump_differing_in_erased_block(stock, patch_vbf, drv_vbf):
    unit = with_changes(stock, {0x58000: stock[0x58000] ^ 0xFF})          # inside the guard block
    m = model(unit)
    f = flasher(m)
    with pytest.raises(F.FlashError, match='differs from the VBF source in 0x50000') as e:
        f.flash(patch_vbf, drv_vbf, stock, unit)
    assert not e.value.erased and m.frames_in == 0 and bytes(m.flash) == unit


def test_refuses_missing_or_bad_dump(stock, patch_vbf, drv_vbf):
    m = model(stock)
    for dump in (None, stock[:0x40000], bytearray(stock[:0x10000]) + bytes([stock[0x10000] ^ 1]) + stock[0x10001:]):
        with pytest.raises(F.FlashError):
            flasher(m).flash(patch_vbf, drv_vbf, stock, dump)
    assert m.frames_in == 0


def test_online_preflight_refuses_unit_differing_outside_vbf(stock, patch_vbf, drv_vbf):
    """Stale or wrong dump (says stock) while the unit differs in 0x20000: the offline dump check
    passes, the FF01 pre-flight over all 9 entries refuses before any erase."""
    unit = with_changes(stock, {0x28000: stock[0x28000] ^ 0xFF})
    m = model(unit)
    with pytest.raises(F.FlashError, match='0x20000-0x2FFFF holds unexpected content') as e:
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
    assert not e.value.erased and bytes(m.flash) == unit and not m.writ


def test_unit_dump_with_own_content(stock, patched, drv_vbf):
    """A unit whose flash differs from the base image: build its own containers from its dump."""
    unit = with_changes(stock, {0x58000: stock[0x58000] ^ 0xFF, 0x12345: stock[0x12345] ^ 0x0F})
    tgt = synth.make_target(unit)
    pv, rv = V.build_app_vbf(unit, tgt), V.build_app_vbf(tgt, unit)
    assert V.diff_entries(unit, tgt) == DIFF
    m = model(unit)
    flasher(m).flash(pv, drv_vbf, unit, unit)
    assert bytes(m.flash) == tgt
    m.sleep(1.0)
    flasher(m).flash(rv, drv_vbf, tgt, tgt)
    assert bytes(m.flash) == unit
    # the stock-built VBF must refuse this unit
    with pytest.raises(F.FlashError, match='differs from the VBF source'):
        flasher(model(unit)).flash(V.build_app_vbf(stock, patched), drv_vbf, stock, unit)


def test_builder_refuses_broken_dump(stock, patched):
    bad = bytearray(stock); bad[0x30000] ^= 1
    with pytest.raises(V.BuildError, match='SUM'):
        V.build_app_vbf(bytes(bad), patched)


# ---- negative paths ------------------------------------------------------------------------------
class CorruptOneTransfer(F.Transport):
    """Flips one bit in the 5th consecutive frame of the first 36 after the first erase request."""

    def __init__(self, inner):
        self.i, self.armed, self.ff36, self.cf, self.done = inner, False, False, 0, False

    def send(self, arb_id, data):
        d = bytearray(data)
        if not self.done:
            if d[:6] == bytes([0x10, 0x0C, 0x31, 0x01, 0xFF, 0x00]):
                self.armed = True
            elif self.armed and d[0] == 0x14 and d[2] == 0x36:
                self.ff36 = True
            elif self.ff36 and d[0] >> 4 == 2:
                self.cf += 1
                if self.cf == 5:
                    d[3] ^= 0x01
                    self.done = True
        self.i.send(arb_id, bytes(d))

    def recv(self, t):
        return self.i.recv(t)

    def now(self):
        return self.i.now()

    def sleep(self, s):
        self.i.sleep(s)


def test_corrupted_block_aborts_and_resume(stock, patched, patch_vbf, drv_vbf):
    m = model(stock)
    with pytest.raises(F.FlashError, match='transfer CRC mismatch') as e:
        flasher(CorruptOneTransfer(m)).flash(patch_vbf, drv_vbf, stock, stock)
    assert e.value.erased and m.writ and m.state == 'boot'
    m.power_off(); m.power_on(); m.advance(m.t + 0.5)
    assert m.state == 'boot' and m.session == 1                   # stays in boot after any reset
    with pytest.raises(F.FlashError, match='in boot'):
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock)        # resume must be asked for
    flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=True)
    assert bytes(m.flash) == patched


def test_interrupted_after_erase(stock, patched, patch_vbf, drv_vbf):
    m = model(stock)
    m.kill = lambda req, i: 'after' if req[:4] == b'\x31\x01\xFF\x00' else None
    with pytest.raises(F.Timeout):
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
    m.kill = None
    m.power_on(); m.advance(m.t + 0.5)
    assert m.state == 'boot' and m.writ and not m.app_valid()
    flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=True)
    assert bytes(m.flash) == patched and not m.writ


class WrongKey(F.EpsFlasher):
    def unlock(self):
        r = self.uds.request(b'\x27\x01')
        key = bytes(x ^ 0xFF for x in V.secrets().key(r[2:5]))
        self.uds.request(b'\x27\x02' + key)


def test_wrong_key(stock, patch_vbf, drv_vbf):
    m = model(stock)
    with pytest.raises(F.NegativeResponse) as e:
        WrongKey(m, log_sink=None).flash(patch_vbf, drv_vbf, stock, stock)
    assert e.value.nrc == 0x35 and m.sec == 0 and bytes(m.flash) == stock and not m.writ


def _boot_unlocked(img, **kw):
    m = model(img, **kw)
    f = flasher(m)
    f.enter_programming(); f.unlock()
    return m, f


def test_outside_table_nrc(stock, drv_vbf):
    m, f = _boot_unlocked(stock)
    d = V.parse_vbf(drv_vbf).blocks[0][1]
    f.download(V.DRIVER_ADDR, d, V.crc16(d), 'driver')
    f.uds.request(b'\x31\x01\x03\x01\x00\x00\x00\x00')
    for req in (b'\x34\x00\x44' + struct.pack('>II', 0x60000, 0x100),
                b'\x34\x00\x44' + struct.pack('>II', 0x0, 0x100),
                b'\x31\x01\xFF\x00' + struct.pack('>II', 0x0, 0x8000),
                b'\x31\x01\xFF\x00' + struct.pack('>II', 0x5FF00, 0x200)):
        with pytest.raises(F.NegativeResponse) as e:
            f.uds.request(req)
        assert e.value.nrc == 0x31
    assert bytes(m.flash) == stock and m.writ        # real KJ01 boot: FF00 programs "Writ" before its range check


def test_driver_download_rules(stock):
    m, f = _boot_unlocked(stock)
    with pytest.raises(F.NegativeResponse) as e:                  # mode 1: only 0xFFF80000, <= 0x800
        f.uds.request(b'\x34\x00\x44' + struct.pack('>II', 0xFFF80000, 0x801))
    assert e.value.nrc == 0x31
    with pytest.raises(F.NegativeResponse) as e:                  # erase before driver init
        f.uds.request(b'\x31\x01\xFF\x00' + struct.pack('>II', 0x10000, 0x10000))
    assert e.value.nrc == 0x22


def test_s3_expiry_before_erase(stock):
    m, f = _boot_unlocked(stock)
    m.sleep(5.5)
    assert m.state == 'app'                                       # reset, app valid, window passed
    with pytest.raises(F.NegativeResponse) as e:
        f.uds._request(b'\x27\x01', 0.5)
    assert e.value.nrc == 0x7F


def test_s3_expiry_after_erase(stock, drv_vbf):
    m, f = _boot_unlocked(stock)
    d = V.parse_vbf(drv_vbf).blocks[0][1]
    f.download(V.DRIVER_ADDR, d, V.crc16(d), 'driver')
    f.uds.request(b'\x31\x01\x03\x01\x00\x00\x00\x00')
    f.uds.request(b'\x31\x01\xFF\x00' + struct.pack('>II', 0x50000, 0x10000))
    m.sleep(5.5)
    assert m.state == 'boot' and m.session == 1 and m.writ


def test_keepalive_holds_session(stock):
    m, f = _boot_unlocked(stock)
    f.uds.idle(20.0)
    assert m.state == 'boot' and m.session == 2 and m.sec == 2
    m.sleep(4.0); f.uds.request(b'\x3E\x00'); m.sleep(4.0)        # gap < 5 s each
    assert m.session == 2


def test_functional_tester_present_reloads_s3(stock):
    m, f = _boot_unlocked(stock)
    for _ in range(4):
        m.sleep(3.0); f.uds.tp.send_func(b'\x3E\x80')
    assert m.state == 'boot' and m.session == 2


def test_app_refuses_programming(stock, patch_vbf, drv_vbf):
    m = model(stock, app_conditions_ok=False)
    with pytest.raises(F.NegativeResponse) as e:
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
    assert e.value.nrc == 0x22 and m.state == 'app' and bytes(m.flash) == stock


def test_refuses_wrong_part_number(stock, patched, patch_vbf, drv_vbf):
    m = model(patched)
    with pytest.raises(F.FlashError, match='reports KSD5-3210X-Z-00'):
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
    assert bytes(m.flash) == patched and m.state == 'app'


def test_0304_invalid_does_not_reset(stock, patch_vbf, drv_vbf):
    m = model(stock)
    real = m.app_valid
    m.app_valid = lambda: False if m.writ is False and m.session == 2 else real()
    with pytest.raises(F.FlashError, match='0304 reports'):
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
    assert m.state == 'boot' and m.session == 2                   # no 11 01 sent


def test_seg_limit(stock):
    m, f = _boot_unlocked(stock)
    d = F._dummy_driver()
    f.download(V.DRIVER_ADDR, d, V.crc16(d), 'driver')
    f.uds.request(b'\x31\x01\x03\x01\x00\x00\x00\x00')
    for a, b in V.MEM_TABLE[:7]:
        f.uds.request(b'\x31\x01\xFF\x00' + struct.pack('>II', a, b - a))
        f.erased_session.add(a)                                   # raw FF00 above, bypassing f.ff00()
        f.download(a, V.to_file_form(a, stock[a:b]), V.crc16(V.to_file_form(a, stock[a:b])), hex(a))
    with pytest.raises(F.NegativeResponse) as e:                  # 9th 34 of the session
        f.uds.request(b'\x34\x00\x44' + struct.pack('>II', 0x40000, 0x10000))
    assert e.value.nrc == 0x31                                    # real KJ01 boot (emulator); was 0x70


def test_recovery_window_with_crashed_app(stock, patched, patch_vbf, drv_vbf):
    """Valid words but an app that never answers: spam 10 02 through a power cycle, land in boot."""
    m = B.BootModel(stock, app_alive=False, powered=False)
    m.schedule_power_on(1.0)
    assert F.recover(m, timeout_s=5.0, log_sink=None)
    assert m.state == 'boot' and m.session == 2
    flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=True, recovered=True)
    assert bytes(m.flash) == patched


def test_window_closes_without_request(stock):
    m = B.BootModel(stock, powered=False)
    m.schedule_power_on(0.1)
    m.sleep(0.2)
    assert m.state == 'app'


# ---- interruption sweep --------------------------------------------------------------------------
def _flow_requests(stock, patch_vbf, drv_vbf):
    m = model(stock)
    seen = []
    m.kill = lambda req, i: seen.append((i, bytes(req[:4]))) or None
    flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
    return seen


def _sample(seen):
    """Every request except 36 TransferData; of those the first, middle and last of each block."""
    out, run = [], []
    for i, r in seen + [(None, b'')]:
        if r[:1] == b'\x36':
            run.append(i)
            continue
        if run:
            out += sorted({run[0], run[len(run) // 2], run[-1]})
            run = []
        if i is not None:
            out.append(i)
    return out


def test_interruption_sweep(stock, patched, patch_vbf, drv_vbf, guard_vbf):
    """Power loss at every step of stock -> patched: after power-up the ECU either runs an image that is
    byte-identical to the source or the target, or it stays in boot; and a resumed flash always ends
    at the target."""
    seen = _flow_requests(stock, patch_vbf, drv_vbf)
    reqs = dict(seen)
    rows = []
    for idx in _sample(seen):
        phases = ('before', 'mid', 'after') + (('mid_writ',) if reqs[idx] == b'\x31\x01\xFF\x00' else ())
        for ph in phases:
            m = model(stock)
            m.kill = (lambda k, p: (lambda req, i: p if i == k else None))(idx + m.req_index, ph)
            with pytest.raises(F.FlashError):
                flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
            m.kill = None
            m.power_on(); m.advance(m.t + 0.5)
            valid = m.app_valid()
            img = bytes(m.flash)
            content = 'source' if img == stock else 'target' if img == patched else 'mixed'
            rows.append((idx, reqs[idx].hex(), ph, m.writ, valid, content))
            if valid:
                assert content in ('source', 'target'), rows[-1]
                assert m.state == 'app'
            else:
                assert m.state == 'boot'
            if content == 'target' and valid:
                continue
            flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=not valid, guard_driver_vbf=guard_vbf)
            assert bytes(m.flash) == patched
            assert not m.program_without_erase, (idx, ph)      # manual review G6: re-erased before any rewrite
    # the Writ-less window inside a later FF00 is covered by the erased guard block
    assert any(r[2] == 'mid_writ' and not r[3] and not r[4] and r[5] == 'mixed' for r in rows)
    with open(os.path.join(os.environ.get('SWEEP_OUT', os.devnull)), 'w') as fh:
        for r in rows:
            fh.write('%4d %-8s %-8s writ=%d valid=%d %s\n' % r)


def test_panda_transport_refuses_without_env(monkeypatch):
    monkeypatch.delenv('EPS_FLASH_I_HAVE_A_BENCH_UNIT', raising=False)
    import transport_panda
    with pytest.raises(RuntimeError, match='refusing'):
        transport_panda.PandaTransport(bus=0)      # raises before `import panda`
