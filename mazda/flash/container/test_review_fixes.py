"""
Tests for the review fixes (container README, "Review fixes"): M1 double fault, M2 neighbour check, M3 diagnostic
ladder, M5 timing, L1 fresh-reset rule, L4 driver allow-list, L5 lock-bit escape. Offline, boot_model only.
"""
import hashlib
import os
import random
import struct
import time

import pytest

import boot_model as B
import eps_uds_flash as F
import eps_vbf as V
from test_flash import (CorruptOneTransfer, DRIVER_DIR, _sample, driver_bin, drv_vbf, flasher, guard_vbf,  # noqa: F401
                        model, patch_vbf, patched, stock, stock_path)

G0, G1 = V.GUARD
MARK = 0x5FFFE - G0


# ---- partial-erase patterns for the guard block (real cells are not all-or-nothing) ----------------
def _keep_marker(fn):
    def f(a, old):
        new = bytearray(fn(a, old))
        if a == G0:
            new[MARK:MARK + 2] = old[MARK:MARK + 2]
        return bytes(new)
    return f


PATTERNS = {
    'first_half': _keep_marker(lambda a, old: b'\xFF' * (len(old) // 2) + old[len(old) // 2:]),
    'random_pages': _keep_marker(lambda a, old: b''.join(
        b'\xFF' * 0x100 if random.Random(a ^ i).random() < 0.5 else old[i:i + 0x100] for i in range(0, len(old), 0x100))),
    'random_bytes': _keep_marker(lambda a, old: (lambda rng: bytes(
        0xFF if rng.random() < 0.3 else b for b in old))(random.Random(7))),
    'only_marker_kept': _keep_marker(lambda a, old: b'\xFF' * len(old)),
}


def coherent_or_not_valid(m, stock, patched):
    """The invariant: whatever the boot would start is a complete image."""
    if m.app_valid():
        return bytes(m.flash) in (stock, patched)
    return True


def first_fault_state(stock, pattern):
    """FF00 of the guard block cut mid-erase: "Writ" set, guard block partly erased, marker word intact."""
    img = bytearray(stock)
    img[G0:G1] = PATTERNS[pattern](G0, bytes(stock[G0:G1]))
    m = B.BootModel(bytes(img), writ=True)
    m.advance(0.5)
    return m


# ---- M1 ------------------------------------------------------------------------------------------
@pytest.mark.parametrize('pattern', sorted(PATTERNS))
def test_m1_hazard_exists_in_the_model(stock, patched, drv_vbf, pattern):
    """The old sequence (FF00 straight away on resume) opens the Writ-less window over valid words and damaged
    content: power lost there and the boot starts a damaged application."""
    m = first_fault_state(stock, pattern)
    assert m.state == 'boot' and m.writ
    f = flasher(m)
    f.enter_programming_boot()
    f.load_driver(V.parse_vbf(drv_vbf), 'production')
    m.kill = lambda req, i: 'mid_writ' if req[:4] == b'\x31\x01\xFF\x00' else None
    with pytest.raises(F.FlashError):
        f.ff00(G0, G1)
    m.kill = None
    m.power_on(); m.advance(m.t + 0.5)
    assert m.app_valid() and m.state == 'app' and bytes(m.flash) not in (stock, patched)


@pytest.mark.parametrize('pattern', sorted(PATTERNS))
def test_m1_resume_refuses_without_guard_and_succeeds_with_it(stock, patched, patch_vbf, drv_vbf, guard_vbf, pattern):
    m = first_fault_state(stock, pattern)
    before = bytes(m.flash)
    with pytest.raises(F.FlashError, match='guard_driver_vbf'):
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=True)
    assert m.writ and bytes(m.flash) == before and getattr(m, 'windows', 0) == 0
    m.power_off(); m.power_on(); m.advance(m.t + 0.5)
    flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=True, guard_driver_vbf=guard_vbf)
    m.advance(m.t + 0.5)
    assert bytes(m.flash) == patched and not m.writ and m.state == 'app'


def _resume_flow(stock, patch_vbf, drv_vbf, guard_vbf, pattern):
    m = first_fault_state(stock, pattern)
    seen = []
    m.kill = lambda req, i: seen.append((i, bytes(req[:4]))) or None
    flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=True, guard_driver_vbf=guard_vbf)
    base = first_fault_state(stock, pattern).req_index
    return [(i - base, r) for i, r in seen]


@pytest.mark.parametrize('pattern', ['first_half', 'only_marker_kept'])
def test_m1_double_fault_sweep(stock, patched, patch_vbf, drv_vbf, guard_vbf, pattern):
    """Second power loss at every sampled step of the resumed flash (guard init erase cut with the same partial
    pattern, Writ-less window of each FF00, every erase, download, verify): the boot never starts anything but a
    complete image, and a third run always reaches the target."""
    seen = _resume_flow(stock, patch_vbf, drv_vbf, guard_vbf, pattern)
    reqs = dict(seen)
    assert any(r == b'\x31\x01\x03\x01' for _, r in seen)
    rows = 0
    for idx in _sample(seen):
        phases = ('before', 'mid', 'after') + (('mid_writ',) if reqs[idx] == b'\x31\x01\xFF\x00' else ())
        for ph in phases:
            m = first_fault_state(stock, pattern)
            m.partial = PATTERNS[pattern]
            m.kill = (lambda k, p: (lambda req, i: p if i == k else None))(idx + m.req_index, ph)
            try:
                flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=True, guard_driver_vbf=guard_vbf)
            except F.FlashError:
                pass
            m.kill = None
            m.power_off(); m.power_on(); m.advance(m.t + 0.5)
            assert coherent_or_not_valid(m, stock, patched), (idx, reqs[idx].hex(), ph)
            rows += 1
            if m.app_valid() and bytes(m.flash) == patched:
                continue
            flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=not m.app_valid(), guard_driver_vbf=guard_vbf)
            assert bytes(m.flash) == patched and not m.writ
            assert not m.program_without_erase, (idx, ph, m.program_without_erase)   # manual review G6
    assert rows > 30


def test_m1_fresh_flash_with_nonblank_6008(stock, patched, patch_vbf, drv_vbf):
    """A non-blank, non-Writ 0x6008 (e.g. a cut Writ program) makes even the first FF00 erase the flag block. The
    window then sits over the complete source image: the boot starts the unchanged application."""
    m = B.BootModel(stock, df6008=b'Wr\xff\xff\xff\xff\xff\xff')
    m.advance(0.5)
    assert m.state == 'app'
    m.kill = lambda req, i: 'mid_writ' if req[:4] == b'\x31\x01\xFF\x00' else None
    with pytest.raises(F.FlashError):
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
    m.kill = None
    m.power_on(); m.advance(m.t + 0.5)
    assert m.app_valid() and bytes(m.flash) == stock and m.state == 'app'
    flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
    assert bytes(m.flash) == patched


def test_m1_marker_words_read_by_2byte_ff01(stock, drv_vbf):
    m = model(stock)
    f = flasher(m)
    f.enter_programming(); f.unlock(); f.load_driver(V.parse_vbf(drv_vbf), 'production')
    assert f.read_markers() == (0x4837, struct.unpack('>H', stock[0x5FFFE:0x60000])[0])
    assert F.markers_valid(*f.read_markers())


# ---- M2 ------------------------------------------------------------------------------------------
def test_m2_neighbour_changed_aborts_before_download(stock, patched, patch_vbf, drv_vbf):
    m = model(stock)
    p = F.Plan(patch_vbf, drv_vbf, stock)
    victim = {}
    real = m._erase

    def wide_erase(a, n):                           # erase block bigger than the table entry
        real(a, n)
        i = V.MEM_TABLE.index((a, a + n))
        nb = V.MEM_TABLE[i - 1]
        if nb not in p.erase:
            victim['e'] = nb
            real(nb[0], nb[1] - nb[0])
    m._erase = wide_erase
    data_34 = []
    m.kill = lambda req, i: data_34.append(req) if req[:1] == b'\x34' and struct.unpack('>I', req[3:7])[0] < 0x60000 else None
    with pytest.raises(F.FlashError, match='neighbour'):
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
    assert victim and not data_34 and m.writ and m.state == 'boot'


# ---- M3 ------------------------------------------------------------------------------------------
def _diag_vbfs():
    return [V.build_driver_vbf(driver_bin('flashdrv_diag_s%d' % k)) for k in range(1, 8)]


@pytest.mark.parametrize('fails_at', [None, 1, 4, 7, 8])
def test_m3_diag_ladder(stock, drv_vbf, fails_at):
    m = model(stock)
    m.init_fails_at = fails_at
    first, out = flasher(m).diagnose_init(_diag_vbfs(), drv_vbf)
    assert first == fails_at
    assert out[-1] == ((fails_at, 'NRC 22') if fails_at else (8, 'ok'))
    assert bytes(m.flash) == stock and not m.writ and getattr(m, 'windows', 0) == 0


def test_m3_ff00_refused_with_diag_driver(stock):
    m = model(stock)
    f = flasher(m)
    f.enter_programming(); f.unlock()
    f.load_driver(V.parse_vbf(_diag_vbfs()[2]), 'diag:3')
    with pytest.raises(F.FlashError, match='FF00 refused'):
        f.ff00(0x10000, 0x20000)
    assert not m.writ                                       # nothing sent
    with pytest.raises(F.NegativeResponse) as e:            # the model refuses it too (as the policy window does)
        f.uds.request(b'\x31\x01\xFF\x00' + struct.pack('>II', 0x10000, 0x10000))
    assert e.value.nrc == 0x72 and bytes(m.flash) == stock and m.writ


def test_m3_flash_refuses_diag_driver(stock, patch_vbf):
    with pytest.raises(F.FlashError, match='production driver'):
        F.Plan(patch_vbf, _diag_vbfs()[0], stock)


# ---- M5 ------------------------------------------------------------------------------------------
def test_m5_p2star_default():
    import inspect
    assert inspect.signature(F.Uds.__init__).parameters['p2star_s'].default == 4.0


class HwWrap(F.Transport):
    """A 'hardware' transport around the model (hardware = True by default)."""
    def __init__(self, m):
        self.m = m

    def send(self, a, d):
        self.m.send(a, d)

    def recv(self, t):
        return self.m.recv(t)

    def now(self):
        return self.m.now()

    def sleep(self, s):
        self.m.sleep(s)


def test_m5_confirm_keeps_s3_alive(stock, patched, patch_vbf, drv_vbf):
    m = model(stock)
    t = {}

    def slow_confirm(p):
        t['0'] = m.now()
        time.sleep(0.3)                     # a human reading the plan; emulated time runs on meanwhile
        t['1'] = m.now()
        return True
    F.EpsFlasher(HwWrap(m), log_sink=None).flash(patch_vbf, drv_vbf, stock, stock, confirm=slow_confirm)
    assert bytes(m.flash) == patched


# ---- L1 ------------------------------------------------------------------------------------------
def test_l1_resume_needs_a_reset(stock, patched, patch_vbf, drv_vbf):
    m = model(stock)
    with pytest.raises(F.FlashError, match='transfer CRC mismatch'):
        flasher(CorruptOneTransfer(m)).flash(patch_vbf, drv_vbf, stock, stock)
    assert m.state == 'boot' and m.session == 2
    with pytest.raises(F.FlashError, match='power-cycle'):
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=True)
    m.power_off(); m.power_on(); m.advance(m.t + 0.5)
    flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=True)
    assert bytes(m.flash) == patched


# ---- L4 ------------------------------------------------------------------------------------------
def test_l4_allow_list_matches_built_drivers():
    sums = dict(reversed(l.split()) for l in open(os.path.join(DRIVER_DIR, 'SHA256SUMS')))
    assert {v[0] for v in V.DRIVER_ALLOW.values()} == set(sums)
    for sha, (name, role, part) in V.DRIVER_ALLOW.items():
        assert sums[name] == sha == hashlib.sha256(driver_bin(name[:-4])).hexdigest()
        assert len(driver_bin(name[:-4])) <= V.DRIVER_MAX


def test_l4_unknown_driver_refused(stock, patch_vbf):
    with pytest.raises(V.BuildError, match='allow-list'):
        V.build_driver_vbf(F._dummy_driver())
    test_vbf = V.build_driver_vbf(F._dummy_driver(), test_only=True)
    with pytest.raises(F.FlashError, match='allow-list'):
        F.Plan(patch_vbf, test_vbf, stock)
    with pytest.raises(F.FlashError, match='hardware'):
        F.EpsFlasher(HwWrap(model(stock)), allow_test_driver=True)
    assert F.EpsFlasher(model(stock), allow_test_driver=True)


def test_l4_panda_transport_is_hardware():
    src = open(os.path.join(os.path.dirname(__file__), 'transport_panda.py')).read()     # text only, never imported
    assert 'hardware = True' in src and F.Transport.hardware is True and B.BootModel.hardware is False


# ---- L5 ------------------------------------------------------------------------------------------
def _writ_stuck(img):
    m = B.BootModel(img, writ=True)
    m.advance(0.5)
    return m


def test_l5_release_writ_unchanged(stock, drv_vbf):
    m = _writ_stuck(stock)
    assert m.state == 'boot'
    flasher(m).release_writ_unchanged(drv_vbf, stock)
    m.advance(m.t + 0.5)
    assert not m.writ and m.state == 'app' and bytes(m.flash) == stock and getattr(m, 'windows', 0) == 0


def test_l5_refuses_when_an_entry_differs(stock, drv_vbf):
    img = bytearray(stock)
    img[0x10100] ^= 0xFF
    m = _writ_stuck(bytes(img))
    with pytest.raises(F.FlashError, match='differs from the source'):
        flasher(m).release_writ_unchanged(drv_vbf, stock)
    assert m.writ and bytes(m.flash) == bytes(img)


# ---- manual review (../driver/DESIGN.md 12.2) --------------------------------------------------------
def test_g6_no_program_without_erase_in_session(stock, drv_vbf):
    """A 34 to a block that was not FF00'd in this boot session is refused by the flasher before it is sent."""
    m = model(stock)
    f = flasher(m)
    f.enter_programming(); f.unlock(); f.load_driver(V.parse_vbf(drv_vbf), 'production')
    a, b = 0x10000, 0x20000
    with pytest.raises(F.FlashError, match='not erased in this session'):
        f.download(a, V.to_file_form(a, stock[a:b]), V.crc16(V.to_file_form(a, stock[a:b])), 'x')
    assert not m.program_without_erase and bytes(m.flash) == stock


def test_g6_resume_reerases_completed_blocks(stock, patched, patch_vbf, drv_vbf):
    """Cut after 0x10000 was fully written (its CRC already reads target): the resume still FF00s it before
    writing it again, so no page is ever programmed twice without an erase in between."""
    m = model(stock)
    p = F.Plan(patch_vbf, drv_vbf, stock)
    target_blocks = [a for a, _ in p.data]
    # kill right after the 37 that closes the second written block
    n37 = []
    def killer(req, i):
        if req[:1] == b'\x37':
            n37.append(i)
            if len(n37) == 3:                        # driver, first block, second block
                return 'after'
        return None
    m.kill = killer
    with pytest.raises(F.FlashError):
        flasher(m).flash(patch_vbf, drv_vbf, stock, stock)
    m.kill = None
    m.power_off(); m.power_on(); m.advance(m.t + 0.5)
    c0 = dict(m.pe_cycles)
    flasher(m).flash(patch_vbf, drv_vbf, stock, stock, allow_resume=True)
    assert bytes(m.flash) == patched and not m.program_without_erase
    assert all(m.pe_cycles[a] == c0.get(a, 0) + 1 for a in target_blocks)       # every written block erased again


def test_g5_cycle_manifest(stock, patched, patch_vbf, drv_vbf, tmp_path):
    import json
    man = str(tmp_path / 'unit.json')
    m = model(stock)
    F.EpsFlasher(m, log_sink=None, manifest_path=man).flash(patch_vbf, drv_vbf, stock, stock)
    c1 = json.load(open(man))['erase_cycles']
    p = F.Plan(patch_vbf, drv_vbf, stock)
    assert c1 == {'0x%05X' % a: 1 for a, _ in p.erase} == {'0x%05X' % a: v for a, v in m.pe_cycles.items()}
    m2 = model(stock)                                        # same unit again (the manifest belongs to the unit)
    F.EpsFlasher(m2, log_sink=None, manifest_path=man).flash(patch_vbf, drv_vbf, stock, stock)
    assert set(json.load(open(man))['erase_cycles'].values()) == {2}
    m3 = model(stock)
    with pytest.raises(F.FlashError, match='erase cycles'):
        F.EpsFlasher(m3, log_sink=None, manifest_path=man, max_cycles=2).flash(patch_vbf, drv_vbf, stock, stock)
    assert bytes(m3.flash) == stock and not m3.writ             # refused before the first FF00


@pytest.mark.parametrize('device', ['R5F72A07', 'R5F72A08', 'R5F72A06'])
def test_pim_identify_device(stock, device):
    m = model(stock)
    m.device = device
    f = flasher(m)
    f.enter_programming(); f.unlock()
    pim = [V.build_driver_vbf(driver_bin('flashdrv_diag_pim0%d' % k)) for k in (7, 8)]
    got = f.identify_device(*pim)
    assert got == (device if device != 'R5F72A06' else 'other')
    assert bytes(m.flash) == stock and not m.writ and getattr(m, 'windows', 0) == 0


def test_guard_variant_has_no_write(stock, guard_vbf):
    m = model(stock)
    f = flasher(m)
    f.enter_programming(); f.unlock()
    f.load_driver(V.parse_vbf(guard_vbf), 'guard')
    with pytest.raises(F.FlashError, match='FF00 refused'):
        f.ff00(0x10000, 0x20000)


def test_same_content_rehearsal_30000(stock):
    """FIRST_CONTACT step: rewrite 0x30000 (+ the guard block) with identical content; all nine entries unchanged."""
    vb = V.build_app_vbf(stock, stock, blocks=[0x30000])
    p = F.Plan(vb, V.build_driver_vbf(driver_bin('flashdrv')), stock)
    assert [a for a, _ in p.erase] == [0x50000, 0x30000] and [a for a, _ in p.data] == [0x30000, 0x50000]
    m = model(stock)
    flasher(m).flash(vb, V.build_driver_vbf(driver_bin('flashdrv')), stock, stock)
    assert bytes(m.flash) == stock and not m.writ and not m.program_without_erase
    with pytest.raises(V.BuildError):
        V.build_app_vbf(stock, stock)
