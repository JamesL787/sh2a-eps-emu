#!/usr/bin/env python3
"""Every driver variant is exactly what build.py makes from flashdrv.s. No inputs needed.

The production and guard drivers are committed (.bin and .lst); the diagnostic and product-MAT variants are
built here only. All of them must match SHA256SUMS, which is also the flasher's allow-list (eps_vbf.DRIVER_ALLOW).
"""
import hashlib, os, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build

COMMITTED = ('flashdrv', 'flashdrv_guard')


def sums():
    out = {}
    for line in open(os.path.join(HERE, 'SHA256SUMS')):
        h, name = line.split()
        out[name[:-4]] = h
    return out


def test_sha256sums_lists_every_variant():
    assert set(sums()) == set(build.VARIANTS)


def test_every_variant_rebuilds_to_its_sha256():
    want = sums()
    for name in build.VARIANTS:
        blob, _ = build.build(name)
        assert hashlib.sha256(blob).hexdigest() == want[name], f'{name}: rebuild differs from SHA256SUMS'
    blob, _ = build.build('flashdrv')
    assert len(blob) == build.MAXSIZE


def test_committed_bins_rebuild_byte_for_byte():
    for name in COMMITTED:
        blob, a = build.build(name)
        with open(os.path.join(HERE, name + '.bin'), 'rb') as f:
            assert f.read() == blob, f'{name}.bin differs from a fresh build of flashdrv.s'
        with open(os.path.join(HERE, name + '.lst')) as f:
            assert f.read() == build.listing(blob, a, name), f'{name}.lst differs from a fresh build'


def test_selfcheck_passes_for_every_variant():
    import selfcheck
    with tempfile.TemporaryDirectory() as d:
        for name in build.VARIANTS:
            blob, _ = build.build(name)
            p = os.path.join(d, name + '.bin')
            with open(p, 'wb') as f:
                f.write(blob)
            assert selfcheck.main(p), name


if __name__ == '__main__':
    test_sha256sums_lists_every_variant(); test_every_variant_rebuilds_to_its_sha256()
    test_committed_bins_rebuild_byte_for_byte(); print('ok rebuild')
