#!/usr/bin/env python3
"""flashdrv.bin and flashdrv.lst in the repository are exactly what build.py makes from flashdrv.s. No inputs needed."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build


def test_bin_rebuilds_byte_for_byte():
    blob, a = build.build()
    with open(os.path.join(HERE, 'flashdrv.bin'), 'rb') as f:
        assert f.read() == blob, 'flashdrv.bin differs from a fresh build of flashdrv.s'
    with open(os.path.join(HERE, 'flashdrv.lst')) as f:
        assert f.read() == build.listing(blob, a), 'flashdrv.lst differs from a fresh build'


def test_selfcheck_passes():
    import selfcheck
    assert selfcheck.main(os.path.join(HERE, 'flashdrv.bin'))


if __name__ == '__main__':
    test_bin_rebuilds_byte_for_byte(); print('ok rebuild')
