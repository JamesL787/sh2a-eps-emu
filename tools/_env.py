"""Imported first by every tool: puts sh2a_emu/ and tools/ on sys.path."""
import os, sys
_T = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(os.path.dirname(_T), "sh2a_emu"), _T):
    if _p not in sys.path: sys.path.insert(0, _p)
