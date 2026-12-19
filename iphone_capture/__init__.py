"""Passive USB diagnostics, independent of the driving entry points."""

from pathlib import Path

CAR = '172.16.11.1'
ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / 'runs' / 'iphone'


def check_private(path):
    resolved = path.resolve()
    if not resolved.is_relative_to(ROOT / 'runs'):
        raise ValueError('Only local paths under runs/ are accepted.')
    return resolved
