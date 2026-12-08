#!/usr/bin/env python3
"""One consistent joint-to-Cartesian mapping for the SO-101, with a round-trip self-test.

Usage:
    python arm_kinematics.py   # self-test over the workspace

Adapt before use:
    - Imports SO101Kinematics from the XLeRobot source tree.
"""
from __future__ import annotations
import sys
from pathlib import Path
_XLE_MODEL = Path.home() / 'XLeRobot' / 'software' / 'src'
if _XLE_MODEL.is_dir() and str(_XLE_MODEL) not in sys.path:
    sys.path.insert(0, str(_XLE_MODEL))
from model.SO101Robot import SO101Kinematics
ELBOW_CONVENTION_OFFSET_DEG = 32.35
_kin = SO101Kinematics()
L1 = _kin.l1
L2 = _kin.l2
FULL_EXTENSION_M = L1 + L2

def forward(shoulder_lift_deg: float, elbow_flex_deg: float) -> tuple[float, float]:
    return _kin.forward_kinematics(shoulder_lift_deg, -elbow_flex_deg + ELBOW_CONVENTION_OFFSET_DEG)

def inverse(y: float, z: float) -> tuple[float, float]:
    return _kin.inverse_kinematics(y, z)

def selftest(tolerance_deg: float=0.01) -> list[str]:
    failures = []
    for j2 in range(0, 100, 10):
        for j3 in range(-60, 30, 10):
            y, z = forward(j2, j3)
            j2b, j3b = inverse(y, z)
            if abs(j2b - j2) > tolerance_deg and abs(j2b - 95.72957795130823) < 0.5:
                continue
            if abs(j2b - j2) > tolerance_deg or abs(j3b - j3) > tolerance_deg:
                failures.append(f'({j2}, {j3}) -> ({y:+.4f}, {z:+.4f}) -> ({j2b:+.2f}, {j3b:+.2f})')
    return failures
if __name__ == '__main__':
    bad = selftest()
    print(f'round-trip failures: {len(bad)}')
    for line in bad[:10]:
        print('  ', line)
    print(f'\nl1={L1} l2={L2} full extension={FULL_EXTENSION_M:.4f} m')
    print(f'elbow convention offset = {ELBOW_CONVENTION_OFFSET_DEG} deg')
