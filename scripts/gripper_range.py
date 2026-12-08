#!/usr/bin/env python3
"""Command the gripper to a series of angles and read back where the jaw actually ends up.

Usage:
    python gripper_range.py --arm right
    python gripper_range.py --arm right --read-only

Adapt before use:
    - Calibration file robots/xlerobot/xlerobot_arms_only.json; LEROBOT_PYTHON path.
"""
from __future__ import annotations
import argparse
import json
import sys
import time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import quiet
LEROBOT_PYTHON = Path.home() / 'miniconda3' / 'envs' / 'lerobot' / 'bin' / 'python'
if __name__ == '__main__' and sys.executable != str(LEROBOT_PYTHON) and LEROBOT_PYTHON.is_file():
    import importlib.util
    import os
    if importlib.util.find_spec('torch') is None:
        os.execv(str(LEROBOT_PYTHON), [str(LEROBOT_PYTHON), os.path.abspath(__file__), *sys.argv[1:]])
CALIB = Path.home() / '.cache/huggingface/lerobot/calibration/robots/xlerobot' / 'xlerobot_arms_only.json'
RES = 4095

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--arm', default='right', choices=['left', 'right'])
    ap.add_argument('--read-only', action='store_true', help='report position, command nothing')
    ap.add_argument('--settle', type=float, default=1.5, help='seconds to wait after each command')
    a = ap.parse_args()
    import check_record_ports
    from lerobot.motors.feetech import FeetechMotorsBus
    from lerobot.motors import Motor, MotorCalibration, MotorNormMode
    cal = json.loads(CALIB.read_text())
    key = f'{a.arm}_arm_gripper'
    c = cal[key]
    mn, mx = (c['range_min'], c['range_max'])
    mid, span = ((mn + mx) / 2, mx - mn)

    def counts_of(deg):
        return int(deg * RES / 360 + mid)

    def deg_of(counts):
        return (counts - mid) * 360 / RES

    def pct(counts):
        return 100 * (counts - mn) / span
    ports = check_record_ports.discover()
    if a.arm not in ports:
        print(f"\n  {a.arm} bus not found (got {ports or 'nothing'}).")
        print('  python bus_guard.py   — is something holding it?')
        return 2
    port = ports[a.arm]
    print(f'\n  {key}')
    print(f'    calibrated range   {mn} .. {mx} counts   (span {span}, mid {mid:.0f})')
    print(f'    that span is       {span * 360 / RES:.1f} degrees of jaw travel')
    print(f'    full-open command  {deg_of(mx):+.1f}°     full-closed command {deg_of(mn):+.1f}°')
    print(f'    the code commands  0.0° (closed) and +45.0° (open)')
    print(f'      0.0° -> {counts_of(0):>5} counts = {pct(counts_of(0)):>5.1f}% of travel')
    print(f'     45.0° -> {counts_of(45):>5} counts = {pct(counts_of(45)):>5.1f}% of travel')
    bus = FeetechMotorsBus(port=port, motors={'gripper': Motor(6, 'sts3215', MotorNormMode.DEGREES)}, calibration={'gripper': MotorCalibration(id=6, drive_mode=c.get('drive_mode', 0), homing_offset=c['homing_offset'], range_min=mn, range_max=mx)})
    bus.connect()
    try:
        raw = bus.sync_read('Present_Position', normalize=False)['gripper']
        print(f'\n    where it is now    {raw} counts = {pct(raw):.1f}% of travel ({deg_of(raw):+.1f}°)')
        if a.read_only:
            return 0
        print('\n  commanding the gripper (jaw only, no arm motion):')
        bus.enable_torque()
        for label, deg in (("code's CLOSED   0.0°", 0.0), ("code's OPEN    45.0°", 45.0), ('full open  ' + f'{deg_of(mx):+.1f}°', deg_of(mx) - 1), ('full closed' + f'{deg_of(mn):+.1f}°', deg_of(mn) + 1)):
            bus.write('Goal_Position', 'gripper', deg)
            time.sleep(a.settle)
            got = bus.sync_read('Present_Position', normalize=False)['gripper']
            want = counts_of(deg)
            flag = '   <- did NOT reach it' if abs(got - want) > 60 else ''
            print(f'    {label:<22} want {want:>5}  got {got:>5}  = {pct(got):>5.1f}% of travel{flag}')
        return 0
    finally:
        try:
            bus.disable_torque()
            print('\n  torque released.')
        except Exception as e:
            print(f'\n  ! torque release failed: {e}')
        bus.disconnect()
if __name__ == '__main__':
    raise SystemExit(main())
