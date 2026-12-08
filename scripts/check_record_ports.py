#!/usr/bin/env python3
"""Check the --robot.port1 / --robot.port2 you are about to pass to lerobot.record, or print the correct pair for right now.

Usage:
    python check_record_ports.py --print
    python check_record_ports.py --port1 /dev/ttyACM0 --port2 /dev/ttyACM1

Adapt before use:
    - Same 8 / 9 servo-count rule as check_arms.py.
"""
from __future__ import annotations
import argparse
import os
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import bus_guard
LEROBOT_PYTHON = Path.home() / 'miniconda3' / 'envs' / 'lerobot' / 'bin' / 'python'
try:
    import check_arms
except ImportError:
    if sys.executable != str(LEROBOT_PYTHON) and LEROBOT_PYTHON.is_file():
        os.execv(str(LEROBOT_PYTHON), [str(LEROBOT_PYTHON), os.path.abspath(__file__), *sys.argv[1:]])
    raise
EXPECTED = {'port1': ('left', 8), 'port2': ('right', 9)}

def identify(device: str) -> tuple[str | None, int]:
    for attempt in range(3):
        try:
            count = len(check_arms.scan_one_arm(device))
            bus = check_arms.identify(count)
            return (bus['name'].split()[0].lower() if bus else None, count)
        except Exception:
            if attempt == 2:
                raise
            import time
            time.sleep(1.5)
    return (None, 0)

def discover() -> dict[str, str]:
    found = {}
    for device in bus_guard.serial_devices():
        side, _ = identify(device)
        if side:
            found[side] = device
    return found

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--port1', help='what you intend to pass as --robot.port1 (should be LEFT)')
    ap.add_argument('--port2', help='what you intend to pass as --robot.port2 (should be RIGHT)')
    ap.add_argument('--print', action='store_true', dest='just_print', help='print the correct arguments for right now and exit')
    args = ap.parse_args()
    bus_guard.require_free('check_record_ports.py')
    if args.just_print or not (args.port1 or args.port2):
        found = discover()
        if 'left' not in found or 'right' not in found:
            print(f"Could not see both buses. Found: {found or 'nothing'}", file=sys.stderr)
            print('Is the robot powered? Is teleop holding a bus?', file=sys.stderr)
            return 1
        print('Correct arguments right now:\n')
        print(f"  --robot.port1={found['left']} \\")
        print(f"  --robot.port2={found['right']} \\")
        print(f"\n  ({found['left']} = 8 servos = LEFT arm + head)")
        print(f"  ({found['right']} = 9 servos = RIGHT arm + wheels)")
        return 0
    ok = True
    for flag, device in (('port1', args.port1), ('port2', args.port2)):
        if not device:
            continue
        want_side, want_count = EXPECTED[flag]
        side, count = identify(device)
        if side == want_side:
            print(f'  ✅ --robot.{flag}={device}  ({count} servos = {want_side.upper()})')
        else:
            ok = False
            actual = f'{count} servos = {side.upper()}' if side else f'{count} servos, unrecognised'
            print(f'  ❌ --robot.{flag}={device}  is {actual}, expected {want_side.upper()} ({want_count} servos)')
    if not ok:
        print("\nDO NOT RECORD with these arguments — the arms would be driven with each other's")
        print('calibration. Run with --print to get the correct pair for right now.', file=sys.stderr)
        return 1
    print('\nPorts are correct. Safe to record.')
    return 0
if __name__ == '__main__':
    raise SystemExit(main())
