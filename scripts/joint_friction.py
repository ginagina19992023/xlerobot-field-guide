#!/usr/bin/env python3
"""Sweep one joint through its range at low torque, record load, current and temperature per angle, and compare the two arms.

Usage:
    python joint_friction.py                   # dry run, moves nothing
    python joint_friction.py --go --arm both
    python joint_friction.py --go --joint wrist_flex

Adapt before use:
    - Reads calibration from ~/.cache/huggingface/lerobot/calibration/robots/so_follower/<arm>_arm.json.
"""
import argparse
import csv
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path
LEROBOT_PYTHON = os.path.expanduser('~/miniconda3/envs/lerobot/bin/python')
try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:
    if sys.executable != LEROBOT_PYTHON and os.path.isfile(LEROBOT_PYTHON):
        os.execv(LEROBOT_PYTHON, [LEROBOT_PYTHON, os.path.abspath(__file__), *sys.argv[1:]])
    sys.exit('scservo_sdk not found. Is the lerobot env installed?')
import bus_guard
CALIBRATION_DIR = Path.home() / '.cache/huggingface/lerobot/calibration/robots/so_follower'
JOINTS = {'shoulder_pan': 1, 'shoulder_lift': 2, 'elbow_flex': 3, 'wrist_flex': 4, 'wrist_roll': 5, 'gripper': 6}
BAUD_RATE = 1000000
ADDR_MIN_POSITION_LIMIT = (9, 2)
ADDR_MAX_POSITION_LIMIT = (11, 2)
ADDR_OPERATING_MODE = (33, 1)
ADDR_TORQUE_ENABLE = (40, 1)
ADDR_GOAL_POSITION = (42, 2)
ADDR_TORQUE_LIMIT = (48, 2)
ADDR_PRESENT_POSITION = (56, 2)
ADDR_PRESENT_LOAD = (60, 2)
ADDR_PRESENT_CURRENT = (69, 2)
ADDR_PRESENT_VOLTAGE = (62, 1)
ADDR_PRESENT_TEMPERATURE = (63, 1)
TORQUE_LIMIT = 350
SWEEP_SPAN = 700
SAMPLE_EVERY = 100
STEP = 8
TICK = 0.04
SETTLE_S = 0.6
MAX_LOAD = 600
MAX_CURRENT = 400
MAX_TEMPERATURE = 55
HEALTHY_MEAN_DIFF = 40
HEALTHY_PEAK_DIFF = 120
STALL_TICKS = 25
MOVE_TIMEOUT_S = 12

def dec(value, bit):
    magnitude = value & (1 << bit) - 1
    return -magnitude if value & 1 << bit else magnitude

class Bus:

    def __init__(self, device_path):
        self.port = PortHandler(device_path)
        if not self.port.openPort():
            raise SystemExit(f'cannot open {device_path}')
        self.port.setBaudRate(BAUD_RATE)
        self.packet = PacketHandler(0)

    def read(self, sid, addr_len):
        addr, n = addr_len
        f = self.packet.read1ByteTxRx if n == 1 else self.packet.read2ByteTxRx
        v, comm, _ = f(self.port, sid, addr)
        return v if comm == COMM_SUCCESS else None

    def write(self, sid, addr_len, value):
        addr, n = addr_len
        f = self.packet.write1ByteTxRx if n == 1 else self.packet.write2ByteTxRx
        comm, _ = f(self.port, sid, addr, int(value))
        return comm == COMM_SUCCESS

    def position(self, sid):
        v = self.read(sid, ADDR_PRESENT_POSITION)
        return dec(v, 15) if v is not None else None

    def load(self, sid):
        v = self.read(sid, ADDR_PRESENT_LOAD)
        return abs(dec(v, 10)) if v is not None else None

    def current(self, sid):
        v = self.read(sid, ADDR_PRESENT_CURRENT)
        return abs(dec(v, 15)) if v is not None else None

    def close(self):
        self.port.closePort()

def find_arms():
    import glob
    found = {}
    for link in sorted(glob.glob('/dev/serial/by-id/*')):
        dev = str(Path(link).resolve())
        port = PortHandler(dev)
        if not port.openPort():
            continue
        port.setBaudRate(BAUD_RATE)
        packet = PacketHandler(0)
        count = sum((1 for sid in range(1, 16) if packet.ping(port, sid)[1] == COMM_SUCCESS))
        port.closePort()
        if count == 8:
            found['left'] = dev
        elif count == 9:
            found['right'] = dev
    return found

class Aborted(Exception):
    pass

def sweep(bus, sid, joint, arm, lo, hi, log):
    results = []
    targets = list(range(lo, hi + 1, SAMPLE_EVERY))
    start = bus.position(sid)
    if start is not None and abs(start - targets[-1]) < abs(start - targets[0]):
        targets.reverse()
    bus.write(sid, ADDR_TORQUE_LIMIT, TORQUE_LIMIT)
    bus.write(sid, ADDR_GOAL_POSITION, start)
    bus.write(sid, ADDR_TORQUE_ENABLE, 1)
    goal = start
    for target in targets:
        t0 = time.time()
        stuck = 0
        last = bus.position(sid)
        while goal != target:
            delta = target - goal
            goal += max(-STEP, min(STEP, delta))
            goal = max(lo, min(hi, goal))
            bus.write(sid, ADDR_GOAL_POSITION, goal)
            time.sleep(TICK)
            pos, load = (bus.position(sid), bus.load(sid))
            temperature = bus.read(sid, ADDR_PRESENT_TEMPERATURE)
            current = bus.current(sid)

            def confirmed(reading, limit, read_again):
                if reading is None or reading <= limit:
                    return None
                second = read_again()
                return second if second is not None and second > limit else None
            hot_load = confirmed(load, MAX_LOAD, lambda: bus.load(sid))
            if hot_load is not None:
                raise Aborted(f'{arm} {joint}: load {hot_load} at position {pos}')
            high_current = confirmed(current, MAX_CURRENT, lambda: bus.current(sid))
            if high_current is not None:
                raise Aborted(f'{arm} {joint}: current {high_current} at position {pos}')
            hot = confirmed(temperature, MAX_TEMPERATURE - 1, lambda: bus.read(sid, ADDR_PRESENT_TEMPERATURE))
            if hot is not None:
                raise Aborted(f'{arm} {joint}: {hot}C reached')
            stuck = stuck + 1 if pos is not None and last is not None and (abs(pos - last) < 2) else 0
            last = pos if pos is not None else last
            if stuck > STALL_TICKS:
                raise Aborted(f'{arm} {joint}: stopped moving at {pos}, commanded {goal}')
            if time.time() - t0 > MOVE_TIMEOUT_S:
                raise Aborted(f'{arm} {joint}: took over {MOVE_TIMEOUT_S}s to reach {target}')
        time.sleep(SETTLE_S)
        loads, currents = ([], [])
        for _ in range(10):
            v = bus.load(sid)
            c = bus.current(sid)
            if v is not None:
                loads.append(v)
            if c is not None:
                currents.append(c)
            time.sleep(0.03)
        row = {'arm': arm, 'joint': joint, 'target': target, 'position': bus.position(sid), 'load': round(sum(loads) / len(loads), 1) if loads else None, 'current': round(sum(currents) / len(currents), 1) if currents else None, 'temperature': bus.read(sid, ADDR_PRESENT_TEMPERATURE)}
        results.append(row)
        log.writerow(row)

        def fmt(value, width):
            return f'{value:>{width}.1f}' if isinstance(value, (int, float)) else f"{'--':>{width}}"
        print(f"    {target:>6}  load {fmt(row['load'], 7)}  current {fmt(row['current'], 7)}  {(row['temperature'] if row['temperature'] is not None else '--')}C", flush=True)
    bus.write(sid, ADDR_TORQUE_ENABLE, 0)
    return results

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--go', action='store_true', help='actually move. without this it is a dry run.')
    ap.add_argument('--joint', default='elbow_flex', help=f"which joint ({', '.join(JOINTS)})")
    ap.add_argument('--arm', choices=['left', 'right', 'both'], default='both')
    ap.add_argument('--span', type=int, default=SWEEP_SPAN, help='counts either side of mid-travel')
    args = ap.parse_args()
    if args.joint not in JOINTS:
        sys.exit(f"unknown joint '{args.joint}'. Options: {', '.join(JOINTS)}")
    sid = JOINTS[args.joint]
    bus_guard.require_free('joint_friction.py')
    arms = find_arms()
    wanted = ['left', 'right'] if args.arm == 'both' else [args.arm]
    missing = [a for a in wanted if a not in arms]
    if missing:
        sys.exit(f"not answering: {', '.join(missing)}. Found: {', '.join(arms) or 'nothing'}")
    print(f'Joint friction sweep — {args.joint} (servo ID {sid})')
    print(f'torque limit {TORQUE_LIMIT}/1000, abort above load {MAX_LOAD} or {MAX_TEMPERATURE}C\n')
    plan = {}
    for arm in wanted:
        calib = json.loads((CALIBRATION_DIR / f'{arm}_arm.json').read_text())
        entry = calib[args.joint]
        mid = (entry['range_min'] + entry['range_max']) // 2
        lo = max(entry['range_min'] + 50, mid - args.span)
        hi = min(entry['range_max'] - 50, mid + args.span)
        plan[arm] = (lo, hi, mid)
        points = len(range(lo, hi + 1, SAMPLE_EVERY))
        print(f"  {arm:<6} {arms[arm]}  calibrated {entry['range_min']}..{entry['range_max']}, mid {mid}  ->  sweep {lo}..{hi} ({points} points)")
    if not args.go:
        print('\nDRY RUN — nothing moved. Re-run with --go.')
        return 0
    print('\nThe arm will move slowly through that range and go limp at the end. Support it.')
    if input('Ready? (yes/no): ').strip().lower() not in ('y', 'yes'):
        return 1
    out = Path('outputs') / f'friction_{args.joint}_{datetime.now():%Y%m%d_%H%M%S}.csv'
    out.parent.mkdir(exist_ok=True)
    handle = open(out, 'w', newline='')
    log = csv.DictWriter(handle, fieldnames=['arm', 'joint', 'target', 'position', 'load', 'current', 'temperature'])
    log.writeheader()
    buses, data = ({}, {})
    try:
        for arm in wanted:
            lo, hi, _ = plan[arm]
            bus = buses[arm] = Bus(arms[arm])
            mode = bus.read(sid, ADDR_OPERATING_MODE)
            if mode != 0:
                raise Aborted(f'{arm} {args.joint} is in mode {mode}, expected 0 (position)')
            print(f'\n  --- {arm} arm ---', flush=True)
            data[arm] = sweep(bus, sid, args.joint, arm, lo, hi, log)
            handle.flush()
        if len(data) == 2:
            print('\n' + '=' * 60)
            print(f'COMPARISON — {args.joint}')
            print('=' * 60)
            print(f"  {'offset':>8}{'left load':>12}{'right load':>12}{'difference':>13}")
            left_mid = plan['left'][2]
            right_mid = plan['right'][2]
            by_offset = {}
            for row in data['left']:
                by_offset.setdefault(row['target'] - left_mid, {})['left'] = row['load']
            for row in data['right']:
                by_offset.setdefault(row['target'] - right_mid, {})['right'] = row['load']
            diffs = []
            for offset in sorted(by_offset):
                pair = by_offset[offset]
                l, r = (pair.get('left'), pair.get('right'))
                if l is None or r is None:
                    continue
                d = r - l
                diffs.append(d)
                flag = '  <-- spike' if d > 200 else ''
                print(f'  {offset:>8}{l:>12}{r:>12}{d:>+13.0f}{flag}')
            if diffs:
                spread = max(diffs) - min(diffs)
                mean = sum(diffs) / len(diffs)
                print(f'\n  mean difference {mean:+.0f}, range {min(diffs):+.0f} to {max(diffs):+.0f}')
                if mean <= HEALTHY_MEAN_DIFF and max(diffs) <= HEALTHY_PEAK_DIFF:
                    print('  -> The two arms match. No excess friction on the arm under test.')
                elif spread > 250:
                    print('  -> Uneven. Resistance depends on angle: suspect a pinched cable or')
                    print('     something fouling at the worst angles above.')
                else:
                    print('  -> Consistently heavier across the whole range: suspect bearing')
                    print('     preload or the gearbox. Next step is to disconnect the servo from')
                    print('     the output and turn the servo shaft alone — stiff on its own')
                    print('     means the gearbox.')
        print(f'\nSaved to {out}')
        return 0
    except Aborted as e:
        print(f'\n  ABORTED: {e}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('\n  Interrupted.', file=sys.stderr)
        return 1
    finally:
        for bus in buses.values():
            try:
                bus.write(sid, ADDR_TORQUE_ENABLE, 0)
            except Exception:
                pass
            bus.close()
        handle.close()
        print('Torque released on the tested joint(s).')
if __name__ == '__main__':
    sys.exit(main())
