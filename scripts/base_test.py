#!/usr/bin/env python3
"""Drive the 3-omni-wheel base for 1.5 s per move at 0.05 m/s to verify directions, or spin one wheel at a time to map IDs to wheels.

Usage:
    python base_test.py                 # dry run
    python base_test.py --identify
    python base_test.py --go
    python base_test.py --go --only forward

Adapt before use:
    - WHEEL_MOUNT_DEG and WHEELS hold our measured mapping (ID 7 front-right, 8 front-left, 9 back).
"""
import argparse
import math
import os
import sys
import time
LEROBOT_PYTHON = os.path.expanduser('~/miniconda3/envs/lerobot/bin/python')
try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:
    if sys.executable != LEROBOT_PYTHON and os.path.isfile(LEROBOT_PYTHON):
        os.execv(LEROBOT_PYTHON, [LEROBOT_PYTHON, os.path.abspath(__file__), *sys.argv[1:]])
    sys.exit('scservo_sdk not found. Is the lerobot env installed?')
import bus_guard
EXPECTED_BUS_SERVOS = 9
WHEEL_MOUNT_DEG = {7: 120, 8: 240, 9: 0}
WHEELS = {sid: {240: 'front-left', 0: 'back', 120: 'front-right'}.get(deg, f'{deg}deg') for sid, deg in WHEEL_MOUNT_DEG.items()}
BAUD_RATE = 1000000
ADDR_TORQUE_ENABLE = (40, 1)
ADDR_GOAL_SPEED = (46, 2)
ADDR_TORQUE_LIMIT = (48, 2)
ADDR_PRESENT_SPEED = (58, 2)
ADDR_PRESENT_VOLTAGE = (62, 1)
ADDR_OPERATING_MODE = (33, 1)
MAX_SPEED = 0.05
MAX_ROTATION = 15.0
RUN_SECONDS = 1.5
GAP_SECONDS = 2.0
TORQUE_LIMIT = 400
MIN_VOLTAGE = 10.0
MOVES = [('forward', MAX_SPEED, 0.0, 0.0), ('backward', -MAX_SPEED, 0.0, 0.0), ('left', 0.0, MAX_SPEED, 0.0), ('right', 0.0, -MAX_SPEED, 0.0), ('spin_ccw', 0.0, 0.0, MAX_ROTATION), ('spin_cw', 0.0, 0.0, -MAX_ROTATION)]

def degps_to_raw(degps):
    speed_in_steps = degps * (4096.0 / 360.0)
    speed_int = int(round(speed_in_steps))
    return max(-32768, min(32767, speed_int))

def body_to_wheel_raw(x, y, theta, wheel_radius=0.05, base_radius=0.125, max_raw=3000):
    theta_rad = math.radians(theta)
    wheel_degps = {}
    for sid, mount_deg in WHEEL_MOUNT_DEG.items():
        a = math.radians(mount_deg - 90)
        linear = math.cos(a) * x + math.sin(a) * y + base_radius * theta_rad
        wheel_degps[sid] = math.degrees(linear / wheel_radius)
    steps_per_deg = 4096.0 / 360.0
    peak = max((abs(d) * steps_per_deg for d in wheel_degps.values()))
    if peak > max_raw:
        wheel_degps = {sid: d * (max_raw / peak) for sid, d in wheel_degps.items()}
    return {sid: degps_to_raw(d) for sid, d in wheel_degps.items()}

def encode_speed(value):
    return abs(value) | 32768 if value < 0 else value

def decode_speed(raw):
    magnitude = raw & 32767
    return -magnitude if raw & 32768 else magnitude

def find_base_port():
    import glob
    from pathlib import Path
    for link in sorted(glob.glob('/dev/serial/by-id/*')):
        dev = str(Path(link).resolve())
        port = PortHandler(dev)
        if not port.openPort():
            continue
        port.setBaudRate(BAUD_RATE)
        packet = PacketHandler(0)
        count = sum((1 for sid in range(1, 16) if packet.ping(port, sid)[1] == COMM_SUCCESS))
        port.closePort()
        if count == EXPECTED_BUS_SERVOS:
            return dev
    return None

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
        comm, _ = f(self.port, sid, addr, value)
        return comm == COMM_SUCCESS

    def close(self):
        self.port.closePort()

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--go', action='store_true', help='actually drive. without this it is a dry run.')
    ap.add_argument('--only', help='run just one move, e.g. --only forward')
    ap.add_argument('--identify', action='store_true', help='spin each wheel alone, one at a time, so you can see which physical wheel each servo ID drives. Use this when the wheel order is wrong.')
    args = ap.parse_args()
    moves = [m for m in MOVES if not args.only or m[0] == args.only]
    if not moves:
        sys.exit(f"unknown move '{args.only}'. Options: {', '.join((m[0] for m in MOVES))}")
    bus_guard.require_free('base_test.py')
    print(f'Base test — speed capped at {MAX_SPEED} m/s, rotation at {MAX_ROTATION} deg/s')
    print('Assumed mounting: ' + ', '.join((f'ID{s}={WHEELS[s]}' for s in sorted(WHEELS))) + '\n')
    if not args.identify:
        print('Planned wheel commands (raw speed per wheel):')
        head = '  ' + f"{'move':<10}" + ''.join((f"{'ID' + str(s) + ' ' + WHEELS[s]:>16}" for s in sorted(WHEELS)))
        print(head)
        for label, x, y, th in moves:
            w = body_to_wheel_raw(x, y, th)
            print(f'  {label:<10}' + ''.join((f'{w[s]:>16}' for s in sorted(w))))
    dev = find_base_port()
    if not dev:
        sys.exit(f'\nNo bus with {EXPECTED_BUS_SERVOS} servos found — the base is not answering.')
    print(f'\nBase bus: {dev}')
    bus = Bus(dev)
    try:
        for sid, name in WHEELS.items():
            mode = bus.read(sid, ADDR_OPERATING_MODE)
            volts = bus.read(sid, ADDR_PRESENT_VOLTAGE)
            if mode is None:
                raise SystemExit(f'wheel {sid} ({name}) is not answering')
            print(f"  ID {sid} {name:<6} mode={mode} {('OK' if mode == 1 else '<-- NOT velocity mode!')}  {volts / 10.0:.1f} V")
            if mode != 1:
                raise SystemExit(f'wheel {sid} is in mode {mode}, expected 1 (velocity). Refusing to drive.')
        if not args.go:
            print('\nDRY RUN — nothing moved. Re-run with --go when the wheels are lifted.')
            return 0
        print('\n*** The wheels must be OFF THE GROUND for this first test. ***')
        answer = input('Are the drive wheels lifted clear of the floor? (yes/no): ').strip().lower()
        if answer not in ('y', 'yes'):
            print('Stopping. Lift the base and run again.')
            return 1
        for sid in WHEELS:
            bus.write(sid, ADDR_TORQUE_LIMIT, TORQUE_LIMIT)
            bus.write(sid, ADDR_GOAL_SPEED, 0)
            bus.write(sid, ADDR_TORQUE_ENABLE, 1)
        if args.identify:
            print('\nEach wheel spins ALONE for 3 s, forwards then backwards, with a pause.')
            print('Write down which physical wheel moves for each ID.\n')
            for sid in sorted(WHEELS):
                for direction, word in ((1, 'one way'), (-1, 'the other way')):
                    print(f"  [{time.strftime('%H:%M:%S')}] ID {sid} spinning {word} for 3 s ...", flush=True)
                    bus.write(sid, ADDR_GOAL_SPEED, encode_speed(direction * 400))
                    time.sleep(3.0)
                    bus.write(sid, ADDR_GOAL_SPEED, 0)
                    time.sleep(1.0)
                print(f'  --- ID {sid} done, pausing 3 s before the next wheel ---\n', flush=True)
                time.sleep(3.0)
            print('Now tell me, for each ID, which wheel it was: front-left, front-right or back.')
            print('Then I will fix WHEEL_MOUNT_DEG at the top of this file.')
            return 0
        for label, x, y, th in moves:
            cmd = body_to_wheel_raw(x, y, th)
            print(f"\n[{time.strftime('%H:%M:%S')}] {label}  (x={x} y={y} theta={th})")
            print('    commanding  ' + '  '.join((f'{WHEELS[s]}={cmd[s]}' for s in sorted(cmd))))
            for sid, raw in cmd.items():
                bus.write(sid, ADDR_GOAL_SPEED, encode_speed(raw))
            volts, actual = ([], {sid: [] for sid in WHEELS})
            t0 = time.time()
            while time.time() - t0 < RUN_SECONDS:
                for sid in WHEELS:
                    s = bus.read(sid, ADDR_PRESENT_SPEED)
                    if s is not None:
                        actual[sid].append(decode_speed(s))
                v = bus.read(7, ADDR_PRESENT_VOLTAGE)
                if v:
                    volts.append(v / 10.0)
                time.sleep(0.05)
            for sid in WHEELS:
                bus.write(sid, ADDR_GOAL_SPEED, 0)

            def avg(vals):
                return sum(vals) / len(vals) if vals else 0
            print('    measured    ' + '  '.join((f'{WHEELS[s]}={avg(actual[s]):.0f}' for s in sorted(actual))))
            if volts:
                print(f'    voltage     {min(volts):.1f}-{max(volts):.1f} V' + ('   <-- SAGGING' if min(volts) < MIN_VOLTAGE else ''))
            time.sleep(GAP_SECONDS)
        print('\nAll moves completed.')
        print("Check each one against what the wheels actually did — 'forward' should roll all")
        print('three wheels in the direction that would carry the base forward, not spin it.')
        return 0
    finally:
        for sid in WHEELS:
            bus.write(sid, ADDR_GOAL_SPEED, 0)
            bus.write(sid, ADDR_TORQUE_ENABLE, 0)
        print('Wheels stopped, torque disabled.')
        bus.close()
if __name__ == '__main__':
    sys.exit(main())
