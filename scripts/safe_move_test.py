#!/usr/bin/env python3
"""Move one joint of one arm in small steps at 30 % torque and log everything to CSV.

Usage:
    python safe_move_test.py                       # dry run
    python safe_move_test.py --go
    python safe_move_test.py --go --joint elbow_flex --amplitude 60

Adapt before use:
    - CALIBRATION points at so_follower/left_arm.json.
"""
import argparse
import csv
import os
import sys
import time
from datetime import datetime
from pathlib import Path
LEROBOT_PYTHON = Path.home() / 'miniconda3' / 'envs' / 'lerobot' / 'bin' / 'python'
try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:
    if sys.executable != str(LEROBOT_PYTHON) and LEROBOT_PYTHON.is_file():
        os.execv(str(LEROBOT_PYTHON), [str(LEROBOT_PYTHON), os.path.abspath(__file__), *sys.argv[1:]])
    sys.exit(f'scservo_sdk not found, and no python at {LEROBOT_PYTHON}.')
import bus_guard
LEFT_ARM_SERIAL = ''  # set to your left adapter's USB serial (see check_arms.py output)
CALIBRATION = Path.home() / '.cache/huggingface/lerobot/calibration/robots/so_follower/left_arm.json'
BAUD_RATE = 1000000
ENCODER_MAX = 4095

def decode_sign_magnitude(value, sign_bit):
    magnitude = value & (1 << sign_bit) - 1
    return -magnitude if value & 1 << sign_bit else magnitude
ADDR_MIN_POSITION_LIMIT = (9, 2)
ADDR_MAX_POSITION_LIMIT = (11, 2)
ADDR_HOMING_OFFSET = (31, 2)
ADDR_PROTECTIVE_TORQUE = (34, 1)
ADDR_TORQUE_ENABLE = (40, 1)
ADDR_ACCELERATION = (41, 1)
ADDR_GOAL_POSITION = (42, 2)
ADDR_GOAL_VELOCITY = (46, 2)
ADDR_TORQUE_LIMIT = (48, 2)
ADDR_PRESENT_POSITION = (56, 2)
ADDR_PRESENT_VELOCITY = (58, 2)
ADDR_PRESENT_LOAD = (60, 2)
ADDR_PRESENT_VOLTAGE = (62, 1)
ADDR_PRESENT_TEMPERATURE = (63, 1)
ADDR_PRESENT_CURRENT = (69, 2)
TORQUE_LIMIT = 300
GOAL_VELOCITY = 200
ACCELERATION = 10
STEP_COUNTS = 10
TICK_SECONDS = 0.05
ARRIVAL_COUNTS = 12
MAX_TEMPERATURE = 45
MAX_LOAD = 450
MAX_LOAD_TICKS = 10
STALL_COUNTS = 2
STALL_TICKS = 20
MAX_MOVE_SECONDS = 15
MIN_VOLTAGE = 10.0

class Aborted(Exception):
    pass

def find_left_arm():
    import glob
    for link in glob.glob('/dev/serial/by-id/*'):
        if LEFT_ARM_SERIAL in link:
            return str(Path(link).resolve())
    return None

def load_joints():
    import json
    data = json.loads(CALIBRATION.read_text())
    return {name: info for name, info in data.items()}

class Bus:

    def __init__(self, device_path):
        self.port = PortHandler(device_path)
        if not self.port.openPort():
            raise Aborted(f'cannot open {device_path}')
        self.port.setBaudRate(BAUD_RATE)
        self.packet = PacketHandler(0)

    def read(self, servo_id, addr_len):
        addr, length = addr_len
        reader = self.packet.read1ByteTxRx if length == 1 else self.packet.read2ByteTxRx
        value, comm, _ = reader(self.port, servo_id, addr)
        if comm != COMM_SUCCESS:
            raise Aborted(f'lost servo {servo_id} while reading register {addr}')
        return value

    def write(self, servo_id, addr_len, value):
        addr, length = addr_len
        writer = self.packet.write1ByteTxRx if length == 1 else self.packet.write2ByteTxRx
        comm, _ = writer(self.port, servo_id, addr, value)
        if comm != COMM_SUCCESS:
            raise Aborted(f'lost servo {servo_id} while writing register {addr}')

    def close(self):
        self.port.closePort()

def sample(bus, servo_id):
    return {'position': decode_sign_magnitude(bus.read(servo_id, ADDR_PRESENT_POSITION), 15), 'velocity': decode_sign_magnitude(bus.read(servo_id, ADDR_PRESENT_VELOCITY), 15), 'load': abs(decode_sign_magnitude(bus.read(servo_id, ADDR_PRESENT_LOAD), 10)), 'current': bus.read(servo_id, ADDR_PRESENT_CURRENT), 'volts': bus.read(servo_id, ADDR_PRESENT_VOLTAGE) / 10.0, 'temperature': bus.read(servo_id, ADDR_PRESENT_TEMPERATURE)}

def check_safe(reading, joint_name, phase):
    if reading['temperature'] >= MAX_TEMPERATURE:
        raise Aborted(f"{joint_name} reached {reading['temperature']}C during {phase} (limit {MAX_TEMPERATURE})")
    if reading['volts'] < MIN_VOLTAGE:
        raise Aborted(f"supply sagged to {reading['volts']:.1f} V during {phase} (limit {MIN_VOLTAGE})")

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--go', action='store_true', help='actually move. without this it is a dry run.')
    parser.add_argument('--joint', default='shoulder_pan', help='which joint to move. shoulder_pan is the default because it rotates about the vertical axis, so gravity does not load it — the safest joint to test first.')
    parser.add_argument('--amplitude', type=int, default=100, help='how far to move, in encoder counts (~0.09 deg each)')
    args = parser.parse_args()
    bus_guard.require_free('safe_move_test.py')
    device_path = find_left_arm()
    if not device_path:
        sys.exit(f'Left arm (serial {LEFT_ARM_SERIAL}) is not plugged in.')
    joints = load_joints()
    if args.joint not in joints:
        sys.exit(f"Unknown joint '{args.joint}'. Options: {', '.join(joints)}")
    target_joint = args.joint
    servo_id = joints[target_joint]['id']
    travel_min = joints[target_joint]['range_min']
    travel_max = joints[target_joint]['range_max']
    print(f'Left arm on {device_path}')
    print(f"Testing joint '{target_joint}' (servo ID {servo_id})")
    print(f'Recorded travel from calibration: {travel_min} .. {travel_max}')
    bus = Bus(device_path)
    log_path = Path('outputs') / f'safe_move_{datetime.now():%Y%m%d_%H%M%S}.csv'
    log_path.parent.mkdir(exist_ok=True)
    log_file = open(log_path, 'w', newline='')
    log = csv.writer(log_file)
    log.writerow(['seconds', 'phase', 'joint', 'servo_id', 'goal', 'position', 'error', 'velocity', 'load', 'current', 'volts', 'temperature'])
    started = time.time()

    def record(phase, joint_name, sid, goal, reading):
        log.writerow([f'{time.time() - started:.3f}', phase, joint_name, sid, goal, reading['position'], '' if goal is None else goal - reading['position'], reading['velocity'], reading['load'], reading['current'], reading['volts'], reading['temperature']])
        log_file.flush()
    torque_on = False
    try:
        print('\n[1] Reading every joint, torque untouched.')
        baseline = {}
        for name, info in joints.items():
            reading = sample(bus, info['id'])
            baseline[name] = reading
            record('baseline', name, info['id'], None, reading)
            flag = ''
            if reading['temperature'] >= MAX_TEMPERATURE:
                flag = '  <-- ALREADY TOO HOT'
            print(f"    {name:<14} id {info['id']}  pos {reading['position']:>5}  load {reading['load']:>4}  {reading['volts']:.1f} V  {reading['temperature']}C{flag}")
            check_safe(reading, name, 'baseline')
        print('\n[1b] Checking the servos agree with the calibration file.')
        problems = []
        for name, info in joints.items():
            sid = info['id']
            position = baseline[name]['position']
            servo_min = bus.read(sid, ADDR_MIN_POSITION_LIMIT)
            servo_max = bus.read(sid, ADDR_MAX_POSITION_LIMIT)
            servo_homing = decode_sign_magnitude(bus.read(sid, ADDR_HOMING_OFFSET), 11)
            if not 0 <= position <= ENCODER_MAX:
                problems.append(f'{name}: position {position} is outside 0..{ENCODER_MAX}')
            if servo_min >= servo_max:
                problems.append(f'{name}: servo Min_Position_Limit {servo_min} >= Max {servo_max}')
            if not (0 <= servo_min <= ENCODER_MAX and 0 <= servo_max <= ENCODER_MAX):
                problems.append(f'{name}: servo limits {servo_min}..{servo_max} outside 0..{ENCODER_MAX}')
            if servo_homing != info['homing_offset']:
                problems.append(f"{name}: servo Homing_Offset {servo_homing} != calibration file {info['homing_offset']}")
        if problems:
            print('\n  The servos are NOT in the state the calibration file describes:')
            for p in problems:
                print(f'    - {p}')
            raise Aborted('servo calibration state is inconsistent — moving now would command targets that cannot be reached, which is exactly what burns motors. Run lerobot-calibrate on this arm first, and let it finish.')
        print('    servos match the calibration file.')
        start_position = baseline[target_joint]['position']
        goal_a = start_position + args.amplitude
        goal_b = start_position - args.amplitude
        if not (travel_min <= goal_a <= travel_max and travel_min <= goal_b <= travel_max):
            raise Aborted(f'a +-{args.amplitude} move from {start_position} would leave the recorded travel {travel_min}..{travel_max}. Use a smaller --amplitude, or move the joint nearer the middle of its range by hand first. (Refusing to clamp: clamping would turn this small move into a large one.)')
        print(f"\n[2] Plan for '{target_joint}':")
        print(f'    hold at {start_position}, then {start_position} -> {goal_a} -> {goal_b} -> {start_position}')
        print(f'    clamped into the recorded travel {travel_min}..{travel_max}, so every target is reachable')
        print(f'    torque ceiling {TORQUE_LIMIT}/1000, {STEP_COUNTS} counts per {TICK_SECONDS}s tick')
        print(f'    aborts on: >{MAX_TEMPERATURE}C, load >{MAX_LOAD} for {MAX_LOAD_TICKS} ticks,')
        print(f'               no progress for {STALL_TICKS} ticks, or {MAX_MOVE_SECONDS}s elapsed')
        if not args.go:
            print(f'\nDRY RUN — nothing was moved. Log: {log_path}')
            print('Re-run with --go when you are holding the arm and ready.')
            return 0
        print(f'\n[3] Arming. Goal is set to the present position first so nothing jumps.')
        input('    Hold the arm, then press ENTER (Ctrl-C to back out): ')
        bus.write(servo_id, ADDR_TORQUE_LIMIT, TORQUE_LIMIT)
        bus.write(servo_id, ADDR_PROTECTIVE_TORQUE, 20)
        bus.write(servo_id, ADDR_ACCELERATION, ACCELERATION)
        bus.write(servo_id, ADDR_GOAL_VELOCITY, GOAL_VELOCITY)
        bus.write(servo_id, ADDR_GOAL_POSITION, start_position)
        bus.write(servo_id, ADDR_TORQUE_ENABLE, 1)
        torque_on = True
        for _ in range(20):
            reading = sample(bus, servo_id)
            record('holding', target_joint, servo_id, start_position, reading)
            check_safe(reading, target_joint, 'holding')
            time.sleep(TICK_SECONDS)
        print(f"    holding at {reading['position']}, load {reading['load']}, {reading['temperature']}C — good.")
        for label, target in (('out', goal_a), ('back', goal_b), ('home', start_position)):
            print(f"\n[4] Moving {label}: {reading['position']} -> {target}")
            goal = reading['position']
            move_started = time.time()
            hot_load_ticks = 0
            stuck_ticks = 0
            last_position = reading['position']
            while True:
                if goal < target:
                    goal = min(target, goal + STEP_COUNTS)
                elif goal > target:
                    goal = max(target, goal - STEP_COUNTS)
                bus.write(servo_id, ADDR_GOAL_POSITION, goal)
                time.sleep(TICK_SECONDS)
                reading = sample(bus, servo_id)
                record(f'move_{label}', target_joint, servo_id, goal, reading)
                check_safe(reading, target_joint, f'move {label}')
                hot_load_ticks = hot_load_ticks + 1 if reading['load'] > MAX_LOAD else 0
                if hot_load_ticks >= MAX_LOAD_TICKS:
                    raise Aborted(f"{target_joint} held load {reading['load']} for {MAX_LOAD_TICKS} ticks — it is pushing against something at position {reading['position']}")
                moved = abs(reading['position'] - last_position)
                arrived = abs(target - reading['position']) <= ARRIVAL_COUNTS
                stuck_ticks = stuck_ticks + 1 if moved < STALL_COUNTS and (not arrived) else 0
                last_position = reading['position']
                if stuck_ticks >= STALL_TICKS:
                    raise Aborted(f"{target_joint} stopped moving at {reading['position']} but wanted {target} — stalled. THIS is the failure mode that cooks servos.")
                if time.time() - move_started > MAX_MOVE_SECONDS:
                    raise Aborted(f"move '{label}' took longer than {MAX_MOVE_SECONDS}s — giving up rather than pushing")
                if arrived and goal == target:
                    print(f"    arrived at {reading['position']} in {time.time() - move_started:.1f}s  peak load seen {reading['load']}, {reading['temperature']}C")
                    break
        print('\n[5] All moves completed with no abort.')
        return 0
    except Aborted as e:
        print(f'\n  ABORTED: {e}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('\n  Interrupted.', file=sys.stderr)
        return 1
    finally:
        if torque_on:
            print('\n  Releasing torque — SUPPORT THE ARM, it will drop.')
            try:
                input('  Press ENTER when you are holding it: ')
            except (KeyboardInterrupt, EOFError):
                pass
            try:
                bus.write(servo_id, ADDR_TORQUE_ENABLE, 0)
                print('  torque off.')
            except Aborted:
                print('  WARNING: could not disable torque — the bus is gone. Cut power to the arm.', file=sys.stderr)
        bus.close()
        log_file.close()
        print(f'  Log written to {log_path}')
if __name__ == '__main__':
    sys.exit(main())
