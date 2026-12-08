#!/usr/bin/env python3
"""Ping every servo on every serial port, report which bus is the left and which the right arm, plus voltage, temperature and load.

Usage:
    python check_arms.py
    python check_arms.py --release   # torque off on every joint: HOLD THE ARMS

Adapt before use:
    - Bus identity is by servo count: 8 = left (arm + head), 9 = right (arm + wheels). Change the counts if your chains differ.
    - LEROBOT_PYTHON points at ~/miniconda3/envs/lerobot/bin/python.
"""
import glob
import os
import sys
import time
from pathlib import Path
LEROBOT_PYTHON = Path.home() / 'miniconda3' / 'envs' / 'lerobot' / 'bin' / 'python'
try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:
    if sys.executable != str(LEROBOT_PYTHON) and LEROBOT_PYTHON.is_file():
        os.execv(str(LEROBOT_PYTHON), [str(LEROBOT_PYTHON), os.path.abspath(__file__), *sys.argv[1:]])
    sys.exit(f'scservo_sdk not found, and no python at {LEROBOT_PYTHON}. Is the lerobot env installed?')
import bus_guard
JOINT_ROLES = {1: 'shoulder_pan', 2: 'shoulder_lift', 3: 'elbow_flex', 4: 'wrist_flex', 5: 'wrist_roll', 6: 'gripper'}
BUSES = {8: {'name': 'LEFT bus (arm + head)', 'roles': {**JOINT_ROLES, 7: 'head_1', 8: 'head_2'}}, 9: {'name': 'RIGHT bus (arm + wheels)', 'roles': {**JOINT_ROLES, 7: 'wheel_1', 8: 'wheel_2', 9: 'wheel_3'}}}
EXPECTED_MODE = {'wheel': 1, 'head': 0}
KNOWN_ADAPTERS: dict[str, str] = {}
BAUD_RATE = 1000000
SERVO_IDS = range(1, 16)
ADDR_PRESENT_POSITION = 56
ADDR_PRESENT_VOLTAGE = 62
ADDR_PRESENT_TEMPERATURE = 63
ADDR_OPERATING_MODE = 33
ERROR_BITS = [(1, 'voltage'), (2, 'angle'), (4, 'overheat'), (8, 'overcurrent'), (32, 'overload')]
MIN_HEALTHY_VOLTS = 10.0
MAX_HEALTHY_TEMPERATURE = 55

def describe_errors(error_byte):
    return ', '.join((name for bit, name in ERROR_BITS if error_byte & bit))

def find_arm_ports():
    found = []
    for link in sorted(glob.glob('/dev/serial/by-id/*')):
        name = Path(link).name
        usb_serial = name.split('_')[-1].split('-')[0]
        found.append((str(Path(link).resolve()), usb_serial))
    if found:
        return found
    ports = sorted(glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*'))
    return [(port, 'unknown') for port in ports]

def scan_one_arm(device_path):
    port = PortHandler(device_path)
    if not port.openPort():
        raise OSError(f'cannot open {device_path} (is another program using it?)')
    port.setBaudRate(BAUD_RATE)
    packet = PacketHandler(0)
    servos = []
    try:
        for servo_id in SERVO_IDS:
            model, comm_result, error_byte = packet.ping(port, servo_id)
            if comm_result != COMM_SUCCESS:
                continue
            raw_volts, _, _ = packet.read1ByteTxRx(port, servo_id, ADDR_PRESENT_VOLTAGE)
            temperature, _, _ = packet.read1ByteTxRx(port, servo_id, ADDR_PRESENT_TEMPERATURE)
            raw_position, _, _ = packet.read2ByteTxRx(port, servo_id, ADDR_PRESENT_POSITION)
            mode, _, _ = packet.read1ByteTxRx(port, servo_id, ADDR_OPERATING_MODE)
            magnitude = raw_position & 32767
            position = -magnitude if raw_position & 32768 else magnitude
            servos.append({'id': servo_id, 'model': model, 'errors': describe_errors(error_byte), 'volts': raw_volts / 10.0, 'temperature': temperature, 'position': position, 'mode': mode})
    finally:
        port.closePort()
    return servos

def identify(servo_count):
    return BUSES.get(servo_count)

def expected_mode_for(role):
    for prefix, mode in EXPECTED_MODE.items():
        if role.startswith(prefix):
            return mode
    return 0

def report_one_arm(device_path, usb_serial):
    board = KNOWN_ADAPTERS.get(usb_serial, 'unrecognised board')
    header = f'\n{device_path}  (adapter {usb_serial} — {board})'
    try:
        servos = scan_one_arm(device_path)
    except OSError as e:
        print(header)
        print(f'  FAILED    {e}')
        return (None, False)
    if not servos:
        print(header)
        print('  NO REPLY  the port is there but no servo answered.')
        print("            Check this bus's power supply first — an unpowered bus looks exactly like this.")
        return (None, False)
    bus = identify(len(servos))
    name = bus['name'] if bus else None
    roles = bus['roles'] if bus else {}
    print(f"\n{name or 'UNIDENTIFIED BUS'}  —  {device_path}  (adapter {usb_serial} — {board})")
    all_well = True
    for servo in servos:
        role = roles.get(servo['id'], '?')
        problems = servo['errors']
        if servo['volts'] < MIN_HEALTHY_VOLTS:
            problems = f'{problems}, low voltage' if problems else 'low voltage'
        if servo['temperature'] >= MAX_HEALTHY_TEMPERATURE:
            problems = f'{problems}, hot' if problems else 'hot'
        if role != '?':
            want = expected_mode_for(role)
            if servo['mode'] != want:
                problems = (f'{problems}, ' if problems else '') + f"mode={servo['mode']}, expected {want}"
        if problems:
            all_well = False
        print(f"  {('ok  ' if not problems else 'WARN')} ID {servo['id']:<2} {role:<14} {servo['volts']:5.1f} V {servo['temperature']:3}°C  pos {servo['position']:<6} mode={servo['mode']}" + (f'  <-- {problems}' if problems else ''))
    found_ids = [s['id'] for s in servos]
    if bus is None:
        expected = ', '.join((f"{c} = {b['name']}" for c, b in sorted(BUSES.items())))
        print(f'  {len(servos)} servos ({found_ids}) — matches no known bus ({expected}).')
        for count, b in sorted(BUSES.items()):
            if len(servos) < count:
                missing = [(i, b['roles'].get(i, '?')) for i in range(1, count + 1) if i not in found_ids]
                print(f"  If this is the {b['name']}, missing: " + ', '.join((f'ID{i}({r})' for i, r in missing)))
        print('  A servo that goes quiet mid-chain also cuts off every servo after it.')
        return (None, False)
    print(f'  {len(servos)} servos — as expected for the {name}.')
    return (name, all_well)

def watch(device_path, usb_serial):
    print(f'Watching {device_path} (adapter {usb_serial}). Ctrl-C to stop.', flush=True)
    print('Move one joint at a time and see which one makes the count change.\n', flush=True)
    previous = None
    started = time.time()
    while True:
        try:
            ids = tuple((s['id'] for s in scan_one_arm(device_path)))
        except OSError as e:
            ids = ()
            print(f'  [{time.time() - started:6.1f}s] port error: {e}', flush=True)
        if ids != previous:
            if previous is not None:
                lost = sorted(set(previous) - set(ids))
                gained = sorted(set(ids) - set(previous))
                changes = []
                if lost:
                    changes.append(f'LOST {lost}')
                if gained:
                    changes.append(f'back {gained}')
                print(f"  [{time.time() - started:6.1f}s] {len(ids)} servos   {'  '.join(changes)}", flush=True)
            else:
                print(f'  [{time.time() - started:6.1f}s] {len(ids)} servos   {list(ids)}', flush=True)
            previous = ids
        time.sleep(0.2)
ADDR_TORQUE_ENABLE = (40, 1)
ADDR_GOAL_SPEED = (46, 2)

def release_all(ports):
    print('Releasing torque on every servo (this only ever writes zeroes).\n')
    total = 0
    for device_path, usb_serial in ports:
        port = PortHandler(device_path)
        if not port.openPort():
            print(f'  {device_path}: cannot open')
            continue
        port.setBaudRate(BAUD_RATE)
        packet = PacketHandler(0)
        released, still_on = ([], [])
        for servo_id in SERVO_IDS:
            if packet.ping(port, servo_id)[1] != COMM_SUCCESS:
                continue
            was, comm, _ = packet.read1ByteTxRx(port, servo_id, ADDR_TORQUE_ENABLE[0])
            packet.write2ByteTxRx(port, servo_id, ADDR_GOAL_SPEED[0], 0)
            packet.write1ByteTxRx(port, servo_id, ADDR_TORQUE_ENABLE[0], 0)
            now, _, _ = packet.read1ByteTxRx(port, servo_id, ADDR_TORQUE_ENABLE[0])
            if now == 0:
                released.append(f"{servo_id}{('*' if was == 1 else '')}")
            else:
                still_on.append(servo_id)
            total += 1
        port.closePort()
        print(f"  {device_path}: released {' '.join(released) or 'none'}" + (f'   STILL ON: {still_on}' if still_on else ''))
    print(f'\n{total} servos checked. A * marks one that was actually still energised.')
    return 0

def main():
    bus_guard.require_free('check_arms.py')
    ports = find_arm_ports()
    if '--release' in sys.argv:
        if not ports:
            print('No serial devices found.')
            return 1
        return release_all(ports)
    if '--watch' in sys.argv:
        idx = sys.argv.index('--watch')
        which = sys.argv[idx + 1] if len(sys.argv) > idx + 1 else ''
        for device_path, usb_serial in ports:
            try:
                bus = identify(len(scan_one_arm(device_path)))
            except OSError:
                bus = None
            name = bus['name'] if bus else None
            if name and which.lower() in name.lower():
                print(f'{name} is on {device_path}.')
                try:
                    watch(device_path, usb_serial)
                except KeyboardInterrupt:
                    print('\nstopped.')
                return 0
        print(f"No arm matching '{which}' is answering right now. Use --watch left or --watch right.")
        return 1
    print('Arm connection check (read-only, nothing moves)')
    if not ports:
        print('\nNo serial devices found at all. Neither arm is plugged in, or the USB cable is dead.')
        return 1
    results = [report_one_arm(device_path, usb_serial) for device_path, usb_serial in ports]
    seen = {name for name, _ in results if name}
    missing = [b['name'] for b in BUSES.values() if b['name'] not in seen]
    print()
    for name in missing:
        print(f'NOT ANSWERING: {name}')
    total = sum((1 for name, _ in results if name))
    if all((healthy for _, healthy in results)) and (not missing):
        print(f'Both buses ready — {sum(BUSES)} servos total (6+6 joints, 3 wheels, 2 head).')
        return 0
    print('Something is wrong above — do not start teleop yet.')
    return 1
if __name__ == '__main__':
    sys.exit(main())
