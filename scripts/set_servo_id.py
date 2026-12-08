#!/usr/bin/env python3
"""Give a new servo its ID. Refuses unless exactly one servo is on the bus.

Usage:
    python set_servo_id.py --to 3
    python set_servo_id.py --to 3 --port /dev/ttyACM2
"""
import argparse
import glob
import os
import sys
import time
from pathlib import Path
LEROBOT_PYTHON = os.path.expanduser('~/miniconda3/envs/lerobot/bin/python')
try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:
    if sys.executable != LEROBOT_PYTHON and os.path.isfile(LEROBOT_PYTHON):
        os.execv(LEROBOT_PYTHON, [LEROBOT_PYTHON, os.path.abspath(__file__), *sys.argv[1:]])
    sys.exit('scservo_sdk not found. Is the lerobot env installed?')
BAUD_RATE = 1000000
ADDR_ID = (5, 1)
ADDR_LOCK = (55, 1)
ADDR_TORQUE_ENABLE = (40, 1)
ADDR_PRESENT_VOLTAGE = (62, 1)
ADDR_PRESENT_TEMPERATURE = (63, 1)
SCAN_IDS = range(0, 254)

def scan(packet, port):
    present, corrupt = ([], [])
    for servo_id in SCAN_IDS:
        _, comm, _ = packet.ping(port, servo_id)
        if comm == COMM_SUCCESS:
            present.append(servo_id)
        elif comm == -7:
            corrupt.append(servo_id)
    return (present, corrupt)

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--to', type=int, required=True, help='the ID to assign (1-253)')
    ap.add_argument('--port', help='serial port; default is the only one with exactly one servo')
    args = ap.parse_args()
    if not 1 <= args.to <= 253:
        sys.exit('--to must be between 1 and 253')
    ports = [args.port] if args.port else [str(Path(p).resolve()) for p in sorted(glob.glob('/dev/serial/by-id/*'))]
    if not ports:
        sys.exit('No serial adapters found.')
    for device_path in ports:
        port = PortHandler(device_path)
        if not port.openPort():
            print(f'  {device_path}: cannot open')
            continue
        port.setBaudRate(BAUD_RATE)
        packet = PacketHandler(0)
        present, corrupt = scan(packet, port)
        print(f'\n{device_path}')
        print(f"  answering: {(present if present else 'nothing')}")
        if corrupt:
            print(f'  COLLIDING: {corrupt}  <-- more than one servo shares each of these IDs')
        if len(present) != 1:
            if len(present) > 1:
                print('  Refusing to write: this bus has several servos, so an ID write could')
                print('  land on the wrong one. Connect the new servo on its own.')
            port.closePort()
            continue
        old_id = present[0]
        volts = packet.read1ByteTxRx(port, old_id, ADDR_PRESENT_VOLTAGE[0])[0]
        temperature = packet.read1ByteTxRx(port, old_id, ADDR_PRESENT_TEMPERATURE[0])[0]
        print(f'  exactly one servo: ID {old_id}, {volts / 10.0:.1f} V, {temperature}C')
        if old_id == args.to:
            print(f'  Already ID {args.to}. Nothing to do.')
            port.closePort()
            return 0
        if input(f'  Change ID {old_id} -> {args.to}? (yes/no): ').strip().lower() not in ('y', 'yes'):
            print('  Nothing written.')
            port.closePort()
            return 1
        packet.write1ByteTxRx(port, old_id, ADDR_TORQUE_ENABLE[0], 0)
        packet.write1ByteTxRx(port, old_id, ADDR_LOCK[0], 0)
        time.sleep(0.05)
        packet.write1ByteTxRx(port, old_id, ADDR_ID[0], args.to)
        time.sleep(0.1)
        packet.write1ByteTxRx(port, args.to, ADDR_LOCK[0], 1)
        time.sleep(0.05)
        present_after, _ = scan(packet, port)
        lock_after = packet.read1ByteTxRx(port, args.to, ADDR_LOCK[0])[0]
        print(f'  now answering: {present_after}   Lock={lock_after}')
        port.closePort()
        if present_after == [args.to]:
            print(f'\n  ID is now {args.to}, written with the EEPROM unlocked so it survives a power cycle.\n  Power-cycle the servo and re-scan to be certain before reassembling.')
            return 0
        print('\n  Something is off — re-scan before reassembling.')
        return 1
    print('\nNo bus had exactly one servo on it.')
    print('Connect the new servo ALONE to a spare adapter and run this again.')
    return 1
if __name__ == '__main__':
    sys.exit(main())
