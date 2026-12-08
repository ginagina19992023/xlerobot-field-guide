#!/usr/bin/env python3
"""Rotate one wrist_roll about 15 degrees and see which camera image changes, to tell left and right wrist cameras apart.

Usage:
    python identify_cameras.py
    python identify_cameras.py --arm right --degrees 20

Adapt before use:
    - LEROBOT_PY defaults to ~/miniconda3/envs/lerobot/bin/python; set XLEROBOT_PY to use another env.
    - _BYPATH holds the Jetson's USB controller path (platform-3610000.usb).
"""
from __future__ import annotations
import argparse
import os
import subprocess
import sys
import time
from pathlib import Path
try:
    import cv2
    import numpy as np
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:
    LEROBOT_PY = Path(os.environ.get('XLEROBOT_PY', Path.home() / 'miniconda3/envs/lerobot/bin/python'))
    if LEROBOT_PY.exists() and Path(sys.executable) != LEROBOT_PY:
        raise SystemExit(subprocess.call([str(LEROBOT_PY), __file__, *sys.argv[1:]]))
    raise
BAUD_RATE = 1000000
WRIST_ROLL_ID = 5
ADDR_TORQUE_ENABLE = (40, 1)
ADDR_GOAL_POSITION = (42, 2)
ADDR_PRESENT_POSITION = (56, 2)
COUNTS_PER_DEG = 4096 / 360
BUS_SERVO_COUNT = {'left': 8, 'right': 9}
_BYPATH = '/dev/v4l/by-path/platform-3610000.usb-usb-0:{}-video-index0'
RGB_NODES = [_BYPATH.format('2.3.2:1.0'), _BYPATH.format('2.3.3:1.0')]
KNOWN = {_BYPATH.format('2.3.1:1.4'): 'head (Orbbec Gemini 335 RGB)'}

class Bus:

    def __init__(self, device: str):
        self.port = PortHandler(device)
        if not self.port.openPort():
            raise RuntimeError(f'cannot open {device}')
        self.port.setBaudRate(BAUD_RATE)
        self.packet = PacketHandler(0)

    def read(self, sid: int, reg: tuple[int, int]) -> int | None:
        addr, size = reg
        fn = self.packet.read1ByteTxRx if size == 1 else self.packet.read2ByteTxRx
        value, comm, err = fn(self.port, sid, addr)
        return value if comm == COMM_SUCCESS and err == 0 else None

    def write(self, sid: int, reg: tuple[int, int], value: int) -> bool:
        addr, size = reg
        fn = self.packet.write1ByteTxRx if size == 1 else self.packet.write2ByteTxRx
        comm, err = fn(self.port, sid, addr, value)
        return comm == COMM_SUCCESS and err == 0

    def count_servos(self, limit: int=10) -> int:
        return sum((1 for sid in range(1, limit) if self.read(sid, ADDR_PRESENT_POSITION) is not None))

    def close(self) -> None:
        self.port.closePort()

def find_bus(which: str) -> Bus:
    want = BUS_SERVO_COUNT[which]
    for device in sorted(Path('/dev').glob('ttyACM*')):
        try:
            bus = Bus(str(device))
        except RuntimeError:
            continue
        found = bus.count_servos()
        if found == want:
            print(f'  {device}: {found} servos -> {which.upper()} arm')
            return bus
        print(f'  {device}: {found} servos (not {which})')
        bus.close()
    raise SystemExit(f'no bus with {want} servos -- is the robot powered? is another program holding it?')

def grab(node: str, warmup: int=8):
    cap = cv2.VideoCapture(node, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        cap.release()
        return None
    frame = None
    for _ in range(warmup):
        ok, f = cap.read()
        if ok:
            frame = f
    cap.release()
    return None if frame is None else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.int16)

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--arm', choices=['left', 'right'], default='left')
    ap.add_argument('--degrees', type=float, default=15.0, help='wrist_roll sweep (default 15)')
    args = ap.parse_args()
    nodes = [n for n in RGB_NODES if Path(n).exists() and n not in KNOWN]
    print(f"Identifying {args.arm.upper()} wrist camera among: {', '.join(nodes)}")
    for node, label in KNOWN.items():
        print(f'  {node} already known: {label}')
    if len(nodes) < 2:
        print('\nNothing to disambiguate.')
        return 0
    print('\nLocating the bus...')
    bus = find_bus(args.arm)
    sid = WRIST_ROLL_ID
    start = bus.read(sid, ADDR_PRESENT_POSITION)
    if start is None:
        bus.close()
        raise SystemExit(f'wrist_roll (ID {sid}) did not answer on the {args.arm} arm')
    torque_was = bus.read(sid, ADDR_TORQUE_ENABLE)
    delta = int(args.degrees * COUNTS_PER_DEG)
    target = max(0, min(4095, start + delta))
    if abs(target - start) < 40:
        target = max(0, min(4095, start - delta))
    print(f'  wrist_roll at {start} -> will move to {target} ({args.degrees:g} deg)')
    try:
        print('\nBaseline frames...')
        before = {n: grab(n) for n in nodes}
        for n, f in before.items():
            print(f"  {n}: {('ok' if f is not None else 'FAILED TO OPEN')}")
        if any((f is None for f in before.values())):
            raise SystemExit('could not read every camera -- is camera_view.py still running?')
        print(f'\nMoving {args.arm} wrist_roll...')
        bus.write(sid, ADDR_TORQUE_ENABLE, 1)
        bus.write(sid, ADDR_GOAL_POSITION, target)
        time.sleep(1.5)
        reached = bus.read(sid, ADDR_PRESENT_POSITION)
        print(f'  reached {reached} (moved {abs((reached or start) - start)} counts)')
        if reached is not None and abs(reached - start) < 30:
            print('  WARNING: the joint barely moved. The result below will not be meaningful.')
        print('\nFrames after the move...')
        after = {n: grab(n) for n in nodes}
        print(f"\n{'node':<16}{'mean abs diff':>15}")
        scores = {}
        for n in nodes:
            if after[n] is None:
                print(f"{n:<16}{'read failed':>15}")
                continue
            scores[n] = float(np.abs(after[n] - before[n]).mean())
            print(f'{n:<16}{scores[n]:>15.2f}')
        if len(scores) < 2:
            print('\nInconclusive -- not enough cameras read successfully.')
            return 1
        ranked = sorted(scores.items(), key=lambda kv: kv[1], reverse=True)
        (win, hi), (_, lo) = (ranked[0], ranked[1])
        print()
        if hi < 3.0:
            print('INCONCLUSIVE: nothing changed much. Try --degrees 30, or check the arm moved.')
            return 1
        if hi < lo * 2.0:
            print(f'INCONCLUSIVE: {hi:.1f} vs {lo:.1f} is too close to call. Try a larger --degrees,')
            print("or make sure nobody walked through the other camera's view during the test.")
            return 1
        other = ranked[1][0]
        opposite = 'right' if args.arm == 'left' else 'left'
        print(f'RESULT: {win} is the {args.arm.upper()} wrist camera  ({hi:.1f} vs {lo:.1f})')
        print(f'        {other} is therefore the {opposite.upper()} wrist camera')
        for node, label in KNOWN.items():
            print(f'        {node} is the {label}')
        print('\n--robot.cameras argument for this rig:')
        head_node = next(iter(KNOWN))
        cams = {'left_arm_wrist': None, 'right_arm_wrist': None, 'head': head_node}
        cams[f'{args.arm}_arm_wrist'] = win
        cams[f'{opposite}_arm_wrist'] = other
        size = {'head': (424, 240)}
        body = ', '.join((f"{name}: {{type: opencv, index_or_path: '{path}', width: {size.get(name, (640, 480))[0]}, height: {size.get(name, (640, 480))[1]}, fps: 30}}" for name, path in cams.items()))
        print(f'  --robot.cameras="{{ {body} }}"')
        return 0
    finally:
        print('\nRestoring...')
        bus.write(sid, ADDR_GOAL_POSITION, start)
        time.sleep(1.2)
        if not torque_was:
            bus.write(sid, ADDR_TORQUE_ENABLE, 0)
        print(f"  wrist_roll back to {bus.read(sid, ADDR_PRESENT_POSITION)}, torque {('held' if torque_was else 'released')}")
        bus.close()
if __name__ == '__main__':
    sys.exit(main())
