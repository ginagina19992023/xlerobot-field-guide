#!/usr/bin/env python3
"""Aims the head camera and leaves torque on, without starting teleop; saves and restores named presets.

Usage:
    python head_aim.py --read
    python head_aim.py --pan 2100 --tilt 1950
    python head_aim.py --save-preset my-view
    python head_aim.py --preset my-view

Adapt before use:
    - Presets are saved to configs/head_presets.json."""
from __future__ import annotations
import argparse
import json
import os
import sys
import time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import bus_guard
LEROBOT_PYTHON = Path.home() / 'miniconda3' / 'envs' / 'lerobot' / 'bin' / 'python'
try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:
    if sys.executable != str(LEROBOT_PYTHON) and LEROBOT_PYTHON.is_file():
        os.execv(str(LEROBOT_PYTHON), [str(LEROBOT_PYTHON), os.path.abspath(__file__), *sys.argv[1:]])
    sys.exit('scservo_sdk not found')
import vr_extras
BAUD = 1000000
ADDR_TORQUE_ENABLE = 40
ADDR_GOAL_POSITION = 42
ADDR_PRESENT_POSITION = 56
ADDR_TORQUE_LIMIT = 48
PAN_ID, TILT_ID = (vr_extras.HEAD_PAN_ID, vr_extras.HEAD_TILT_ID)
PAN_LIMITS, TILT_LIMITS = (vr_extras.HEAD_PAN_LIMITS, vr_extras.HEAD_TILT_LIMITS)
STEP_PER_TICK = 25
PRESETS = Path(__file__).resolve().parents[1] / 'configs' / 'head_presets.json'

def head_bus() -> str:
    import check_arms
    for device in bus_guard.serial_devices():
        try:
            bus = check_arms.identify(len(check_arms.scan_one_arm(device)))
        except Exception:
            continue
        if bus and bus['name'].startswith('LEFT'):
            return device
    raise SystemExit('no LEFT bus (8 servos) found — is the robot powered?')

class Head:

    def __init__(self, device: str):
        self.port = PortHandler(device)
        if not self.port.openPort():
            raise SystemExit(f'cannot open {device}')
        self.port.setBaudRate(BAUD)
        self.packet = PacketHandler(0)

    def read(self, sid: int, addr: int, size: int=2, retries: int=4):
        fn = self.packet.read1ByteTxRx if size == 1 else self.packet.read2ByteTxRx
        for attempt in range(retries):
            v, comm, err = fn(self.port, sid, addr)
            if comm == COMM_SUCCESS and err == 0:
                return v
            time.sleep(0.02)
        return None

    def write(self, sid: int, addr: int, value: int, size: int=2) -> bool:
        fn = self.packet.write1ByteTxRx if size == 1 else self.packet.write2ByteTxRx
        comm, err = fn(self.port, sid, addr, int(value))
        return comm == COMM_SUCCESS and err == 0

    def pose(self) -> tuple[int | None, int | None]:
        return (self.read(PAN_ID, ADDR_PRESENT_POSITION), self.read(TILT_ID, ADDR_PRESENT_POSITION))

    def go(self, pan: int | None, tilt: int | None, verbose: bool=True) -> tuple[int, int]:
        cur_pan, cur_tilt = self.pose()
        if cur_pan is None or cur_tilt is None:
            raise SystemExit('head servos did not answer')
        pan = cur_pan if pan is None else max(PAN_LIMITS[0], min(PAN_LIMITS[1], int(pan)))
        tilt = cur_tilt if tilt is None else max(TILT_LIMITS[0], min(TILT_LIMITS[1], int(tilt)))
        for sid in (PAN_ID, TILT_ID):
            self.write(sid, ADDR_TORQUE_LIMIT, vr_extras.HEAD_TORQUE_LIMIT)
        self.write(PAN_ID, ADDR_GOAL_POSITION, cur_pan)
        self.write(TILT_ID, ADDR_GOAL_POSITION, cur_tilt)
        for sid in (PAN_ID, TILT_ID):
            self.write(sid, ADDR_TORQUE_ENABLE, 1, size=1)
        while cur_pan != pan or cur_tilt != tilt:
            cur_pan += max(-STEP_PER_TICK, min(STEP_PER_TICK, pan - cur_pan))
            cur_tilt += max(-STEP_PER_TICK, min(STEP_PER_TICK, tilt - cur_tilt))
            self.write(PAN_ID, ADDR_GOAL_POSITION, cur_pan)
            self.write(TILT_ID, ADDR_GOAL_POSITION, cur_tilt)
            time.sleep(0.02)
        if verbose:
            print(f'head at pan={pan} tilt={tilt} (torque left ON so the aim survives)')
        return (pan, tilt)

    def close(self):
        self.port.closePort()
BACKUP = PRESETS.with_suffix('.json.bak')

def load_presets() -> dict:
    for f in (PRESETS, BACKUP):
        if not f.is_file():
            continue
        try:
            d = json.loads(f.read_text())
        except Exception as e:
            print(f'[head_aim] {f.name} is unreadable ({e})', file=sys.stderr)
            continue
        if f is BACKUP:
            print(f'[head_aim] recovered presets from {f.name}', file=sys.stderr)
        return d
    return {}

def save_preset(name: str, pan: int, tilt: int, note: str='') -> dict:
    d = load_presets()
    d[name] = {'pan': int(pan), 'tilt': int(tilt), 'note': note, 'saved_at': time.strftime('%Y-%m-%dT%H:%M:%S')}
    PRESETS.parent.mkdir(parents=True, exist_ok=True)
    if PRESETS.is_file():
        try:
            BACKUP.write_text(PRESETS.read_text())
        except OSError as e:
            print(f'[head_aim] could not refresh {BACKUP.name}: {e}', file=sys.stderr)
    tmp = PRESETS.with_suffix('.json.tmp')
    with open(tmp, 'w') as fh:
        json.dump(d, fh, indent=2, ensure_ascii=False)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, PRESETS)
    return d[name]

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--read', action='store_true')
    ap.add_argument('--pan', type=int)
    ap.add_argument('--tilt', type=int)
    ap.add_argument('--nudge-pan', type=int, default=0)
    ap.add_argument('--nudge-tilt', type=int, default=0)
    ap.add_argument('--preset', help='recall a saved preset by name')
    ap.add_argument('--save-preset', help='save the CURRENT pose under this name')
    ap.add_argument('--note', default='', help='what this view is for, stored with the preset')
    ap.add_argument('--list', action='store_true', dest='do_list')
    ap.add_argument('--release', action='store_true', help='drop head torque so it can be posed BY HAND. It will droop under gravity until --hold; that is the trade, and it is why torque is normally left on.')
    ap.add_argument('--hold', action='store_true', help='lock the head wherever it is right now (use after --release)')
    ap.add_argument('--json', action='store_true')
    args = ap.parse_args()
    if args.do_list:
        print(json.dumps(load_presets(), indent=2, ensure_ascii=False))
        return 0
    bus_guard.require_free('head_aim.py')
    head = Head(head_bus())
    try:
        pan, tilt = head.pose()
        if pan is None or tilt is None:
            sys.exit('head servos did not answer after retries — is another program on the bus?')
        if args.release:
            for sid in (PAN_ID, TILT_ID):
                head.write(sid, ADDR_TORQUE_ENABLE, 0, size=1)
            out = {'released': True, 'pan': pan, 'tilt': tilt}
            print(json.dumps(out) if args.json else 'head torque OFF — pose it by hand, then --hold. It will droop until you do.')
            return 0
        if args.hold:
            for sid, cur in ((PAN_ID, pan), (TILT_ID, tilt)):
                head.write(sid, ADDR_TORQUE_LIMIT, vr_extras.HEAD_TORQUE_LIMIT)
                head.write(sid, ADDR_GOAL_POSITION, cur)
                head.write(sid, ADDR_TORQUE_ENABLE, 1, size=1)
            out = {'held': True, 'pan': pan, 'tilt': tilt}
            print(json.dumps(out) if args.json else f'head locked at pan={pan} tilt={tilt}')
            return 0
        if args.read:
            out = {'pan': pan, 'tilt': tilt, 'pan_limits': list(PAN_LIMITS), 'tilt_limits': list(TILT_LIMITS)}
            print(json.dumps(out) if args.json else f'head pan={pan} {PAN_LIMITS}  tilt={tilt} {TILT_LIMITS}')
            return 0
        if args.save_preset:
            saved = save_preset(args.save_preset, pan, tilt, args.note)
            print(json.dumps({'name': args.save_preset, **saved}) if args.json else f"saved '{args.save_preset}': pan={pan} tilt={tilt}")
            return 0
        target_pan, target_tilt = (args.pan, args.tilt)
        if args.preset:
            p = load_presets().get(args.preset)
            if not p:
                sys.exit(f'no preset named {args.preset!r} — try --list')
            target_pan, target_tilt = (p['pan'], p['tilt'])
        if args.nudge_pan:
            target_pan = (target_pan if target_pan is not None else pan) + args.nudge_pan
        if args.nudge_tilt:
            target_tilt = (target_tilt if target_tilt is not None else tilt) + args.nudge_tilt
        if target_pan is None and target_tilt is None:
            sys.exit('nothing to do — give --pan/--tilt, --nudge-*, --preset, or --read')
        pan, tilt = head.go(target_pan, target_tilt, verbose=not args.json)
        if args.json:
            print(json.dumps({'pan': pan, 'tilt': tilt}))
        return 0
    finally:
        head.close()
if __name__ == '__main__':
    raise SystemExit(main())
