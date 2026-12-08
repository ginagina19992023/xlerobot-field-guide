#!/usr/bin/env python3
"""Replay a recorded episode on the robot at a fraction of recorded speed, open loop, interruptible.

Usage:
    python safe_replay.py --root <dataset dir>             # analyse only
    python safe_replay.py --root <dataset dir> --go --speed 0.1
    python safe_replay.py --root <dataset dir> --go --episode 3 --approach

Adapt before use:
    - --calib-id defaults to xlerobot_arms_only; pass your calibration id.
    - Pass --root or --repo-id for your dataset."""
from __future__ import annotations
import argparse
import json
import signal
import sys
import time
from pathlib import Path
import numpy as np
REPO = Path(__file__).resolve().parents[1]
DEFAULT_REPO_ID = ''
DIMS = ['left_arm_shoulder_pan', 'left_arm_shoulder_lift', 'left_arm_elbow_flex', 'left_arm_wrist_flex', 'left_arm_wrist_roll', 'left_arm_gripper', 'right_arm_shoulder_pan', 'right_arm_shoulder_lift', 'right_arm_elbow_flex', 'right_arm_wrist_flex', 'right_arm_wrist_roll', 'right_arm_gripper', 'head_motor_1', 'head_motor_2', 'x.vel', 'y.vel', 'theta.vel']
ARM_DIMS = {'left': list(range(0, 6)), 'right': list(range(6, 12))}
MAX_STEP_PER_TICK = 0.5
APPROACH_STEP = 0.15
MAX_START_GAP = 25.0
STOP_TEMP_C = 55
WARN_TEMP_C = 45
CONTROL_HZ = 30

def load_episode(repo_id: str, episode: int, root: Path | None):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    ds = LeRobotDataset(repo_id, root=str(root) if root else None)
    import pandas as pd
    frames = []
    for chunk in sorted((Path(ds.root) / 'data').rglob('*.parquet')):
        df = pd.read_parquet(chunk)
        sel = df[df['episode_index'] == episode]
        if len(sel):
            frames.append(sel)
    if not frames:
        raise SystemExit(f'episode {episode} not found in {repo_id}')
    df = pd.concat(frames).sort_values('frame_index')
    return np.stack(df['action'].values).astype(np.float32)

def analyse(actions: np.ndarray, arms: list[str]) -> dict:
    moving = [i for i in range(actions.shape[1]) if np.ptp(actions[:, i]) > 0.5]
    report = {'frames': len(actions), 'seconds_at_30fps': round(len(actions) / 30, 1), 'moving_dims': [DIMS[i] for i in moving], 'commanded_dims': [DIMS[i] for a in arms for i in ARM_DIMS[a]], 'per_dim': {}}
    for a in arms:
        for i in ARM_DIMS[a]:
            col = actions[:, i]
            step = np.abs(np.diff(col)) if len(col) > 1 else np.array([0.0])
            report['per_dim'][DIMS[i]] = {'min': round(float(col.min()), 1), 'max': round(float(col.max()), 1), 'span': round(float(np.ptp(col)), 1), 'max_step': round(float(step.max()), 2), 'units_per_s': round(float(step.max()) * 30, 1)}
    return report

def detect_ports() -> tuple[str, str]:
    from scservo_sdk import PacketHandler, PortHandler
    found = {}
    for link in sorted(Path('/dev/serial/by-id').glob('*')) if Path('/dev/serial/by-id').is_dir() else sorted(Path('/dev').glob('ttyACM*')):
        dev = str(link.resolve())
        port = PortHandler(dev)
        try:
            if not port.openPort():
                continue
            port.setBaudRate(1000000)
            packet = PacketHandler(0)
            n = sum((1 for sid in range(1, 10) if packet.read2ByteTxRx(port, sid, 56)[1] == 0))
            found[n] = dev
        finally:
            try:
                port.closePort()
            except Exception:
                pass
    if 8 not in found or 9 not in found:
        raise SystemExit(f'could not identify both buses (servo counts seen: {sorted(found)}).\n  Expected one bus with 8 servos (left arm + head) and one with 9 (right arm + wheels).\n  Run check_arms.py to see what is actually answering.')
    return (found[8], found[9])

class Robot:

    def __init__(self, calib_id='xlerobot_arms_only'):
        from lerobot.robots.xlerobot import XLerobotConfig
        from lerobot.robots.xlerobot.xlerobot import XLerobot
        p1, p2 = detect_ports()
        print(f'  bus1 (left arm + head)   -> {p1}')
        print(f'  bus2 (right arm + wheels)-> {p2}')
        self.robot = XLerobot(XLerobotConfig(id=calib_id, cameras={}, port1=p1, port2=p2))

    def connect(self):
        self.robot.connect(calibrate=False)

    def read(self) -> dict:
        return self.robot.get_observation()

    def send(self, targets: dict):
        self.robot.send_action(targets)

    def temps(self, joints: list[str]) -> dict:
        out = {}
        for bus in (self.robot.bus1, self.robot.bus2):
            for name in bus.motors:
                if name in joints:
                    try:
                        out[name] = bus.read('Present_Temperature', name)
                    except Exception:
                        pass
        return out

    def relax(self):
        try:
            self.robot.bus1.disable_torque()
            self.robot.bus2.disable_torque()
        except Exception as e:
            print(f'  ! could not release torque: {e}')

    def disconnect(self):
        try:
            self.robot.disconnect()
        except Exception:
            pass
_abort = {'flag': False, 'why': ''}

def _on_signal(signum, _frame):
    _abort['flag'] = True
    _abort['why'] = f'signal {signal.Signals(signum).name}'

def clamp_towards(current: float, target: float, max_step: float) -> float:
    delta = target - current
    if abs(delta) <= max_step:
        return target
    return current + max_step * (1 if delta > 0 else -1)

def run(actions: np.ndarray, arms: list[str], speed: float, max_step: float, calib_id: str, no_gripper: bool, approach: bool=False, max_start_gap: float=MAX_START_GAP) -> int:
    idx = [i for a in arms for i in ARM_DIMS[a]]
    if no_gripper:
        idx = [i for i in idx if not DIMS[i].endswith('gripper')]
    joints = [DIMS[i] for i in idx]
    print(f"\nCommanding {len(joints)} joints: {', '.join(joints)}")
    print('Everything else -- the other arm, the head, all three wheels -- is never written.')
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    bot = Robot(calib_id)
    print('\nConnecting...')
    try:
        bot.connect()
        obs = bot.read()
        current = {j: float(obs[f'{j}.pos']) for j in joints}
        gap = {j: abs(current[j] - float(actions[0, i])) for j, i in zip(joints, idx)}
        worst = max(gap, key=gap.get)
        print(f"Gap to the trajectory's first frame: worst is {worst} at {gap[worst]:.1f} units")
        if gap[worst] > max_start_gap:
            if not approach:
                print(f'  ABORT: {gap[worst]:.1f} > {max_start_gap} allowed. The arm is nowhere\n  near where this episode begins; JUMPING there could sweep the gripper\n  through anything on the table.\n  Re-run with --approach to WALK there at the same clamped speed the\n  replay itself uses, or position the arm closer by hand.')
                return 2
            steps = int(gap[worst] / max_step) + 1
            print(f'  --approach: walking {gap[worst]:.1f} units to the start pose over {steps / CONTROL_HZ:.0f}s at {max_step * CONTROL_HZ:.0f} units/s', flush=True)
            for _ in range(steps):
                if _abort['flag']:
                    print(f"\n  stopped during --approach walk ({_abort['why']})")
                    return 1
                for j, i in zip(joints, idx):
                    d = float(actions[0, i]) - current[j]
                    current[j] += max(-max_step, min(max_step, d))
                bot.send({f'{j}.pos': v for j, v in current.items()})
                time.sleep(1.0 / CONTROL_HZ)
            gap = {j: abs(current[j] - float(actions[0, i])) for j, i in zip(joints, idx)}
            print(f'  arrived: worst gap now {max(gap.values()):.1f} units', flush=True)
        temps = bot.temps(joints)
        if temps:
            hot = max(temps, key=temps.get)
            print(f'Temperatures: hottest commanded joint {hot} at {temps[hot]} C')
            if temps[hot] >= STOP_TEMP_C:
                print(f'  ABORT: {temps[hot]} C is at or above the {STOP_TEMP_C} C limit.')
                return 2
        target0 = {j: float(actions[0, i]) for j, i in zip(joints, idx)}
        moves = {j: target0[j] - current[j] for j in joints}
        biggest = max((abs(v) for v in moves.values()))
        secs = biggest / APPROACH_STEP / CONTROL_HZ
        print(f'\nPhase 1: approach at {APPROACH_STEP} units/tick = {APPROACH_STEP * CONTROL_HZ:.0f} units/s (slowest part of the run)')
        for j in joints:
            if abs(moves[j]) > 0.05:
                print(f'    {j:<26} {current[j]:>7.1f} -> {target0[j]:>7.1f}  ({moves[j]:+.1f} units, {abs(moves[j]) / APPROACH_STEP / CONTROL_HZ:.1f}s)')
        print(f'  largest move {biggest:.1f} units, so this phase takes about {secs:.0f}s')
        for _ in range(int(MAX_START_GAP / APPROACH_STEP) + 40):
            if _abort['flag']:
                print(f"\n  stopped during approach ({_abort['why']})")
                return 1
            current = {j: clamp_towards(current[j], target0[j], APPROACH_STEP) for j in joints}
            bot.send({f'{j}.pos': v for j, v in current.items()})
            if all((abs(current[j] - target0[j]) < 0.05 for j in joints)):
                break
            time.sleep(1 / CONTROL_HZ)
        print('  at start pose.')
        n = len(actions)
        print(f'\nPhase 2: replaying {n} frames at {speed:.0%} speed (~{n / 30 / speed:.0f}s). Ctrl-C stops immediately.\n')
        ticks = int(n / speed)
        t_start = time.time()
        last_report = 0.0
        for tick in range(ticks):
            if _abort['flag']:
                print(f"\n  STOPPED ({_abort['why']}) at {tick / ticks:.0%}")
                break
            pos = tick * speed
            lo = min(int(pos), n - 1)
            hi = min(lo + 1, n - 1)
            frac = pos - lo
            desired = {j: float(actions[lo, i] * (1 - frac) + actions[hi, i] * frac) for j, i in zip(joints, idx)}
            current = {j: clamp_towards(current[j], desired[j], max_step) for j in joints}
            bot.send({f'{j}.pos': v for j, v in current.items()})
            now = time.time()
            if now - last_report >= 2.0:
                last_report = now
                temps = bot.temps(joints)
                if temps:
                    hot = max(temps, key=temps.get)
                    flag = '  HOT' if temps[hot] >= WARN_TEMP_C else ''
                    print(f'  {tick / ticks:5.0%}  frame {lo}/{n}  hottest {hot} {temps[hot]}C{flag}')
                    if temps[hot] >= STOP_TEMP_C:
                        print(f'  ABORT: {hot} reached {temps[hot]} C')
                        break
            time.sleep(1 / CONTROL_HZ)
        else:
            print(f'\n  finished all {n} frames in {time.time() - t_start:.0f}s')
        return 0
    finally:
        print('\nHolding position, then releasing torque...')
        time.sleep(0.5)
        bot.relax()
        bot.disconnect()
        print('  torque off, disconnected.')

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--repo-id', default=DEFAULT_REPO_ID)
    ap.add_argument('--root', type=Path, default=None, help='local dataset dir')
    ap.add_argument('--episode', type=int, default=0)
    ap.add_argument('--arms', default='right', choices=['right', 'left', 'both'])
    ap.add_argument('--allow-partial', action='store_true', help='replay only the selected arm even though the episode moves the other one too. The uncommanded arm stays limp wherever it sagged, which is not where the recording assumed it was.')
    ap.add_argument('--speed', type=float, default=0.1, help='fraction of recorded speed (default 0.1 = ten times slower)')
    ap.add_argument('--approach', action='store_true', help="if the arm is far from the episode's first pose, walk it there at the same clamped speed instead of refusing. Needed after any torque release, because a limp arm always sags away from the start pose.")
    ap.add_argument('--max-start-gap', type=float, default=MAX_START_GAP, help=f'refuse to start beyond this gap (default {MAX_START_GAP})')
    ap.add_argument('--max-step', type=float, default=MAX_STEP_PER_TICK, help=f'max normalised units per tick (default {MAX_STEP_PER_TICK})')
    ap.add_argument('--no-gripper', action='store_true', help='leave the gripper alone')
    ap.add_argument('--calib-id', default='xlerobot_arms_only')
    ap.add_argument('--go', action='store_true', help='actually move. Without this the script only analyses.')
    ap.add_argument('--yes', action='store_true', help='skip the typed confirmation (for launching from a dashboard that confirms in its own UI)')
    args = ap.parse_args()
    if not 0.01 <= args.speed <= 1.0:
        print('--speed must be between 0.01 and 1.0')
        return 2
    if not args.repo_id and not args.root:
        print('give --repo-id <hf-user>/<dataset> or --root <dataset dir>')
        return 2
    arms = ['left', 'right'] if args.arms == 'both' else [args.arms]
    print(f'Loading {args.repo_id} episode {args.episode} ...')
    actions = load_episode(args.repo_id, args.episode, args.root)
    rep = analyse(actions, arms)
    print(f"\n{rep['frames']} frames = {rep['seconds_at_30fps']}s recorded at 30 fps")
    print(f"At --speed {args.speed} this run takes about {rep['seconds_at_30fps'] / args.speed:.0f}s")
    print(f'\nDimensions that actually move in this episode:')
    print(f"  {', '.join(rep['moving_dims']) or '(none)'}")
    print(f'\nWhat this run would command:')
    print(f"  {'joint':<26}{'min':>8}{'max':>8}{'span':>8}{'peak units/s recorded':>24}")
    for j, v in rep['per_dim'].items():
        print(f"  {j:<26}{v['min']:>8}{v['max']:>8}{v['span']:>8}{v['units_per_s']:>24}")
    capped = args.max_step * CONTROL_HZ
    print(f'\n  Per-tick clamp {args.max_step} units caps actual speed at {capped:.0f} units/s')
    print(f'  regardless of the numbers above.')
    moving_arms = {a for a in ('left', 'right') if any((DIMS[i] in rep['moving_dims'] for i in ARM_DIMS[a]))}
    uncommanded = sorted(moving_arms - set(arms))
    if uncommanded:
        which = ' and '.join((f'{a} arm' for a in uncommanded))
        print(f'\n  !! This episode MOVES the {which}, which --arms {args.arms} will not command.')
        print(f"     That arm stays limp wherever it sagged to, while the {'/'.join(arms)} arm")
        print(f'     traces a path recorded with it moving clear. They can collide.')
        print(f'     Use --arms both, or --allow-partial to accept the risk.')
    if not args.go:
        print('\nDRY RUN -- nothing moved. Re-run with --go when you are ready.')
        return 0
    if uncommanded and (not args.allow_partial):
        print(f'\nREFUSING: --arms {args.arms} would leave the {which} uncommanded while this episode moves it.\n  Re-run with --arms both, or --allow-partial if you are certain the arms cannot reach each other.')
        return 2
    print('\n' + '=' * 72)
    print('  ABOUT TO MOVE THE ROBOT')
    print('  - clear the table of anything you do not want hit')
    print('  - keep a hand near the power switch')
    print('  - Ctrl-C stops immediately and releases torque')
    print('=' * 72)
    if args.yes:
        print('\n--yes given: starting in 5s. Stop the job now if this is not what you want.')
        for remaining in range(5, 0, -1):
            print(f'  {remaining}...', flush=True)
            time.sleep(1)
    else:
        try:
            if input("\nType 'yes' to proceed: ").strip().lower() != 'yes':
                print('cancelled.')
                return 1
        except (EOFError, KeyboardInterrupt):
            print('\ncancelled.')
            return 1
    return run(actions, arms, args.speed, args.max_step, args.calib_id, args.no_gripper, approach=args.approach, max_start_gap=args.max_start_gap)
if __name__ == '__main__':
    sys.exit(main())
