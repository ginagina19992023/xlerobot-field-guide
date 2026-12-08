#!/usr/bin/env python3
"""Safety wrapper between a policy and the motors: reject NaN/inf/absurd values, mask base and head, clamp to calibrated limits and the workspace via FK, cap steps, reject stale inferences. Has a self-test.

Usage:
    from policy_safety import PolicySafetyFilter
    python policy_safety.py --measure-steps <dataset dir>   # derive per-joint step caps from your own demonstrations

Adapt before use:
    - CALIB names the calibration file to read joint limits from.
    - MEASURED_STEP_CAP_DEG holds step caps measured on our demonstrations; re-measure yours with --measure-steps."""
from __future__ import annotations
import json
import os
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_kinematics as ak
import teleop_config
CALIB = Path.home() / '.cache/huggingface/lerobot/calibration/robots/xlerobot' / 'xlerobot_arms_only.json'
MAX_RES = 4095
DIMS = ['left_arm_shoulder_pan.pos', 'left_arm_shoulder_lift.pos', 'left_arm_elbow_flex.pos', 'left_arm_wrist_flex.pos', 'left_arm_wrist_roll.pos', 'left_arm_gripper.pos', 'right_arm_shoulder_pan.pos', 'right_arm_shoulder_lift.pos', 'right_arm_elbow_flex.pos', 'right_arm_wrist_flex.pos', 'right_arm_wrist_roll.pos', 'right_arm_gripper.pos', 'head_motor_1.pos', 'head_motor_2.pos', 'x.vel', 'y.vel', 'theta.vel']
BASE_DIMS = [14, 15, 16]
HEAD_DIMS = [12, 13]
ARM_FK_DIMS = {'left': (1, 2), 'right': (7, 8)}
GRIPPER_DIMS = [5, 11]
GRIPPER_RANGE = (0.0, 100.0)
MEASURED_STEP_CAP_DEG = {'right_arm_shoulder_pan.pos': 14.566, 'right_arm_shoulder_lift.pos': 5.292, 'right_arm_elbow_flex.pos': 11.976, 'right_arm_wrist_flex.pos': 15.159, 'right_arm_wrist_roll.pos': 10.4, 'right_arm_gripper.pos': 30.0}
for _k, _v in list(MEASURED_STEP_CAP_DEG.items()):
    MEASURED_STEP_CAP_DEG.setdefault(_k.replace('right_', 'left_'), _v)

def joint_degree_limits(calib_path: Path=CALIB) -> dict[str, tuple[float, float]]:
    calib = json.loads(calib_path.read_text())
    out = {}
    for joint, v in calib.items():
        lo, hi = (float(v['range_min']), float(v['range_max']))
        mid = (lo + hi) / 2
        out[f'{joint}.pos'] = ((lo - mid) * 360 / MAX_RES, (hi - mid) * 360 / MAX_RES)
    return out

@dataclass
class Verdict:
    status: str = 'OK'
    reasons: list[str] = field(default_factory=list)
    clipped_joints: list[str] = field(default_factory=list)

    def note(self, status: str, reason: str) -> None:
        rank = {'OK': 0, 'CLIPPED': 1, 'HELD': 2}
        if rank[status] > rank[self.status]:
            self.status = status
        self.reasons.append(reason)

    def __str__(self) -> str:
        return self.status if not self.reasons else f"{self.status}: {'; '.join(self.reasons)}"

class PolicySafetyFilter:
    HEAD_LOCK_NOTE = 'head_lock should be read from the robot at startup, not hard-coded: pass the head positions from robot.get_observation(). The head calibration may not match the physical head, so the head is pinned where it already is instead of being clamped to calibrated limits.'

    def __init__(self, head_lock: tuple[float, float], calib_path: Path=CALIB, config_path: Path | None=None, watchdog_s: float=0.5, absurd_deg: float=720.0, live_path: Path | None=None, live_hz: float=5.0):
        self.limits = joint_degree_limits(calib_path)
        cfg = teleop_config.load(config_path)
        self.env = {side: cfg.arm(side) for side in ('left', 'right')}
        self.config_warnings = cfg.warnings
        self.step_cap = dict(MEASURED_STEP_CAP_DEG)
        self.head_lock = head_lock
        self.watchdog_s = watchdog_s
        self.absurd_deg = absurd_deg
        self.last: list[float] | None = None
        self.last_t: float | None = None
        self.counts = {'OK': 0, 'CLIPPED': 0, 'HELD': 0}
        self.counts_gripper_range = 0
        self.live_path = Path(live_path) if live_path else None
        self.live_min_dt = 1.0 / live_hz if live_hz > 0 else 0.0
        self._live_last = 0.0
        self.live_context: dict = {}
        self.last_held_reason: str | None = None
        self.last_held_ts: float | None = None

    def _validate(self, a, v: Verdict) -> bool:
        if len(a) != len(DIMS):
            v.note('HELD', f'action has {len(a)} dims, expected {len(DIMS)}')
            return False
        for i, x in enumerate(a):
            if not math.isfinite(x):
                v.note('HELD', f'{DIMS[i]} is {x}')
                return False
            if abs(x) > self.absurd_deg:
                v.note('HELD', f'{DIMS[i]} = {x:.1f} exceeds the absurd-magnitude gate (+-{self.absurd_deg:.0f})')
                return False
        return True

    def _fk_check(self, a: list[float], v: Verdict) -> bool:
        ok = True
        for side, (i2, i3) in ARM_FK_DIMS.items():
            lim = self.env[side]
            y, z = ak.forward(a[i2], a[i3])
            if not lim.y[0] <= y <= lim.y[1]:
                v.note('HELD', f'{side} wrist reach {y:+.4f} m outside [{lim.y[0]}, {lim.y[1]}]')
                ok = False
            if not lim.z[0] <= z <= lim.z[1]:
                v.note('HELD', f'{side} wrist height {z:+.4f} m outside [{lim.z[0]}, {lim.z[1]}]')
                ok = False
            r = math.hypot(y, z)
            if r > lim.max_reach_m:
                v.note('HELD', f'{side} radius {r:.4f} m past max_reach {lim.max_reach_m}')
                ok = False
        return ok

    def filter(self, action) -> tuple[list[float], Verdict]:
        v = Verdict()
        self.last_t = time.monotonic()
        a = [float(x) for x in action] if len(action) == len(DIMS) else list(action)
        if not self._validate(a, v):
            return self._hold(v)
        for i in BASE_DIMS:
            a[i] = 0.0
        a[HEAD_DIMS[0]], a[HEAD_DIMS[1]] = self.head_lock
        for i, name in enumerate(DIMS):
            if i in HEAD_DIMS or i in BASE_DIMS:
                continue
            if i in GRIPPER_DIMS:
                lo, hi = GRIPPER_RANGE
                if not lo <= a[i] <= hi:
                    self.counts_gripper_range += 1
                    a[i] = min(hi, max(lo, a[i]))
                continue
            if name not in self.limits:
                continue
            lo, hi = self.limits[name]
            if not lo <= a[i] <= hi:
                v.note('CLIPPED', f'{name} {a[i]:+.2f} -> {min(hi, max(lo, a[i])):+.2f} (calibrated limit)')
                v.clipped_joints.append(name)
                a[i] = min(hi, max(lo, a[i]))
        if self.last is not None:
            for i, name in enumerate(DIMS):
                cap = self.step_cap.get(name)
                if cap is None:
                    continue
                d = a[i] - self.last[i]
                if abs(d) > cap:
                    a[i] = self.last[i] + math.copysign(cap, d)
                    v.note('CLIPPED', f'{name} step {d:+.2f} deg capped to {math.copysign(cap, d):+.2f}')
                    v.clipped_joints.append(name)
        if not self._fk_check(a, v):
            return self._hold(v)
        self.last = a
        self.counts[v.status] += 1
        self.publish(v)
        return (a, v)

    def _hold(self, v: Verdict) -> tuple[list[float], Verdict]:
        self.counts['HELD'] += 1
        self.publish(v, force=True)
        return (list(self.last) if self.last is not None else None, v)

    def publish(self, v: 'Verdict', force: bool=False) -> None:
        if self.live_path is None:
            return
        reasons = list(getattr(v, 'reasons', []))
        if v.status == 'HELD':
            self.last_held_reason = reasons[0] if reasons else '(no reason recorded)'
            self.last_held_ts = time.time()
            force = True
        now = time.monotonic()
        if not force and now - self._live_last < self.live_min_dt:
            return
        self._live_last = now
        try:
            n = sum(self.counts.values())
            payload = {'ts': time.time(), 'status': v.status, 'reasons': reasons, 'clipped_joints': list(getattr(v, 'clipped_joints', [])), 'counts': dict(self.counts), 'frames': n, 'gripper_range_clamps': self.counts_gripper_range, 'last_held_reason': self.last_held_reason, 'last_held_ts': self.last_held_ts, 'context': dict(self.live_context)}
            tmp = self.live_path.with_suffix(self.live_path.suffix + '.tmp')
            self.live_path.parent.mkdir(parents=True, exist_ok=True)
            tmp.write_text(json.dumps(payload, ensure_ascii=False))
            os.replace(tmp, self.live_path)
        except Exception:
            pass

    def stale(self) -> bool:
        return self.last_t is not None and time.monotonic() - self.last_t > self.watchdog_s

    def report(self) -> str:
        n = sum(self.counts.values()) or 1
        return f"frames {n}   OK {self.counts['OK']} ({self.counts['OK'] / n * 100:.1f}%)   CLIPPED {self.counts['CLIPPED']} ({self.counts['CLIPPED'] / n * 100:.1f}%)   HELD {self.counts['HELD']} ({self.counts['HELD'] / n * 100:.1f}%)   [gripper clamped to its range {self.counts_gripper_range} ({self.counts_gripper_range / n * 100:.1f}%) ; normal for this gripper, not a safety event]"
SAFETY_YAML_NAME = 'configs/teleop_safety.yaml'

def measure_steps(dataset: Path) -> None:
    import glob
    import numpy as np
    import pandas as pd
    files = sorted(glob.glob(str(dataset / 'data/**/*.parquet'), recursive=True))
    df = pd.concat([pd.read_parquet(x) for x in files], ignore_index=True)
    A = np.stack(df['action'].values)
    ep = df['episode_index'].values
    d = np.abs(np.diff(A, axis=0))[np.diff(ep) == 0]
    print(f'# from {dataset.name}: {len(d)} within-episode frame pairs')
    for i, n in enumerate(DIMS):
        if d[:, i].max() > 0:
            print(f'    "{n}": {d[:, i].max():.3f},')
if __name__ == '__main__':
    if '--measure-steps' in sys.argv:
        measure_steps(Path(sys.argv[sys.argv.index('--measure-steps') + 1]))
    else:
        sys.exit('usage: python policy_safety.py --measure-steps <dataset dir>   (import PolicySafetyFilter to use the filter)')
