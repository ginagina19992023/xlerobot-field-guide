#!/usr/bin/env python3
"""Load and safely write back the workspace envelope in configs/teleop_safety.yaml, with hard bounds a config file cannot exceed.

Usage:
    python teleop_config.py   # print the effective envelope and any warnings

Adapt before use:
    - Reads ../configs/teleop_safety.yaml. The numbers in it are for our table and arms.
"""
from __future__ import annotations
import copy
import math
import os
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any
try:
    import yaml
except ImportError:
    yaml = None
CONFIG_PATH = Path(__file__).resolve().parents[1] / 'configs' / 'teleop_safety.yaml'
ARM_FULL_EXTENSION_M = 0.1159 + 0.135
LIMIT_BOUNDS = {'x': (-0.35, 0.35), 'y': (0.02, 0.4), 'z': (-0.2, 0.4), 'max_reach_m': (0.05, ARM_FULL_EXTENSION_M - 0.005), 'gripper_len_m': (0.05, 0.35), 'min_wrist_clearance_m': (0.0, 0.15), 'max_step_m': (0.001, 0.03), 'scale': (0.05, 2.0), 'smoothing': (0.02, 1.0), 'max_wrist_step_deg': (0.5, 20.0), 'max_wrist_roll_deg': (5.0, 180.0), 'max_wrist_flex_deg': (5.0, 180.0), 'gain_pan': (0.0, 11.378), 'gain_tilt': (0.0, 11.378), 'deadzone_deg': (0.0, 20.0), 'head_smoothing': (0.02, 1.0), 'max_counts_per_tick': (1, 200)}
FILE_HEADER = "# Teleop safety envelope, read by teleop_config.py.\n# Coordinates are metres in each arm's shoulder frame: z = 0 at shoulder height, z < 0 below it.\n# Measure your own table and replace these numbers (see the guide, Stage 3).\n"
DEFAULTS: dict[str, Any] = {'arms': {'left': {'x': [-0.25, 0.25], 'y': [0.05, 0.35], 'z': [0.0, 0.35], 'max_reach_m': 0.235}, 'right': {'x': [-0.25, 0.25], 'y': [0.05, 0.35], 'z': [0.0, 0.35], 'max_reach_m': 0.235}}, 'home_pose': {'x': 0.0, 'y': 0.15, 'z': 0.1}, 'motion': {'max_step_m': 0.01, 'scale': 0.5, 'smoothing': 0.3, 'max_wrist_step_deg': 5.0, 'max_wrist_roll_deg': 90.0, 'max_wrist_flex_deg': 90.0}, 'head': {'default_mode': 'MANUAL', 'vr_follow': {'gain_pan': 8.0, 'gain_tilt': 8.0, 'deadzone_deg': 2.0, 'smoothing': 0.25, 'max_counts_per_tick': 40, 'invert_pan': True, 'invert_tilt': True}}}
RUNTIME_SAFE = {'arms.*.x', 'arms.*.y', 'arms.*.z', 'arms.*.max_reach_m', 'arms.*.gripper_len_m', 'arms.*.min_wrist_clearance_m', 'motion.smoothing', 'motion.scale', 'head.default_mode', 'head.vr_follow.gain_pan', 'head.vr_follow.gain_tilt', 'head.vr_follow.deadzone_deg', 'head.vr_follow.smoothing', 'head.vr_follow.invert_pan', 'head.vr_follow.invert_tilt'}

@dataclass
class ArmLimits:
    x: tuple[float, float]
    y: tuple[float, float]
    z: tuple[float, float]
    max_reach_m: float
    gripper_len_m: float | None = None
    min_wrist_clearance_m: float = 0.05

    def z_floor(self, pitch_deg: float | None=None) -> float:
        if self.gripper_len_m is None or pitch_deg is None:
            return self.z[0]
        table = self.z[0] - self.gripper_len_m
        drop = self.gripper_len_m * max(0.0, math.sin(math.radians(pitch_deg)))
        return max(table + drop, table + self.min_wrist_clearance_m)

    def headroom_up(self, y: float, z: float) -> float:
        if abs(y) >= self.max_reach_m:
            return 0.0
        z_at_arc = math.sqrt(self.max_reach_m ** 2 - y ** 2)
        return max(0.0, min(self.z[1], z_at_arc) - z)

    def headroom_down(self, z: float) -> float:
        return max(0.0, z - self.z[0])

@dataclass
class MotionLimits:
    max_step_m: float
    scale: float
    smoothing: float
    max_wrist_step_deg: float
    max_wrist_roll_deg: float
    max_wrist_flex_deg: float

@dataclass
class VrFollowConfig:
    gain_pan: float
    gain_tilt: float
    deadzone_deg: float
    smoothing: float
    max_counts_per_tick: int
    invert_pan: bool = True
    invert_tilt: bool = True

@dataclass
class HeadConfig:
    default_mode: str
    vr_follow: VrFollowConfig

@dataclass
class TeleopConfig:
    arms: dict[str, ArmLimits]
    home_pose: tuple[float, float, float]
    motion: MotionLimits
    head: HeadConfig
    path: Path
    raw: dict = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)
    loaded_from_file: bool = False

    def arm(self, side: str) -> ArmLimits:
        if side in self.arms:
            return self.arms[side]
        return next(iter(self.arms.values()))

def _clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value

def _num(value: Any, default: float, bound_key: str, where: str, warnings: list[str]) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        warnings.append(f'{where}: not a number ({value!r}) — using default {default}')
        return default
    lo, hi = LIMIT_BOUNDS[bound_key]
    clamped = _clamp(float(value), lo, hi)
    if clamped != float(value):
        warnings.append(f'{where}: {value} is outside the hard bound [{lo}, {hi}] — clamped to {clamped}')
    return clamped

def _pair(value: Any, default: list[float], bound_key: str, where: str, warnings: list[str]) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        warnings.append(f'{where}: expected [min, max], got {value!r} — using default {default}')
        value = default
    lo = _num(value[0], default[0], bound_key, f'{where}[min]', warnings)
    hi = _num(value[1], default[1], bound_key, f'{where}[max]', warnings)
    if not lo < hi:
        warnings.append(f'{where}: min {lo} is not below max {hi} — using default {default}')
        return (float(default[0]), float(default[1]))
    return (lo, hi)

def load(path: Path | str | None=None) -> TeleopConfig:
    path = Path(path) if path is not None else CONFIG_PATH
    warnings: list[str] = []
    data: dict = {}
    loaded = False
    if yaml is None:
        warnings.append('PyYAML is not installed — using built-in defaults')
    elif not path.is_file():
        warnings.append(f'{path} not found — using built-in defaults')
    else:
        try:
            parsed = yaml.safe_load(path.read_text())
            if isinstance(parsed, dict):
                data = parsed
                loaded = True
            else:
                warnings.append(f'{path}: top level is not a mapping — using built-in defaults')
        except Exception as exc:
            warnings.append(f'{path}: {exc} — using built-in defaults')
    arms_in = data.get('arms') if isinstance(data.get('arms'), dict) else {}
    arms: dict[str, ArmLimits] = {}
    for side in ('left', 'right'):
        d = DEFAULTS['arms'][side]
        raw_arm = arms_in.get(side) if isinstance(arms_in.get(side), dict) else {}
        arms[side] = ArmLimits(x=_pair(raw_arm.get('x', d['x']), d['x'], 'x', f'arms.{side}.x', warnings), y=_pair(raw_arm.get('y', d['y']), d['y'], 'y', f'arms.{side}.y', warnings), z=_pair(raw_arm.get('z', d['z']), d['z'], 'z', f'arms.{side}.z', warnings), max_reach_m=_num(raw_arm.get('max_reach_m', d['max_reach_m']), d['max_reach_m'], 'max_reach_m', f'arms.{side}.max_reach_m', warnings), gripper_len_m=None if raw_arm.get('gripper_len_m') in (None, '') else _num(raw_arm['gripper_len_m'], 0.159, 'gripper_len_m', f'arms.{side}.gripper_len_m', warnings), min_wrist_clearance_m=_num(raw_arm.get('min_wrist_clearance_m', 0.05), 0.05, 'min_wrist_clearance_m', f'arms.{side}.min_wrist_clearance_m', warnings))
    hp_in = data.get('home_pose') if isinstance(data.get('home_pose'), dict) else {}
    hd = DEFAULTS['home_pose']
    home = (_num(hp_in.get('x', hd['x']), hd['x'], 'x', 'home_pose.x', warnings), _num(hp_in.get('y', hd['y']), hd['y'], 'y', 'home_pose.y', warnings), _num(hp_in.get('z', hd['z']), hd['z'], 'z', 'home_pose.z', warnings))
    for side, lim in arms.items():
        r = math.hypot(home[1], home[2])
        if r > lim.max_reach_m:
            warnings.append(f'home_pose radius {r:.4f} exceeds arms.{side}.max_reach_m {lim.max_reach_m} — homing will be clamped')
        if not lim.z[0] <= home[2] <= lim.z[1] or not lim.y[0] <= home[1] <= lim.y[1]:
            warnings.append(f"home_pose is outside arms.{side}'s y/z box — homing will be clamped")
    m_in = data.get('motion') if isinstance(data.get('motion'), dict) else {}
    md = DEFAULTS['motion']
    motion = MotionLimits(max_step_m=_num(m_in.get('max_step_m', md['max_step_m']), md['max_step_m'], 'max_step_m', 'motion.max_step_m', warnings), scale=_num(m_in.get('scale', md['scale']), md['scale'], 'scale', 'motion.scale', warnings), smoothing=_num(m_in.get('smoothing', md['smoothing']), md['smoothing'], 'smoothing', 'motion.smoothing', warnings), max_wrist_step_deg=_num(m_in.get('max_wrist_step_deg', md['max_wrist_step_deg']), md['max_wrist_step_deg'], 'max_wrist_step_deg', 'motion.max_wrist_step_deg', warnings), max_wrist_roll_deg=_num(m_in.get('max_wrist_roll_deg', md['max_wrist_roll_deg']), md['max_wrist_roll_deg'], 'max_wrist_roll_deg', 'motion.max_wrist_roll_deg', warnings), max_wrist_flex_deg=_num(m_in.get('max_wrist_flex_deg', md['max_wrist_flex_deg']), md['max_wrist_flex_deg'], 'max_wrist_flex_deg', 'motion.max_wrist_flex_deg', warnings))
    h_in = data.get('head') if isinstance(data.get('head'), dict) else {}
    hdd = DEFAULTS['head']
    mode = h_in.get('default_mode', hdd['default_mode'])
    if mode not in ('MANUAL', 'VR_FOLLOW', 'WORKSPACE_LOCK'):
        warnings.append(f'head.default_mode: {mode!r} is not a supported mode — using MANUAL')
        mode = 'MANUAL'
    vf_in = h_in.get('vr_follow') if isinstance(h_in.get('vr_follow'), dict) else {}
    vfd = hdd['vr_follow']
    head = HeadConfig(default_mode=mode, vr_follow=VrFollowConfig(gain_pan=_num(vf_in.get('gain_pan', vfd['gain_pan']), vfd['gain_pan'], 'gain_pan', 'head.vr_follow.gain_pan', warnings), gain_tilt=_num(vf_in.get('gain_tilt', vfd['gain_tilt']), vfd['gain_tilt'], 'gain_tilt', 'head.vr_follow.gain_tilt', warnings), deadzone_deg=_num(vf_in.get('deadzone_deg', vfd['deadzone_deg']), vfd['deadzone_deg'], 'deadzone_deg', 'head.vr_follow.deadzone_deg', warnings), smoothing=_num(vf_in.get('smoothing', vfd['smoothing']), vfd['smoothing'], 'head_smoothing', 'head.vr_follow.smoothing', warnings), max_counts_per_tick=int(_num(vf_in.get('max_counts_per_tick', vfd['max_counts_per_tick']), vfd['max_counts_per_tick'], 'max_counts_per_tick', 'head.vr_follow.max_counts_per_tick', warnings)), invert_pan=bool(vf_in.get('invert_pan', vfd['invert_pan'])), invert_tilt=bool(vf_in.get('invert_tilt', vfd['invert_tilt']))))
    return TeleopConfig(arms=arms, home_pose=home, motion=motion, head=head, path=path, raw=data, warnings=warnings, loaded_from_file=loaded)

def is_runtime_safe(dotted_key: str) -> bool:
    if dotted_key in RUNTIME_SAFE:
        return True
    parts = dotted_key.split('.')
    if len(parts) == 3 and parts[0] == 'arms':
        return f'arms.*.{parts[2]}' in RUNTIME_SAFE
    return False

def apply_update(cfg_dict: dict, dotted_key: str, value: Any) -> dict:
    out = copy.deepcopy(cfg_dict)
    node = out
    parts = dotted_key.split('.')
    for part in parts[:-1]:
        if not isinstance(node.get(part), dict):
            node[part] = {}
        node = node[part]
    node[parts[-1]] = value
    return out

def save(cfg_dict: dict, path: Path | str | None=None) -> Path:
    if yaml is None:
        raise RuntimeError('PyYAML is not installed — cannot save the config')
    path = Path(path) if path is not None else CONFIG_PATH
    text = FILE_HEADER + '\n' + yaml.safe_dump(cfg_dict, sort_keys=False, allow_unicode=True)
    reparsed = yaml.safe_load(text)
    if not isinstance(reparsed, dict):
        raise ValueError('refusing to save: serialised config does not parse back to a mapping')
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(path.parent), prefix='.teleop_safety.', suffix='.yaml')
    try:
        with os.fdopen(fd, 'w') as fh:
            fh.write(text)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise
    return path

def _cli() -> int:
    cfg = load()
    print(f"config: {cfg.path}  ({('loaded' if cfg.loaded_from_file else 'DEFAULTS — file not used')})")
    for side, lim in cfg.arms.items():
        r_home = math.hypot(cfg.home_pose[1], cfg.home_pose[2])
        print(f'\n{side.upper()}')
        print(f'  x {lim.x}   y {lim.y}   z {lim.z}')
        print(f'  max_reach_m {lim.max_reach_m}  (arm can physically do {ARM_FULL_EXTENSION_M:.4f})')
        print(f'  from home (y={cfg.home_pose[1]}, z={cfg.home_pose[2]}, r={r_home:.4f}):')
        print(f'    upward headroom   {lim.headroom_up(cfg.home_pose[1], cfg.home_pose[2]) * 100:.1f} cm   <- limited by max_reach_m, not by z_max')
        print(f'    downward headroom {lim.headroom_down(cfg.home_pose[2]) * 100:.1f} cm   <- limited by z_min = {lim.z[0]}')
    m = cfg.motion
    print(f'\nmotion: max_step_m={m.max_step_m}  smoothing={m.smoothing}  wrist_step={m.max_wrist_step_deg}deg')
    v = cfg.head.vr_follow
    print(f'head:   default_mode={cfg.head.default_mode}  gain_pan={v.gain_pan} gain_tilt={v.gain_tilt} deadzone={v.deadzone_deg}deg max_counts_per_tick={v.max_counts_per_tick}')
    if cfg.warnings:
        print('\nWARNINGS:')
        for w in cfg.warnings:
            print(f'  ! {w}')
    return 0
if __name__ == '__main__':
    raise SystemExit(_cli())
