#!/usr/bin/env python3
"""VR teleoperation: XLeVR controller poses to arm commands, with rate limiting, workspace clamping, smoothing, deadman and signal-loss handling. Also drives head and base from the thumbsticks.

Usage:
    python vr_teleop.py --auto-ports --scale 0.6 --max-step 0.020 --panel-port 8780
    python vr_teleop.py --auto-ports --head-only
    python vr_teleop.py --dry-run

Adapt before use:
    - Needs XLeVR and its certificate (section 8.1).
"""
from __future__ import annotations
import argparse
import asyncio
import math
import os
import signal
import sys
import threading
import time
from dataclasses import dataclass, field, replace
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_kinematics
import bus_guard
import head_modes
import teleop_config
import teleop_panel
import thermal_guard
import vr_extras
XLEVR_PATH = Path.home() / 'XLeRobot' / 'XLeVR'
if XLEVR_PATH.is_dir():
    sys.path.insert(0, str(XLEVR_PATH))
XLE_MODEL_PATH = Path.home() / 'XLeRobot' / 'software' / 'src'
if XLE_MODEL_PATH.is_dir():
    sys.path.insert(0, str(XLE_MODEL_PATH))
HEARTBEAT_PATH = Path('/tmp/vr_teleop.heartbeat')

@dataclass
class Limits:
    x: tuple[float, float] = (-0.25, 0.25)
    y: tuple[float, float] = (0.05, 0.35)
    z: tuple[float, float] = (0.0, 0.35)
    max_reach_m: float = 0.235
    max_step_m: float = 0.01
    max_wrist_step_deg: float = 5.0
    max_wrist_roll_deg: float = 90.0
    max_wrist_flex_deg: float = 90.0
    smoothing: float = 0.3

def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v

@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.2
    z: float = 0.15
    roll_deg: float = 0.0
    flex_deg: float = 0.0
    gripper_closed: bool = False

    def as_tuple(self) -> tuple[float, float, float, float, float]:
        return (self.x, self.y, self.z, self.roll_deg, self.flex_deg)
DEFAULT_POSE = Pose(x=0.0, y=0.15, z=0.1)
HOME_POS_TOL_M = 0.01
HOME_ANGLE_TOL_DEG = 3.0

def pose_near(a: Pose, b: Pose, pos_tol: float=HOME_POS_TOL_M, angle_tol: float=HOME_ANGLE_TOL_DEG) -> bool:
    dist = math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)
    return dist <= pos_tol and abs(angle_delta_deg(a.roll_deg, b.roll_deg)) <= angle_tol and (abs(a.flex_deg - b.flex_deg) <= angle_tol)

class PoseFilter:

    def __init__(self, limits: Limits, start: Pose | None=None) -> None:
        self.limits = limits
        self.current = start or Pose()
        self.debug: dict = {}
        self.debug_at: float = 0.0

    def update(self, target: Pose) -> Pose:
        lim = self.limits
        tx = clamp(target.x, *lim.x)
        ty = clamp(target.y, *lim.y)
        tz = clamp(target.z, *lim.z)
        box_clipped = {'x': tx != target.x, 'y': ty != target.y, 'z': tz != target.z}
        box_out = (tx, ty, tz)
        r = math.hypot(ty, tz)
        reach_clipped = r > lim.max_reach_m
        if reach_clipped:
            k = lim.max_reach_m / r
            ty, tz = (ty * k, tz * k)
        cur_r = math.hypot(self.current.y, self.current.z)
        up_left = 0.0
        if abs(self.current.y) < lim.max_reach_m:
            z_arc = math.sqrt(lim.max_reach_m ** 2 - self.current.y ** 2)
            up_left = max(0.0, min(lim.z[1], z_arc) - self.current.z)
        self.debug = {'raw': {'x': target.x, 'y': target.y, 'z': target.z, 'roll': target.roll_deg, 'flex': target.flex_deg}, 'boxed': {'x': box_out[0], 'y': box_out[1], 'z': box_out[2]}, 'reached': {'x': tx, 'y': ty, 'z': tz}, 'box_clipped': box_clipped, 'reach_clipped': reach_clipped, 'radius': r, 'radius_current': cur_r, 'max_reach_m': lim.max_reach_m, 'headroom_up_m': up_left, 'headroom_down_m': max(0.0, self.current.z - lim.z[0]), 'box': {'x': list(lim.x), 'y': list(lim.y), 'z': list(lim.z)}, 'gripper_closed': bool(target.gripper_closed)}
        a = lim.smoothing
        sx = self.current.x + a * (tx - self.current.x)
        sy = self.current.y + a * (ty - self.current.y)
        sz = self.current.z + a * (tz - self.current.z)
        dx, dy, dz = (sx - self.current.x, sy - self.current.y, sz - self.current.z)
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        step_clipped = dist > lim.max_step_m
        if step_clipped:
            k = lim.max_step_m / dist
            sx, sy, sz = (self.current.x + dx * k, self.current.y + dy * k, self.current.z + dz * k)
        self.debug['step_clipped'] = step_clipped
        self.debug['step_m'] = dist

        def step_angle(cur: float, tgt: float, limit: float, wrap: bool) -> float:
            tgt = clamp(tgt, -limit, limit)
            raw_delta = angle_delta_deg(tgt, cur) if wrap else tgt - cur
            d = clamp(raw_delta, -lim.max_wrist_step_deg, lim.max_wrist_step_deg)
            return cur + d
        self.current = Pose(x=sx, y=sy, z=sz, roll_deg=step_angle(self.current.roll_deg, target.roll_deg, lim.max_wrist_roll_deg, wrap=True), flex_deg=step_angle(self.current.flex_deg, target.flex_deg, lim.max_wrist_flex_deg, wrap=False), gripper_closed=target.gripper_closed)
        self.debug_at = time.time()
        self.debug['final'] = {'x': self.current.x, 'y': self.current.y, 'z': self.current.z, 'roll': self.current.roll_deg, 'flex': self.current.flex_deg}
        return self.current

class ArmBackend:

    def send(self, pose: Pose) -> None:
        raise NotImplementedError

    def stop(self) -> None:
        pass

class DryRunArm(ArmBackend):

    def __init__(self, name: str) -> None:
        self.name = name
        self._last = 0.0

    def send(self, pose: Pose) -> None:
        now = time.time()
        if now - self._last < 0.1:
            return
        self._last = now
        grip = 'closed' if pose.gripper_closed else 'open  '
        print(f'  {self.name:>5}  x={pose.x:+.3f} y={pose.y:+.3f} z={pose.z:+.3f}  roll={pose.roll_deg:+6.1f} flex={pose.flex_deg:+6.1f}  {grip}')

class RealArm(ArmBackend):
    PAN_SCALE_DEG_PER_M = 200.0
    GRIPPER_OPEN_POS = 95.0
    GRIPPER_CLOSED_POS = 5.0

    def __init__(self, name: str, port: str, arm_id: str) -> None:
        self.pan_sign = _pan_sign_for(name)
        from lerobot.robots.so_follower import SOFollower, SOFollowerRobotConfig
        from model.SO101Robot import SO101Kinematics
        self.name, self.port, self.arm_id = (name, port, arm_id)
        self.kin = SO101Kinematics()
        config = SOFollowerRobotConfig(port=port, id=arm_id, use_degrees=True, max_relative_target=8.0)
        self.robot = SOFollower(config)
        last_error = None
        for attempt in range(1, 4):
            try:
                self.robot.connect(calibrate=True)
                if attempt > 1:
                    print(f'  [{name}] connected on attempt {attempt}')
                break
            except Exception as e:
                last_error = e
                print(f'  [{name}] connect attempt {attempt} failed: {e}')
                try:
                    self.robot.disconnect()
                except Exception:
                    pass
                time.sleep(0.5 * attempt)
        else:
            raise RuntimeError(f'connect failed after 3 attempts: {last_error}')
        obs = self.robot.get_observation()
        goal_pos = {key.removesuffix('.pos'): val for key, val in obs.items()}
        self.robot.bus.sync_write('Goal_Position', goal_pos)

    def current_pose(self) -> Pose:
        obs = self.robot.get_observation()
        shoulder_lift_deg = obs['shoulder_lift.pos']
        elbow_flex_deg = obs['elbow_flex.pos']
        pose_y, pose_z = arm_kinematics.forward(shoulder_lift_deg, elbow_flex_deg)
        return Pose(x=obs['shoulder_pan.pos'] * self.pan_sign / self.PAN_SCALE_DEG_PER_M, y=pose_y, z=pose_z, roll_deg=obs['wrist_roll.pos'], flex_deg=obs['wrist_flex.pos'] + shoulder_lift_deg + elbow_flex_deg, gripper_closed=obs['gripper.pos'] < (self.GRIPPER_OPEN_POS + self.GRIPPER_CLOSED_POS) / 2)
    _last_debug_print: float = 0.0

    def send(self, pose: Pose) -> None:
        shoulder_lift_deg, elbow_flex_deg = self.kin.inverse_kinematics(pose.y, pose.z)
        wrist_flex_deg = -(shoulder_lift_deg + elbow_flex_deg) + pose.flex_deg
        shoulder_pan_deg = clamp(pose.x * self.PAN_SCALE_DEG_PER_M * self.pan_sign, -100.0, 100.0)
        gripper_pos = self.GRIPPER_CLOSED_POS if pose.gripper_closed else self.GRIPPER_OPEN_POS
        now = time.time()
        if now - self._last_debug_print > 0.3:
            self._last_debug_print = now
            print(f'  [{self.name}] pose x={pose.x:+.3f} y={pose.y:+.3f} z={pose.z:+.3f} roll={pose.roll_deg:+.1f} flex={pose.flex_deg:+.1f} gripper_closed={pose.gripper_closed}  ->  pan={shoulder_pan_deg:+.1f} lift={shoulder_lift_deg:+.1f} elbow={elbow_flex_deg:+.1f} wristflex={wrist_flex_deg:+.1f} gripper_pos={gripper_pos:.0f}')
        self.robot.send_action({'shoulder_pan.pos': shoulder_pan_deg, 'shoulder_lift.pos': shoulder_lift_deg, 'elbow_flex.pos': elbow_flex_deg, 'wrist_flex.pos': wrist_flex_deg, 'wrist_roll.pos': pose.roll_deg, 'gripper.pos': gripper_pos})

    def stop(self) -> None:
        self.robot.disconnect()

@dataclass
class Anchor:
    vr_x: float
    vr_y: float
    vr_z: float
    arm_x: float
    arm_y: float
    arm_z: float
    vr_roll: float
    vr_flex: float
    arm_roll: float
    arm_flex: float

def angle_delta_deg(target: float, reference: float) -> float:
    return (target - reference + 180.0) % 360.0 - 180.0

def vr_position_of(goal) -> tuple[float, float, float] | None:
    pos = getattr(goal, 'target_position', None)
    if pos is None or len(pos) < 3:
        return None
    return (float(pos[0]), float(pos[1]), float(pos[2]))

def vr_wrist_of(goal) -> tuple[float, float] | None:
    if vr_position_of(goal) is None:
        return None
    return (float(getattr(goal, 'wrist_roll_deg', 0.0) or 0.0), float(getattr(goal, 'wrist_flex_deg', 0.0) or 0.0))

def goal_to_pose(goal, scale: float, fallback: Pose) -> Pose:
    if goal is None:
        return fallback
    if vr_position_of(goal) is not None:
        roll_deg = float(getattr(goal, 'wrist_roll_deg', 0.0) or 0.0)
        flex_deg = float(getattr(goal, 'wrist_flex_deg', 0.0) or 0.0)
    else:
        roll_deg, flex_deg = (fallback.roll_deg, fallback.flex_deg)
    x, y, z = (fallback.x, fallback.y, fallback.z)
    gripper_closed_raw = getattr(goal, 'gripper_closed', None)
    gripper_closed = fallback.gripper_closed if gripper_closed_raw is None else bool(gripper_closed_raw)
    return Pose(x=x, y=y, z=z, roll_deg=roll_deg, flex_deg=flex_deg, gripper_closed=gripper_closed)

def _pan_sign_for(side: str) -> float:
    try:
        import yaml as _yaml
        cfg = _yaml.safe_load(teleop_config.CONFIG_PATH.read_text()) or {}
        v = float((cfg.get('vr_mapping') or {}).get(f'pan_sign_{side}', 1.0))
        if v not in (1.0, -1.0):
            raise ValueError(f'pan_sign_{side}={v}')
        print(f'  [{side}] pan sign {v:+.0f} (teleop_safety.yaml, measured)')
        return v
    except Exception as e:
        print(f'  [{side}] pan sign unreadable ({e}) — defaulting to +1')
        return 1.0

def hmd_yaw_pitch_of(goal) -> tuple[float, float] | None:
    if goal is None:
        return None
    meta = getattr(goal, 'metadata', None) or {}
    rot = meta.get('rotation')
    if isinstance(rot, dict) and rot.get('y') is not None and (rot.get('x') is not None):
        try:
            return (float(rot['y']), float(rot['x']))
        except (TypeError, ValueError):
            pass
    yaw = getattr(goal, 'wrist_roll_deg', None)
    pitch = getattr(goal, 'wrist_flex_deg', None)
    if yaw is None or pitch is None:
        return None
    try:
        return (float(yaw), float(pitch))
    except (TypeError, ValueError):
        return None

@dataclass
class Session:
    monitor: object
    arms: dict[str, ArmBackend]
    filters: dict[str, PoseFilter]
    scale: float
    rate_hz: float
    home: Pose = field(default_factory=lambda: DEFAULT_POSE)
    held_arms: dict = field(default_factory=dict)
    head_ctl: object = None
    running: bool = True
    finished: bool = False
    stats: dict[str, int] = field(default_factory=lambda: {'ticks': 0, 'stale': 0})
    VR_GOAL_SIDE = {'left': 'left', 'right': 'right'}
    RELATCH_GAP_S = 0.5
    anchors: dict[str, Anchor] = field(default_factory=dict)
    last_goal_t: dict[str, float] = field(default_factory=dict)
    last_vr: dict[str, tuple] = field(default_factory=dict)
    MAX_HAND_SPEED_MS = 2.5
    last_stick_t: dict[str, float] = field(default_factory=dict)
    STICK_TIMEOUT_S = 0.3
    guard: object = None
    base: object = None
    head: object = None
    prev_rehome_btn: dict[str, bool] = field(default_factory=dict)
    prev_headmode_btn: bool = False
    prev_headhome_btn: bool = False
    homing: dict[str, bool] = field(default_factory=dict)

    def _send_with_reconnect(self, side: str, arm: ArmBackend, pose: Pose) -> bool:
        try:
            arm.send(pose)
            return True
        except Exception as e:
            print(f'  [{side}] arm send failed: {e}')
            if hasattr(arm, 'robot'):
                try:
                    arm.robot.disconnect()
                except Exception:
                    for obj in (arm.robot, getattr(arm.robot, 'bus', None)):
                        if obj is not None and hasattr(obj, 'is_connected'):
                            try:
                                obj.is_connected = False
                            except Exception:
                                pass
                try:
                    arm.robot.connect(calibrate=False)
                    print(f'  [{side}] reconnected')
                except Exception as e2:
                    print(f'  [{side}] reconnect failed: {e2}')
            return False

    def run(self) -> None:
        period = 1.0 / self.rate_hz
        last_data = time.time()
        print(f'\nRunning at {self.rate_hz:.0f} Hz. Ctrl-C to stop.')
        print('Homing arms to the default pose before VR control engages...\n')
        while self.running:
            tick_start = time.time()
            got_data = False
            try:
                HEARTBEAT_PATH.touch()
            except OSError:
                pass
            for side, arm in self.arms.items():
                if self.homing.get(side, True):
                    filt = self.filters[side]
                    homed_pose = filt.update(self.home)
                    if self._send_with_reconnect(side, arm, homed_pose):
                        if pose_near(homed_pose, self.home):
                            self.homing[side] = False
                            print(f'  [{side}] reached default pose — VR control engaged')
                    continue
                goal_side = self.VR_GOAL_SIDE[side]
                getter = f'get_{goal_side}_goal_nowait'
                goal = getattr(self.monitor, getter)() if hasattr(self.monitor, getter) else None
                if goal is not None:
                    stick = vr_extras.thumbstick_of(goal)
                    if stick is not None:
                        self.last_stick_t[side] = tick_start
                        if side == 'left' and self.base is not None:
                            self.base.update(stick)
                        elif side == 'right' and self.head is not None:
                            if self.head_ctl is not None:
                                self.head_ctl.apply(stick)
                            else:
                                self.head.update(stick)
                if goal is not None:
                    got_data = True
                    filt = self.filters[side]
                    target = goal_to_pose(goal, self.scale, filt.current)
                    meta = getattr(goal, 'metadata', None) or {}
                    if meta.get('reset_target_to_current') or tick_start - self.last_goal_t.get(side, 0.0) > self.RELATCH_GAP_S:
                        self.anchors.pop(side, None)
                    self.last_goal_t[side] = tick_start
                    vr = vr_position_of(goal)
                    wrist = vr_wrist_of(goal)
                    if vr is not None and wrist is not None:
                        prev = self.last_vr.get(side)
                        now_t = time.monotonic()
                        if prev is not None:
                            dt = max(0.001, now_t - prev[3])
                            moved = math.dist(vr, prev[:3])
                            if moved > self.MAX_HAND_SPEED_MS * dt + 0.03:
                                print(f'  [{side}] VR position jumped {moved * 100:.0f} cm in {dt * 1000:.0f} ms - faster than a hand can move; re-anchoring (jump not applied)', flush=True)
                                self.anchors.pop(side, None)
                        self.last_vr[side] = (vr[0], vr[1], vr[2], now_t)
                        anchor = self.anchors.get(side)
                        if anchor is None:
                            cur = filt.current
                            anchor = Anchor(vr[0], vr[1], vr[2], cur.x, cur.y, cur.z, wrist[0], wrist[1], cur.roll_deg, cur.flex_deg)
                            self.anchors[side] = anchor
                        target = Pose(x=anchor.arm_x + (vr[0] - anchor.vr_x) * self.scale, y=anchor.arm_y + (vr[1] - anchor.vr_y) * self.scale, z=anchor.arm_z + (vr[2] - anchor.vr_z) * self.scale, roll_deg=anchor.arm_roll + angle_delta_deg(wrist[0], anchor.vr_roll) * self.scale, flex_deg=anchor.arm_flex + angle_delta_deg(wrist[1], anchor.vr_flex) * self.scale, gripper_closed=target.gripper_closed)
                    self._send_with_reconnect(side, arm, filt.update(target))
            for side in ('left', 'right'):
                goal_side = self.VR_GOAL_SIDE[side]
                getter = f'get_{goal_side}_goal_nowait'
                bgoal = getattr(self.monitor, getter)() if hasattr(self.monitor, getter) else None
                if bgoal is None:
                    continue
                btns = (getattr(bgoal, 'metadata', None) or {}).get('buttons') or {}
                a_pressed = bool(btns.get('a'))
                if a_pressed and (not self.prev_rehome_btn.get(side, False)) and (side in self.arms) and (not self.homing.get(side, False)):
                    self.homing[side] = True
                    self.anchors.pop(side, None)
                    print(f'  [{side}] A button — re-homing to the default pose (rate-limited, VR control resumes on arrival)', flush=True)
                self.prev_rehome_btn[side] = a_pressed
                if side == 'left' and self.head_ctl is not None:
                    b_pressed = bool(btns.get('b'))
                    if b_pressed and (not self.prev_headhome_btn):
                        self.head_ctl.request_rehome()
                    self.prev_headhome_btn = b_pressed
                if side == 'right' and self.head_ctl is not None:
                    b_pressed = bool(btns.get('b'))
                    if b_pressed and (not self.prev_headmode_btn):
                        cur = self.head_ctl.mode
                        new = head_modes.WORKSPACE_LOCK if cur == head_modes.VR_FOLLOW else head_modes.VR_FOLLOW
                        self.head_ctl.set_mode(new)
                        print(f'  [head] B button — {cur} -> {new}', flush=True)
                    self.prev_headmode_btn = b_pressed
            if self.head_ctl is not None:
                hmd = None
                getter = getattr(self.monitor, 'get_latest_goal_nowait', None)
                if getter is not None:
                    try:
                        hmd = hmd_yaw_pitch_of(getter('headset'))
                    except Exception:
                        hmd = None
                if hmd is not None:
                    self.head_ctl.feed_hmd(hmd[0], hmd[1])
                    self.stats['hmd'] = self.stats.get('hmd', 0) + 1
                if self.head_ctl.mode != head_modes.MANUAL or self.head_ctl.rehoming or self.head_ctl.rehome_pending_until:
                    self.head_ctl.apply()
            if self.base is not None:
                if tick_start - self.last_stick_t.get('left', 0.0) > self.STICK_TIMEOUT_S:
                    self.base.stop()
            if self.guard is not None:
                for side, joint, temperature in self.guard.poll():
                    print(f'\n  {side} {joint} reached {temperature}C — stopping before the servo drops torque on its own and the arm falls.', file=sys.stderr)
                    self.shutdown()
                    return
            self.stats['ticks'] += 1
            still_homing = any((self.homing.get(side, True) for side in self.arms))
            if got_data or still_homing:
                last_data = tick_start
            else:
                self.stats['stale'] += 1
            stale_for = tick_start - last_data
            if not still_homing and stale_for > 2.0 and (self.stats['ticks'] % int(self.rate_hz) == 0):
                print(f'  {stale_for:.0f}s without controller data — holding position')
            time.sleep(max(0.0, period - (time.time() - tick_start)))

    def telemetry(self) -> dict:
        arms = {}
        now = time.time()
        for side, filt in self.filters.items():
            d = dict(filt.debug)
            lim = filt.limits
            d['limits'] = {'x': list(lim.x), 'y': list(lim.y), 'z': list(lim.z), 'max_reach_m': lim.max_reach_m, 'max_step_m': lim.max_step_m, 'smoothing': lim.smoothing}
            d['debug_age_s'] = None if not filt.debug else round(now - filt.debug_at, 2)
            d['homing'] = bool(self.homing.get(side, True))
            d['has_anchor'] = side in self.anchors
            d['last_goal_age_s'] = time.time() - self.last_goal_t[side] if side in self.last_goal_t else None
            arms[side] = d
        return {'running': self.running, 'ticks': self.stats.get('ticks', 0), 'hmd_frames': self.stats.get('hmd', 0), 'scale': self.scale, 'rate_hz': self.rate_hz, 'home': {'x': self.home.x, 'y': self.home.y, 'z': self.home.z}, 'arms': arms, 'head': self.head_ctl.snapshot() if self.head_ctl is not None else None}

    def shutdown(self) -> None:
        self.running = False
        if self.finished:
            return
        self.finished = True
        try:
            vr_extras.shutdown(self.base, self.head)
        except Exception as e:
            print(f'  base/head shutdown had a problem: {e}', file=sys.stderr)
            print('  If the wheels are still turning: python base_watchdog.py --once', file=sys.stderr)
        for side, arm in list(self.arms.items()) + list(self.held_arms.items()):
            try:
                arm.stop()
            except Exception as e:
                print(f'  [{side}] disconnect failed: {e}', file=sys.stderr)
        t, s = (self.stats['ticks'], self.stats['stale'])
        print(f'\nStopped after {t} ticks ({s} without fresh VR data).')
        if self.guard is not None and self.guard.peak:
            print('Peak servo temperatures this session:')
            print(self.guard.summary())

def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--dry-run', action='store_true', help='print commands instead of moving arms')
    p.add_argument('--left-port', help='serial port for the left arm, e.g. /dev/ttyACM0')
    p.add_argument('--right-port', help='serial port for the right arm')
    p.add_argument('--scale', type=float, default=None, help='VR-to-robot motion scale. Defaults to motion.scale from the config (panel-adjustable at runtime); pass this to override for one session.')
    p.add_argument('--rate', type=float, default=30.0, help='control loop Hz (default: 30)')
    p.add_argument('--max-step', type=float, default=None, help='metres of travel allowed per tick (default: motion.max_step_m from configs/teleop_safety.yaml, currently 0.010)')
    p.add_argument('--base-speed', type=float, default=vr_extras.BASE_MAX_SPEED_MS, help=f'max base speed in m/s at full left-stick deflection (default: {vr_extras.BASE_MAX_SPEED_MS}, a conservative limit for early base testing)')
    p.add_argument('--base-port', help="serial port carrying the base wheels, when the arm that shares that bus is not being used. The wheels are IDs 7/8/9 on the RIGHT arm's bus, so this lets the left thumbstick drive the base while the right arm stays unpowered — useful when one of its joints is faulty.")
    p.add_argument('--no-extras', action='store_true', help='disable thumbstick control of the base and head; arms only')
    p.add_argument('--auto-ports', action='store_true', help='scan the USB serial adapters and assign --left-port/--right-port by servo count (8 = left bus, 9 = right). The same identification the explicit-port path double-checks; this just removes the typing.')
    p.add_argument('--head-only', action='store_true', help='Stage 3 head test: connect the left arm ONLY to reach the head servos (IDs 7/8 live on its bus), then leave both arms out of the control loop. Nothing homes and no VR pose is ever sent to an arm.')
    p.add_argument('--panel-port', type=int, default=teleop_panel.DEFAULT_PORT, help=f'workspace/head panel port (default: {teleop_panel.DEFAULT_PORT}, 0 = off)')
    p.add_argument('--no-thermal', action='store_true', help='disable the servo temperature watchdog (not recommended)')
    args = p.parse_args()
    if args.auto_ports and (not args.dry_run):
        import check_arms
        found = {}
        for dev in bus_guard.serial_devices():
            for attempt in range(3):
                try:
                    bus = check_arms.identify(len(check_arms.scan_one_arm(dev)))
                    break
                except Exception as e:
                    if attempt == 2:
                        print(f'  --auto-ports: {dev} unreadable after 3 tries: {e}', file=sys.stderr)
                        return 1
                    time.sleep(1.5)
            if bus is not None:
                found[bus['name'].split()[0].lower()] = dev
        if 'left' not in found:
            print(f'  --auto-ports: no LEFT bus (8 servos) found among {bus_guard.serial_devices()}. Is the robot powered?', file=sys.stderr)
            return 1
        args.left_port = found['left']
        args.right_port = None if args.head_only else found.get('right')
        if not args.head_only and args.right_port is None:
            print('  --auto-ports: LEFT bus found but no RIGHT bus (9 servos). Refusing a both-arms start with half the robot.', file=sys.stderr)
            return 1
        for side_name, dev in sorted(found.items()):
            print(f'  --auto-ports: {dev} -> {side_name.upper()} bus')
    if not args.dry_run and (not (args.left_port or args.right_port)):
        p.error('give --left-port and/or --right-port, use --auto-ports, or use --dry-run')
    bus_side: dict[str, str] = {}
    if not args.dry_run:
        bus_guard.require_free('vr_teleop.py')
        import check_arms
        for port in (args.left_port, args.right_port):
            if not port:
                continue
            bus = None
            for attempt in range(3):
                try:
                    bus = check_arms.identify(len(check_arms.scan_one_arm(port)))
                    break
                except Exception as e:
                    if attempt == 2:
                        print(f'  {port}: bus probe failed three times: {e}', file=sys.stderr)
                        print('  Something else is talking on this bus. Refusing to start.', file=sys.stderr)
                        return 1
                    print(f'  {port}: bus probe attempt {attempt + 1} failed ({e}) — retrying', file=sys.stderr)
                    time.sleep(1.5)
            if bus is None:
                print(f'  {port}: unrecognised bus — no known servo count answered. Run check_arms.py. Refusing to start.', file=sys.stderr)
                return 1
            bus_side[port] = bus['name'].split()[0].lower()
        for side, port in (('left', args.left_port), ('right', args.right_port)):
            if port and bus_side[port] != side:
                other = 'arm + head' if bus_side[port] == 'left' else 'arm + wheels'
                print(f'  --{side}-port={port} is the {bus_side[port].upper()} bus ({other}).', file=sys.stderr)
                print('  Swap the two --*-port arguments and run again. Refusing to start: the calibration would go onto the wrong arm.', file=sys.stderr)
                return 1
        for port, s in sorted(bus_side.items()):
            print(f'  {port} -> {s.upper()} arm, calibration {s}_arm')
    try:
        from vr_monitor import VRMonitor
    except ImportError:
        print(f'Cannot import vr_monitor. Expected XLeVR at {XLEVR_PATH}', file=sys.stderr)
        print('  cd ~ && git clone https://github.com/Vector-Wangel/XLeRobot.git', file=sys.stderr)
        print('  cd ~/XLeRobot/XLeVR && pip install -r requirements.txt', file=sys.stderr)
        return 1
    print('Starting VR monitor...')
    monitor = VRMonitor()
    monitor.initialize()
    vr_thread = threading.Thread(target=lambda: asyncio.run(monitor.start_monitoring()), daemon=True)
    vr_thread.start()
    time.sleep(0.5)
    if not vr_thread.is_alive():
        print('VR monitoring thread failed to start.', file=sys.stderr)
        return 1
    tcfg = teleop_config.load()
    for w in tcfg.warnings:
        print(f'  [config] {w}', file=sys.stderr)
    print(f"  [config] {tcfg.path}{('' if tcfg.loaded_from_file else '  (NOT LOADED — using built-in defaults)')}")

    def limits_for(side: str) -> Limits:
        a = tcfg.arm(side)
        m = tcfg.motion
        return Limits(x=a.x, y=a.y, z=a.z, max_reach_m=a.max_reach_m, max_step_m=args.max_step if args.max_step is not None else m.max_step_m, max_wrist_step_deg=m.max_wrist_step_deg, max_wrist_roll_deg=m.max_wrist_roll_deg, max_wrist_flex_deg=m.max_wrist_flex_deg, smoothing=m.smoothing)
    home_pose = Pose(x=tcfg.home_pose[0], y=tcfg.home_pose[1], z=tcfg.home_pose[2])
    for side in ('left', 'right'):
        a = tcfg.arm(side)
        print(f'  [config] {side}: z {a.z}  reach {a.max_reach_m}  from home {a.headroom_up(home_pose.y, home_pose.z) * 100:.1f} cm up / {a.headroom_down(home_pose.z) * 100:.1f} cm down')
    arms: dict[str, ArmBackend] = {}
    held_arms: dict[str, ArmBackend] = {}
    filters: dict[str, PoseFilter] = {}
    base = head = None
    session = None
    try:
        for side, port in (('left', args.left_port), ('right', args.right_port)):
            if args.dry_run:
                arms[side] = DryRunArm(side)
            elif port:
                try:
                    arms[side] = RealArm(side, port, f'{bus_side.get(port, side)}_arm')
                except Exception as e:
                    print(f'  [{side}] arm init failed on {port}: {e}', file=sys.stderr)
                    continue
            else:
                continue
            start_pose = arms[side].current_pose() if hasattr(arms[side], 'current_pose') else None
            limits = limits_for(side)
            side_limits = limits
            if start_pose is not None:
                m = 0.02
                side_limits = replace(limits, x=(min(limits.x[0], start_pose.x - m), max(limits.x[1], start_pose.x + m)), y=(min(limits.y[0], start_pose.y - m), max(limits.y[1], start_pose.y + m)), z=(min(limits.z[0], start_pose.z - m), max(limits.z[1], start_pose.z + m)))
            filters[side] = PoseFilter(side_limits, start=start_pose)
        if not arms and (not args.head_only):
            print('No arms configured.', file=sys.stderr)
            return 1
        if not args.no_extras:
            right_arm, left_arm = (arms.get('right'), arms.get('left'))
            if right_arm is not None and hasattr(right_arm, 'robot'):
                try:
                    base = vr_extras.BaseDriver(right_arm_follower=right_arm.robot, max_speed=args.base_speed)
                    print(f'  base control ready (left stick, max {args.base_speed} m/s)')
                except Exception as e:
                    print(f'  base control unavailable: {e}', file=sys.stderr)
            elif args.base_port:
                try:
                    base = vr_extras.BaseDriver(device_path=args.base_port, max_speed=args.base_speed)
                    print(f'  base control ready on {args.base_port} (left stick, max {args.base_speed} m/s, arm on that bus not powered)')
                except Exception as e:
                    print(f'  base control unavailable on {args.base_port}: {e}', file=sys.stderr)
            if left_arm is not None and hasattr(left_arm, 'robot'):
                try:
                    head = vr_extras.HeadDriver(left_arm.robot)
                    print('  head control ready (right stick)')
                except Exception as e:
                    print(f'  head control unavailable: {e}', file=sys.stderr)
        head_ctl = head_modes.HeadController(head, tcfg.head.vr_follow, mode=tcfg.head.default_mode)
        if head is not None:
            print(f"  head mode = {head_ctl.mode}{('  (VR_FOLLOW available: turn your head to aim the camera)' if head_ctl.mode == 'MANUAL' else '')}")
        if args.head_only:
            held_arms = dict(arms)
            arms = {}
            filters = {}
            print(f"  --head-only: {', '.join(sorted(held_arms))} arm(s) connected for bus access but NOT driven. No homing, no VR pose. Head only.")
        guard = None
        if not args.no_thermal:
            guard = thermal_guard.ThermalGuard({**arms, **held_arms})
            if guard.targets:
                print(f'  thermal guard on {len(guard.targets)} servos (warn {thermal_guard.WARN_C}C, stop {thermal_guard.STOP_C}C)')
            else:
                guard = None
        session = Session(monitor=monitor, arms=arms, filters=filters, scale=args.scale if args.scale is not None else tcfg.motion.scale, rate_hz=args.rate, base=base, head=head, guard=guard, home=home_pose, head_ctl=head_ctl, held_arms=held_arms)
        if args.panel_port:
            teleop_panel.serve(teleop_panel.PanelState(session=session, cfg=tcfg), port=args.panel_port)

        def request_stop(signum, _frame):
            print(f'\n  caught {signal.Signals(signum).name} — stopping', file=sys.stderr)
            session.running = False
        signal.signal(signal.SIGINT, request_stop)
        signal.signal(signal.SIGTERM, request_stop)
        session.run()
        return 0
    finally:
        if session is not None:
            session.shutdown()
        else:
            try:
                vr_extras.shutdown(base, head)
            except Exception:
                pass
            for side, arm in arms.items():
                try:
                    arm.stop()
                except Exception as e:
                    print(f'  [{side}] release failed: {e}', file=sys.stderr)
        lingering = [t.name for t in threading.enumerate() if t is not threading.main_thread() and (not t.daemon) and t.is_alive()]
        if lingering:
            print(f"  forcing exit past non-daemon threads: {', '.join(lingering)}", file=sys.stderr)
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(0 if sys.exc_info()[0] is None else 1)
if __name__ == '__main__':
    sys.exit(main())
