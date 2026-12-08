#!/usr/bin/env python3
"""Head control modes for teleop: MANUAL (thumbstick), VR_FOLLOW (headset yaw/pitch), WORKSPACE_LOCK (hold still).

Usage:
    import head_modes   # used by vr_teleop.py
"""
from __future__ import annotations
import math
import time
MANUAL = 'MANUAL'
VR_FOLLOW = 'VR_FOLLOW'
WORKSPACE_LOCK = 'WORKSPACE_LOCK'
PERSON_FOLLOW = 'PERSON_FOLLOW'
MODES = (MANUAL, VR_FOLLOW, WORKSPACE_LOCK)
COUNTS_PER_DEG = 4096.0 / 360.0
CONFIRM_WINDOW_S = 3.0

def wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0

class HeadController:

    def __init__(self, driver, cfg, mode: str=MANUAL, verbose: bool=True):
        self.driver = driver
        self.cfg = cfg
        self.verbose = verbose
        self.mode = mode if mode in MODES else MANUAL
        self.neutral_yaw: float | None = None
        self.neutral_pitch: float | None = None
        self.neutral_pan: float | None = None
        self.neutral_tilt: float | None = None
        self.hmd_yaw: float | None = None
        self.hmd_pitch: float | None = None
        self.hmd_seen_at: float = 0.0
        self.target_pan: float | None = None
        self.target_tilt: float | None = None
        self.locked_pan: float | None = None
        self.locked_tilt: float | None = None
        self.pan_saturated = False
        self.tilt_saturated = False
        self.rehome_pending_until = 0.0
        self.rehoming = False
        self.operator_present = True
        self.status = 'OK'
        self._last_log = 0.0
        self._log_every_s = 2.0

    @property
    def pan_limits(self) -> tuple[int, int]:
        return getattr(self.driver, 'PAN_LIMITS', None) or _driver_limits(self.driver, 'pan')

    @property
    def tilt_limits(self) -> tuple[int, int]:
        return getattr(self.driver, 'TILT_LIMITS', None) or _driver_limits(self.driver, 'tilt')

    def current_pan(self) -> float | None:
        return _driver_target(self.driver, 'pan', self.target_pan)

    def current_tilt(self) -> float | None:
        return _driver_target(self.driver, 'tilt', self.target_tilt)

    def set_mode(self, mode: str) -> str:
        if mode == PERSON_FOLLOW:
            self.status = 'PERSON_FOLLOW is reserved and not implemented'
            return self.mode
        if mode not in MODES:
            self.status = f'unknown mode {mode!r}'
            return self.mode
        self.mode = mode
        if mode == VR_FOLLOW:
            self.set_vr_neutral()
        elif mode == WORKSPACE_LOCK:
            self.lock_current()
        if self.verbose:
            print(f'  [head] mode = {mode}', flush=True)
        return self.mode

    def set_vr_neutral(self) -> bool:
        self.neutral_pan = self.current_pan()
        self.neutral_tilt = self.current_tilt()
        if self.hmd_yaw is None or self.hmd_pitch is None:
            self.neutral_yaw = self.neutral_pitch = None
            self.status = 'NO HMD DATA'
            return False
        self.neutral_yaw = self.hmd_yaw
        self.neutral_pitch = self.hmd_pitch
        self.status = 'OK'
        if self.verbose:
            print(f'  [head] VR neutral set: yaw={self.neutral_yaw:+.1f} pitch={self.neutral_pitch:+.1f} -> pan={self.neutral_pan} tilt={self.neutral_tilt}', flush=True)
        return True

    def lock_current(self) -> None:
        self.locked_pan = self.current_pan()
        self.locked_tilt = self.current_tilt()
        if self.verbose:
            print(f'  [head] workspace view locked at pan={self.locked_pan} tilt={self.locked_tilt}', flush=True)

    def request_rehome(self) -> str:
        now = time.time()
        if self.rehoming:
            return self.status
        if now < self.rehome_pending_until:
            self.rehome_pending_until = 0.0
            self.rehoming = True
            self.status = 'REHOMING'
            if self.verbose:
                print('  [head] re-home confirmed — driving to centre (rate-limited)', flush=True)
        else:
            self.rehome_pending_until = now + CONFIRM_WINDOW_S
            self.status = 'CONFIRM_REHOME'
            if self.verbose:
                print(f'  [head] re-home requested — press again within {CONFIRM_WINDOW_S:.0f}s to confirm', flush=True)
        return self.status

    def _tick_rehome(self) -> bool:
        pan_lo, pan_hi = self.pan_limits
        tilt_lo, tilt_hi = self.tilt_limits
        home_pan, home_tilt = ((pan_lo + pan_hi) / 2.0, (tilt_lo + tilt_hi) / 2.0)
        cur_pan, cur_tilt = (self.current_pan(), self.current_tilt())
        if cur_pan is None or cur_tilt is None:
            self.rehoming = False
            self.status = 'NO HEAD'
            return False
        cap = self.cfg.max_counts_per_tick
        new_pan = cur_pan + _clip(home_pan - cur_pan, cap)
        new_tilt = cur_tilt + _clip(home_tilt - cur_tilt, cap)
        moved = self.driver is not None and bool(_driver_goto(self.driver, new_pan, new_tilt))
        self.target_pan, self.target_tilt = (new_pan, new_tilt)
        if abs(new_pan - home_pan) < 3 and abs(new_tilt - home_tilt) < 3:
            self.rehoming = False
            self.status = 'OK'
            if self.mode == VR_FOLLOW:
                self.set_vr_neutral()
            elif self.mode == WORKSPACE_LOCK:
                self.lock_current()
            if self.verbose:
                print('  [head] re-home complete', flush=True)
        return moved

    def set_presence(self, present: bool) -> None:
        if present == self.operator_present:
            return
        self.operator_present = bool(present)
        if not present:
            self.neutral_yaw = self.neutral_pitch = None
            self.status = 'PAUSED — headset not worn'
        if self.verbose:
            print(f"  [head] operator {('present — follow resumes on next look' if present else 'left the headset — follow FROZEN')}", flush=True)

    def feed_hmd(self, yaw_deg: float | None, pitch_deg: float | None) -> None:
        if yaw_deg is None or pitch_deg is None:
            return
        self.hmd_yaw = float(yaw_deg)
        self.hmd_pitch = float(pitch_deg)
        self.hmd_seen_at = time.time()

    def _hmd_is_moving(self, threshold_deg: float=1.5) -> bool:
        if self.hmd_yaw is None:
            return False
        self._motion_ref = getattr(self, '_motion_ref', None)
        if self._motion_ref is None:
            self._motion_ref = (self.hmd_yaw, self.hmd_pitch, time.time())
            return False
        ry, rp, rt = self._motion_ref
        if abs(wrap_deg(self.hmd_yaw - ry)) > threshold_deg or abs(self.hmd_pitch - rp) > threshold_deg:
            self._motion_ref = (self.hmd_yaw, self.hmd_pitch, time.time())
            return True
        if time.time() - rt > 2.0:
            self._motion_ref = (self.hmd_yaw, self.hmd_pitch, time.time())
        return False

    def hmd_is_fresh(self, max_age_s: float=1.0) -> bool:
        return self.hmd_seen_at > 0.0 and time.time() - self.hmd_seen_at <= max_age_s

    def apply(self, stick=None) -> bool:
        if self.rehoming:
            return self._tick_rehome()
        if self.rehome_pending_until and time.time() >= self.rehome_pending_until:
            self.rehome_pending_until = 0.0
            if self.status == 'CONFIRM_REHOME':
                self.status = 'OK'
        if self.mode == MANUAL:
            if self.driver is None or stick is None:
                return False
            self.status = 'OK'
            return bool(self.driver.update(stick))
        if self.mode == WORKSPACE_LOCK:
            self.status = 'LOCKED'
            return False
        if self.mode == VR_FOLLOW:
            return self._apply_vr_follow()
        return False

    def _apply_vr_follow(self) -> bool:
        if not self.operator_present:
            if self.hmd_is_fresh(0.5) and self._hmd_is_moving():
                self.operator_present = True
                self.neutral_yaw = self.neutral_pitch = None
                if self.verbose:
                    print('  [head] head motion detected while marked absent — resuming follow', flush=True)
            else:
                self.status = 'PAUSED — headset not worn'
                return False
        if not self.hmd_is_fresh():
            self.status = 'NO HMD DATA'
            return False
        if self.neutral_yaw is None or self.neutral_pan is None:
            if not self.set_vr_neutral():
                return False
        d_yaw = wrap_deg(self.hmd_yaw - self.neutral_yaw)
        d_pitch = wrap_deg(self.hmd_pitch - self.neutral_pitch)
        dead = self.cfg.deadzone_deg
        d_yaw = 0.0 if abs(d_yaw) < dead else d_yaw - math.copysign(dead, d_yaw)
        d_pitch = 0.0 if abs(d_pitch) < dead else d_pitch - math.copysign(dead, d_pitch)
        if getattr(self.cfg, 'invert_pan', True):
            d_yaw = -d_yaw
        if getattr(self.cfg, 'invert_tilt', True):
            d_pitch = -d_pitch
        want_pan = self.neutral_pan + d_yaw * self.cfg.gain_pan
        want_tilt = self.neutral_tilt + d_pitch * self.cfg.gain_tilt
        pan_lo, pan_hi = self.pan_limits
        tilt_lo, tilt_hi = self.tilt_limits
        clamped_pan = min(max(want_pan, pan_lo), pan_hi)
        clamped_tilt = min(max(want_tilt, tilt_lo), tilt_hi)
        self.pan_saturated = clamped_pan != want_pan
        self.tilt_saturated = clamped_tilt != want_tilt
        cur_pan = self.current_pan()
        cur_tilt = self.current_tilt()
        if cur_pan is None or cur_tilt is None:
            self.status = 'NO HEAD'
            return False
        a = self.cfg.smoothing
        smooth_pan = cur_pan + a * (clamped_pan - cur_pan)
        smooth_tilt = cur_tilt + a * (clamped_tilt - cur_tilt)
        cap = self.cfg.max_counts_per_tick
        smooth_pan = cur_pan + _clip(smooth_pan - cur_pan, cap)
        smooth_tilt = cur_tilt + _clip(smooth_tilt - cur_tilt, cap)
        self.target_pan, self.target_tilt = (smooth_pan, smooth_tilt)
        self.status = 'PAN SATURATED' if self.pan_saturated else 'TILT SATURATED' if self.tilt_saturated else 'OK'
        moved = False
        if self.driver is not None:
            moved = bool(_driver_goto(self.driver, smooth_pan, smooth_tilt))
        now = time.time()
        if self.verbose and now - self._last_log > self._log_every_s:
            self._last_log = now
            note = f'  [{self.status}]' if self.status != 'OK' else ''
            print(f'  [head] mode=VR_FOLLOW yaw={d_yaw:+.1f} pitch={d_pitch:+.1f} pan={smooth_pan:.0f} tilt={smooth_tilt:.0f}{note}', flush=True)
        return moved

    def snapshot(self) -> dict:
        return {'mode': self.mode, 'status': self.status, 'hmd_yaw': self.hmd_yaw, 'hmd_pitch': self.hmd_pitch, 'hmd_fresh': self.hmd_is_fresh(), 'neutral_yaw': self.neutral_yaw, 'neutral_pitch': self.neutral_pitch, 'neutral_pan': self.neutral_pan, 'neutral_tilt': self.neutral_tilt, 'current_pan': self.current_pan(), 'current_tilt': self.current_tilt(), 'target_pan': self.target_pan, 'target_tilt': self.target_tilt, 'locked_pan': self.locked_pan, 'locked_tilt': self.locked_tilt, 'pan_limits': list(self.pan_limits), 'tilt_limits': list(self.tilt_limits), 'operator_present': self.operator_present, 'rehome_pending': time.time() < self.rehome_pending_until, 'rehoming': self.rehoming, 'pan_saturated': self.pan_saturated, 'tilt_saturated': self.tilt_saturated, 'gain_pan': self.cfg.gain_pan, 'gain_tilt': self.cfg.gain_tilt, 'deadzone_deg': self.cfg.deadzone_deg}

def _clip(value: float, magnitude: float) -> float:
    return max(-magnitude, min(magnitude, value))

def _driver_limits(driver, which: str) -> tuple[int, int]:
    try:
        import vr_extras
        return vr_extras.HEAD_PAN_LIMITS if which == 'pan' else vr_extras.HEAD_TILT_LIMITS
    except Exception:
        return (342, 3754) if which == 'pan' else (1479, 2617)

def _driver_target(driver, which: str, fallback):
    if driver is None:
        return fallback
    try:
        import vr_extras
        sid = vr_extras.HEAD_PAN_ID if which == 'pan' else vr_extras.HEAD_TILT_ID
        return driver.targets.get(sid, fallback)
    except Exception:
        return fallback

def _driver_goto(driver, pan: float, tilt: float) -> bool:
    try:
        import vr_extras
        driver._set_torque(True)
        for sid, limits, value in ((vr_extras.HEAD_PAN_ID, vr_extras.HEAD_PAN_LIMITS, pan), (vr_extras.HEAD_TILT_ID, vr_extras.HEAD_TILT_LIMITS, tilt)):
            value = max(limits[0], min(limits[1], value))
            driver.targets[sid] = value
            driver.bus.write(sid, vr_extras.ADDR_GOAL_POSITION, int(value))
        return True
    except Exception as exc:
        print(f'  [head] write failed: {exc}', flush=True)
        return False
