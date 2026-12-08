#!/usr/bin/env python3
"""Thumbstick control for the base wheels (left stick) and the head (right stick), written through the port handler the arm already owns.

Usage:
    import vr_extras   # used by vr_teleop.py and head_aim.py

Adapt before use:
    - Head IDs 7/8 on the left bus, wheel IDs 7/8/9 on the right bus.
"""
import math
import time
ADDR_TORQUE_ENABLE = (40, 1)
ADDR_GOAL_POSITION = (42, 2)
ADDR_GOAL_SPEED = (46, 2)
ADDR_TORQUE_LIMIT = (48, 2)
ADDR_PRESENT_POSITION = (56, 2)
WHEEL_MOUNT_DEG = {7: 120, 8: 240, 9: 0}
WHEEL_RADIUS_M = 0.05
BASE_RADIUS_M = 0.125
WHEEL_MAX_RAW = 3000
WHEEL_TORQUE_LIMIT = 400
BASE_MAX_SPEED_MS = 0.05
BASE_MAX_ROT_DEGS = 15.0
HEAD_PAN_ID = 7
HEAD_TILT_ID = 8
HEAD_PAN_LIMITS = (342, 3754)
HEAD_TILT_LIMITS = (1479, 2617)
HEAD_TORQUE_LIMIT = 200
HEAD_COUNTS_PER_TICK = 12
DEAD_ZONE = 0.15

def _encode_signed(value, sign_bit):
    return abs(int(value)) | 1 << sign_bit if value < 0 else int(value)

def _decode_signed(value, sign_bit):
    magnitude = value & (1 << sign_bit) - 1
    return -magnitude if value & 1 << sign_bit else magnitude

def _apply_dead_zone(value):
    if abs(value) < DEAD_ZONE:
        return 0.0
    scaled = (abs(value) - DEAD_ZONE) / (1.0 - DEAD_ZONE)
    return math.copysign(min(1.0, scaled), value)

def thumbstick_of(goal):
    meta = getattr(goal, 'metadata', None) or {}
    thumb = meta.get('thumbstick')
    if not thumb:
        return None
    return (float(thumb.get('x', 0.0)), float(thumb.get('y', 0.0)))

class _RawBus:

    def __init__(self, follower=None, device_path=None, baud=1000000):
        if follower is not None:
            self.port = follower.bus.port_handler
            self.packet = follower.bus.packet_handler
            self.owned = False
            return
        from scservo_sdk import PacketHandler, PortHandler
        self.port = PortHandler(device_path)
        if not self.port.openPort():
            raise OSError(f'cannot open {device_path}')
        self.port.setBaudRate(baud)
        self.packet = PacketHandler(0)
        self.owned = True

    def close(self):
        if getattr(self, 'owned', False):
            try:
                self.port.closePort()
            except Exception:
                pass

    def write(self, servo_id, addr_len, value):
        addr, size = addr_len
        f = self.packet.write1ByteTxRx if size == 1 else self.packet.write2ByteTxRx
        try:
            comm, _ = f(self.port, servo_id, addr, int(value))
        except Exception:
            return False
        return comm == 0

    def read(self, servo_id, addr_len):
        addr, size = addr_len
        f = self.packet.read1ByteTxRx if size == 1 else self.packet.read2ByteTxRx
        try:
            value, comm, _ = f(self.port, servo_id, addr)
        except Exception:
            return None
        return value if comm == 0 else None

def body_to_wheel_raw(x, y, theta_deg):
    theta_rad = math.radians(theta_deg)
    degps = {}
    for servo_id, mount_deg in WHEEL_MOUNT_DEG.items():
        a = math.radians(mount_deg - 90)
        linear = math.cos(a) * x + math.sin(a) * y + BASE_RADIUS_M * theta_rad
        degps[servo_id] = math.degrees(linear / WHEEL_RADIUS_M)
    steps_per_deg = 4096.0 / 360.0
    peak = max((abs(d) * steps_per_deg for d in degps.values()))
    if peak > WHEEL_MAX_RAW:
        degps = {sid: d * (WHEEL_MAX_RAW / peak) for sid, d in degps.items()}
    return {sid: int(round(d * steps_per_deg)) for sid, d in degps.items()}

class BaseDriver:

    def __init__(self, right_arm_follower=None, device_path=None, max_speed=BASE_MAX_SPEED_MS, verbose=True):
        self.bus = _RawBus(follower=right_arm_follower, device_path=device_path)
        self.max_speed = max_speed
        self.verbose = verbose
        self.enabled = False
        self.moving = False
        self.stop_failed = False
        for servo_id in WHEEL_MOUNT_DEG:
            self.bus.write(servo_id, ADDR_GOAL_SPEED, 0)
            self.bus.write(servo_id, ADDR_TORQUE_LIMIT, WHEEL_TORQUE_LIMIT)

    def _set_torque(self, on):
        if self.enabled == on:
            return
        for servo_id in WHEEL_MOUNT_DEG:
            self.bus.write(servo_id, ADDR_TORQUE_ENABLE, 1 if on else 0)
        self.enabled = on

    def update(self, stick):
        if stick is None:
            return self.stop()
        sx, sy = (_apply_dead_zone(stick[0]), _apply_dead_zone(stick[1]))
        if sx == 0.0 and sy == 0.0:
            return self.stop()
        vx = -sy * self.max_speed
        vy = -sx * self.max_speed
        cmd = body_to_wheel_raw(vx, vy, 0.0)
        self._set_torque(True)
        for servo_id, raw in cmd.items():
            self.bus.write(servo_id, ADDR_GOAL_SPEED, _encode_signed(raw, 15))
        if self.verbose and (not self.moving):
            print(f'  [base] moving  vx={vx:+.3f} vy={vy:+.3f} m/s', flush=True)
        self.moving = True
        return True

    def stop(self):
        was_moving = self.moving
        ok = True
        for servo_id in WHEEL_MOUNT_DEG:
            ok &= self.bus.write(servo_id, ADDR_GOAL_SPEED, 0)
            ok &= self.bus.write(servo_id, ADDR_TORQUE_ENABLE, 0)
        self.enabled = False
        if ok:
            self.stop_failed = False
            if self.verbose and was_moving:
                print('  [base] stopped', flush=True)
        elif not self.stop_failed:
            self.stop_failed = True
            print('  [base] STOP WRITES FAILED — the wheels may still be powered. Run: python base_watchdog.py --once', flush=True)
        self.moving = False
        return False

class HeadDriver:

    def __init__(self, left_arm_follower, verbose=True):
        self.bus = _RawBus(left_arm_follower)
        self.verbose = verbose
        self.enabled = False
        self.targets = {}
        for servo_id, limits in ((HEAD_PAN_ID, HEAD_PAN_LIMITS), (HEAD_TILT_ID, HEAD_TILT_LIMITS)):
            self.bus.write(servo_id, ADDR_TORQUE_LIMIT, HEAD_TORQUE_LIMIT)
            raw = self.bus.read(servo_id, ADDR_PRESENT_POSITION)
            pos = _decode_signed(raw, 15) if raw is not None else sum(limits) // 2
            self.targets[servo_id] = max(limits[0], min(limits[1], pos))

    def _set_torque(self, on):
        if self.enabled == on:
            return
        if on:
            for servo_id in (HEAD_PAN_ID, HEAD_TILT_ID):
                self.bus.write(servo_id, ADDR_GOAL_POSITION, int(self.targets[servo_id]))
        for servo_id in (HEAD_PAN_ID, HEAD_TILT_ID):
            self.bus.write(servo_id, ADDR_TORQUE_ENABLE, 1 if on else 0)
        self.enabled = on

    def update(self, stick):
        if stick is None:
            return False
        sx, sy = (_apply_dead_zone(stick[0]), _apply_dead_zone(stick[1]))
        if sx == 0.0 and sy == 0.0:
            return False
        self._set_torque(True)
        for servo_id, limits, amount in ((HEAD_PAN_ID, HEAD_PAN_LIMITS, sx), (HEAD_TILT_ID, HEAD_TILT_LIMITS, sy)):
            if amount == 0.0:
                continue
            target = self.targets[servo_id] + amount * HEAD_COUNTS_PER_TICK
            self.targets[servo_id] = max(limits[0], min(limits[1], target))
            self.bus.write(servo_id, ADDR_GOAL_POSITION, int(self.targets[servo_id]))
        return True

    def release(self):
        results = [self.bus.write(servo_id, ADDR_TORQUE_ENABLE, 0) for servo_id in (HEAD_PAN_ID, HEAD_TILT_ID)]
        self.enabled = False
        if not all(results):
            print('  [head] release writes failed — the head may still be holding torque. Run: python check_arms.py --release', flush=True)

def shutdown(base=None, head=None):
    if base is not None:
        base.stop()
    if head is not None:
        head.release()
