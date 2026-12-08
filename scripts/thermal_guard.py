#!/usr/bin/env python3
"""Library: sample one servo temperature per control tick, round-robin, and report servos over a threshold below the servo's own 70 C cut-out.

Usage:
    guard = ThermalGuard(arms)
hot = guard.poll()   # once per control tick

Adapt before use:
    - Import it into your own teleop loop; it expects arm objects with a bus to read from.
"""
import time
WARN_C = 50
STOP_C = 60
MAX_PLAUSIBLE_JUMP_C = 8
REWARN_S = 20.0
JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')

class ThermalGuard:

    def __init__(self, arms, warn_c=WARN_C, stop_c=STOP_C, verbose=True):
        self.targets = [(side, arm, joint) for side, arm in arms.items() if hasattr(arm, 'robot') for joint in JOINTS]
        self.warn_c, self.stop_c, self.verbose = (warn_c, stop_c, verbose)
        self.index = 0
        self.temperatures = {}
        self.last_warned = {}
        self.peak = {}
        self.rejected = 0
        self.over_limit = {}
        self.stopped = False

    def poll(self):
        if not self.targets:
            return []
        side, arm, joint = self.targets[self.index]
        self.index = (self.index + 1) % len(self.targets)
        key = (side, joint)
        try:
            try:
                arm.robot.bus.port_handler.ser.reset_input_buffer()
            except Exception:
                pass
            temperature = arm.robot.bus.read('Present_Temperature', joint)
        except Exception:
            return []
        previous = self.temperatures.get(key)
        if previous is not None and abs(temperature - previous) > MAX_PLAUSIBLE_JUMP_C:
            try:
                confirm = arm.robot.bus.read('Present_Temperature', joint)
            except Exception:
                return []
            if abs(confirm - temperature) > 2:
                self.rejected += 1
                if self.verbose and self.rejected % 10 == 1:
                    print(f'  [thermal] ignored an implausible reading: {side} {joint} {previous}C -> {temperature}C (re-read gave {confirm}C)', flush=True)
                return []
            temperature = confirm
        self.temperatures[key] = temperature
        self.peak[key] = max(self.peak.get(key, 0), temperature)
        if temperature >= self.stop_c:
            self.over_limit[key] = self.over_limit.get(key, 0) + 1
            if self.over_limit[key] < 2:
                if self.verbose:
                    print(f'  [thermal] {side} {joint} read {temperature}C — confirming before stopping', flush=True)
                return []
            if self.verbose:
                print(f'  [thermal] STOP: {side} {joint} at {temperature}C (limit {self.stop_c}C, confirmed twice)', flush=True)
            self.stopped = True
            return [(side, joint, temperature)]
        self.over_limit.pop(key, None)
        if temperature >= self.warn_c:
            now = time.time()
            if now - self.last_warned.get(key, 0) > REWARN_S:
                self.last_warned[key] = now
                if self.verbose:
                    print(f'  [thermal] warning: {side} {joint} at {temperature}C — ease off or let it cool', flush=True)
        return []

    def hottest(self):
        if not self.temperatures:
            return None
        (side, joint), temperature = max(self.temperatures.items(), key=lambda kv: kv[1])
        return (side, joint, temperature)

    def summary(self):
        lines = []
        for side in sorted({s for s, _ in self.peak}):
            joints = [(j, t) for (s, j), t in sorted(self.peak.items()) if s == side]
            lines.append(f'  {side}: ' + '  '.join((f'{j}={t}C' for j, t in joints)))
        return '\n'.join(lines)
