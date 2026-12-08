#!/usr/bin/env python3
"""Find the head pan/tilt range with torque off (you turn it by hand), then optionally set centre, limits and position mode.

Usage:
    python head_test.py                # passive, torque off
    python head_test.py --drive        # gentle move inside the measured range
    python head_test.py --configure    # writes EEPROM
    python head_test.py --recentre

Adapt before use:
    - Head servos are IDs 7 (pan) and 8 (tilt) on the left bus.
"""
import argparse
import os
import sys
import time
LEROBOT_PYTHON = os.path.expanduser('~/miniconda3/envs/lerobot/bin/python')
try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:
    if sys.executable != LEROBOT_PYTHON and os.path.isfile(LEROBOT_PYTHON):
        os.execv(LEROBOT_PYTHON, [LEROBOT_PYTHON, os.path.abspath(__file__), *sys.argv[1:]])
    sys.exit('scservo_sdk not found. Is the lerobot env installed?')
import bus_guard
HEAD_IDS = (7, 8)
EXPECTED_BUS_SERVOS = 8
BAUD_RATE = 1000000
ADDR_TORQUE_ENABLE = (40, 1)
ADDR_GOAL_POSITION = (42, 2)
ADDR_GOAL_SPEED = (46, 2)
ADDR_TORQUE_LIMIT = (48, 2)
ADDR_PRESENT_POSITION = (56, 2)
ADDR_PRESENT_LOAD = (60, 2)
ADDR_PRESENT_VOLTAGE = (62, 1)
ADDR_PRESENT_TEMPERATURE = (63, 1)
ADDR_OPERATING_MODE = (33, 1)
ADDR_HOMING_OFFSET = (31, 2)
ADDR_MIN_POSITION_LIMIT = (9, 2)
ADDR_MAX_POSITION_LIMIT = (11, 2)
ADDR_LOCK = (55, 1)
SAMPLE_HZ = 20
DRIVE_TORQUE_LIMIT = 200
DRIVE_STEP = 8
DRIVE_TICK = 0.05
DRIVE_MARGIN = 100
MAX_LOAD = 300

def dec(value, bit):
    magnitude = value & (1 << bit) - 1
    return -magnitude if value & 1 << bit else magnitude

class Bus:

    def __init__(self, device_path):
        self.port = PortHandler(device_path)
        if not self.port.openPort():
            raise SystemExit(f'cannot open {device_path}')
        self.port.setBaudRate(BAUD_RATE)
        self.packet = PacketHandler(0)

    def read(self, sid, addr_len):
        addr, n = addr_len
        f = self.packet.read1ByteTxRx if n == 1 else self.packet.read2ByteTxRx
        v, comm, _ = f(self.port, sid, addr)
        return v if comm == COMM_SUCCESS else None

    def write(self, sid, addr_len, value):
        addr, n = addr_len
        f = self.packet.write1ByteTxRx if n == 1 else self.packet.write2ByteTxRx
        comm, _ = f(self.port, sid, addr, value)
        return comm == COMM_SUCCESS

    def position(self, sid):
        v = self.read(sid, ADDR_PRESENT_POSITION)
        return dec(v, 15) if v is not None else None

    def load(self, sid):
        v = self.read(sid, ADDR_PRESENT_LOAD)
        return abs(dec(v, 10)) if v is not None else None

    def close(self):
        self.port.closePort()

def find_left_bus():
    import glob
    from pathlib import Path
    for link in sorted(glob.glob('/dev/serial/by-id/*')):
        dev = str(Path(link).resolve())
        port = PortHandler(dev)
        if not port.openPort():
            continue
        port.setBaudRate(BAUD_RATE)
        packet = PacketHandler(0)
        count = sum((1 for sid in range(1, 16) if packet.ping(port, sid)[1] == COMM_SUCCESS))
        port.closePort()
        if count == EXPECTED_BUS_SERVOS:
            return dev
    return None
WRAP_JUMP = 1500
ENCODER_RANGE = 4096

def record_axis(bus, prompt):
    print(f'\n{prompt}')
    print('  Move it SLOWLY to one extreme, then the other, then back to the middle.')
    print('  Hold the OTHER axis still with your other hand — both servos are limp, so moving')
    print('  one axis can drag the other round and make both look like they moved.')
    print('  Press ENTER here when you are done.\n')
    raw_prev = {sid: bus.position(sid) for sid in HEAD_IDS}
    offset = {sid: 0 for sid in HEAD_IDS}
    wraps = {sid: 0 for sid in HEAD_IDS}
    seen = {sid: [raw_prev[sid], raw_prev[sid]] for sid in HEAD_IDS}
    stop = False
    import threading

    def wait_for_enter():
        nonlocal stop
        input()
        stop = True
    threading.Thread(target=wait_for_enter, daemon=True).start()
    last_print = 0
    while not stop:
        for sid in HEAD_IDS:
            raw = bus.position(sid)
            if raw is None:
                continue
            delta = raw - raw_prev[sid]
            if delta > WRAP_JUMP:
                offset[sid] -= ENCODER_RANGE
                wraps[sid] += 1
            elif delta < -WRAP_JUMP:
                offset[sid] += ENCODER_RANGE
                wraps[sid] += 1
            raw_prev[sid] = raw
            pos = raw + offset[sid]
            seen[sid][0] = min(seen[sid][0], pos)
            seen[sid][1] = max(seen[sid][1], pos)
        if time.time() - last_print > 0.5:
            parts = [f'ID{sid}: {seen[sid][0]}..{seen[sid][1]} (span {seen[sid][1] - seen[sid][0]}' + (f', {wraps[sid]} wrap' if wraps[sid] else '') + ')' for sid in HEAD_IDS]
            print('\r  ' + '   '.join(parts) + '        ', end='', flush=True)
            last_print = time.time()
        time.sleep(1.0 / SAMPLE_HZ)
    print()
    return {sid: (lo, hi, hi - lo, wraps[sid]) for sid, (lo, hi) in seen.items()}
HEAD_PAN_ID = 7
HEAD_TILT_ID = 8
PAN_TOTAL_DEG = 300
TILT_TOTAL_DEG = 100
ENCODER_CENTRE = 2048

def deg_to_counts(deg):
    return int(round(deg * ENCODER_RANGE / 360.0))

def encode_sign_magnitude(value, sign_bit):
    return abs(value) | 1 << sign_bit if value < 0 else value

def configure_head(bus):
    print('\n' + '=' * 62)
    print('CONFIGURE HEAD — writes to servo EEPROM')
    print('=' * 62)
    print('This sets, for ID 7 (pan) and ID 8 (tilt):')
    print('  * Homing_Offset      so the centred head reads 2048, away from the 0/4095 wrap')
    print(f'  * Position limits    pan +-{PAN_TOTAL_DEG / 2:.0f} deg, tilt +-{TILT_TOTAL_DEG / 2:.0f} deg')
    print('  * Operating_Mode 0   position mode, so a command stops at its target instead of')
    print('                       spinning forever like velocity mode does')
    print('\nEEPROM writes are persistent and have a limited cycle count — do this once, not in a loop.')
    print('\nPoint the head STRAIGHT AHEAD and LEVEL, then hold it there.')
    if input('Is the head centred? (yes/no): ').strip().lower() not in ('y', 'yes'):
        print('Nothing written.')
        return 1
    plan = []
    for sid, label, total_deg in ((HEAD_PAN_ID, 'pan', PAN_TOTAL_DEG), (HEAD_TILT_ID, 'tilt', TILT_TOTAL_DEG)):
        pos_now = bus.position(sid)
        homing_now = dec(bus.read(sid, ADDR_HOMING_OFFSET), 11)
        if pos_now is None or homing_now is None:
            print(f'  ID {sid} not answering — aborting.')
            return 1
        actual = pos_now + homing_now
        homing_new = actual - ENCODER_CENTRE
        half = deg_to_counts(total_deg) // 2
        plan.append((sid, label, pos_now, homing_now, homing_new, ENCODER_CENTRE - half, ENCODER_CENTRE + half))
    print(f"\n  {'axis':<6}{'ID':<4}{'pos now':>9}{'homing now':>12}{'homing new':>12}{'new limits':>16}")
    for sid, label, pos_now, h_old, h_new, lo, hi in plan:
        print(f"  {label:<6}{sid:<4}{pos_now:>9}{h_old:>12}{h_new:>12}{f'{lo} .. {hi}':>16}")
    if input('\nWrite these to the servos? (yes/no): ').strip().lower() not in ('y', 'yes'):
        print('Nothing written.')
        return 1
    for sid, label, _, _, h_new, lo, hi in plan:
        bus.write(sid, ADDR_TORQUE_ENABLE, 0)
        bus.write(sid, ADDR_LOCK, 0)
        time.sleep(0.02)
        bus.write(sid, ADDR_HOMING_OFFSET, encode_sign_magnitude(h_new, 11))
        bus.write(sid, ADDR_MIN_POSITION_LIMIT, lo)
        bus.write(sid, ADDR_MAX_POSITION_LIMIT, hi)
        bus.write(sid, ADDR_OPERATING_MODE, 0)
        bus.write(sid, ADDR_TORQUE_LIMIT, DRIVE_TORQUE_LIMIT)
        time.sleep(0.05)
        bus.write(sid, ADDR_LOCK, 1)
        time.sleep(0.02)
    print('\nVerifying what the servos actually stored:')
    ok = True
    for sid, label, _, _, h_new, lo, hi in plan:
        got_h = dec(bus.read(sid, ADDR_HOMING_OFFSET), 11)
        got_lo = bus.read(sid, ADDR_MIN_POSITION_LIMIT)
        got_hi = bus.read(sid, ADDR_MAX_POSITION_LIMIT)
        got_mode = bus.read(sid, ADDR_OPERATING_MODE)
        good = got_h == h_new and got_lo == lo and (got_hi == hi) and (got_mode == 0)
        ok = ok and good
        print(f"  {label:<6}ID {sid}  homing={got_h} limits={got_lo}..{got_hi} mode={got_mode}  pos now {bus.position(sid)}   {('OK' if good else 'MISMATCH')}")
    print('\n' + ('Head configured. The servos now refuse to go past these limits themselves.' if ok else 'Something did not stick — do not drive the head until this is resolved.'))
    return 0 if ok else 1

def recentre_head(bus):
    print('\n' + '=' * 62)
    print('RE-CENTRE HEAD — rewrites Homing_Offset only')
    print('=' * 62)
    for sid in HEAD_IDS:
        bus.write(sid, ADDR_TORQUE_ENABLE, 0)
    print('Torque off — the head is limp so you can position it by hand.')
    print('Point it STRAIGHT AHEAD and LEVEL, and hold it there.')
    if input('Is the head centred? (yes/no): ').strip().lower() not in ('y', 'yes'):
        print('Nothing written.')
        return 1
    plan = []
    for sid, label in ((HEAD_PAN_ID, 'pan'), (HEAD_TILT_ID, 'tilt')):
        pos = bus.position(sid)
        homing = dec(bus.read(sid, ADDR_HOMING_OFFSET), 11)
        if pos is None or homing is None:
            print(f'  ID {sid} not answering — aborting.')
            return 1
        homing_new = pos + homing - ENCODER_CENTRE
        plan.append((sid, label, pos, homing, homing_new))
    print(f"\n  {'axis':<6}{'ID':<4}{'reads now':>11}{'homing now':>12}{'homing new':>12}{'shift':>8}")
    for sid, label, pos, h_old, h_new in plan:
        print(f'  {label:<6}{sid:<4}{pos:>11}{h_old:>12}{h_new:>12}{h_new - h_old:>+8}')
    print(f'\n  After this, a centred head reads {ENCODER_CENTRE} on both axes.')
    if input('Write? (yes/no): ').strip().lower() not in ('y', 'yes'):
        print('Nothing written.')
        return 1
    for sid, _, _, _, h_new in plan:
        bus.write(sid, ADDR_LOCK, 0)
        time.sleep(0.02)
        bus.write(sid, ADDR_HOMING_OFFSET, encode_sign_magnitude(h_new, 11))
        time.sleep(0.05)
        bus.write(sid, ADDR_LOCK, 1)
        time.sleep(0.02)
    print('\nVerifying:')
    ok = True
    for sid, label, _, _, h_new in plan:
        got_h = dec(bus.read(sid, ADDR_HOMING_OFFSET), 11)
        pos = bus.position(sid)
        lo = bus.read(sid, ADDR_MIN_POSITION_LIMIT)
        hi = bus.read(sid, ADDR_MAX_POSITION_LIMIT)
        centred = abs(pos - ENCODER_CENTRE) <= 3
        ok = ok and got_h == h_new and centred
        print(f"  {label:<6}ID {sid}  homing={got_h}  reads {pos}  limits {lo}..{hi}  travel {pos - lo} / {hi - pos} counts either side   {('OK' if got_h == h_new and centred else 'CHECK')}")
    return 0 if ok else 1

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--drive', action='store_true', help='after passive discovery, gently drive each axis inside the measured range')
    ap.add_argument('--configure', action='store_true', help='set centre, hard limits and position mode on the head servos (EEPROM)')
    ap.add_argument('--recentre', '--recenter', action='store_true', dest='recentre', help='re-zero the centre only, leaving limits and mode alone')
    args = ap.parse_args()
    bus_guard.require_free('head_test.py')
    dev = find_left_bus()
    if not dev:
        sys.exit(f'No bus with {EXPECTED_BUS_SERVOS} servos found — the left arm is not answering.')
    print(f'Left bus: {dev}')
    bus = Bus(dev)
    try:
        for sid in HEAD_IDS:
            bus.write(sid, ADDR_GOAL_SPEED, 0)
            bus.write(sid, ADDR_TORQUE_ENABLE, 0)
        print('Torque disabled on ID 7 and 8 — the head is limp and will not push back.')
        print('NOTE: a limp tilt axis may drop under the weight of the camera. Support it.\n')
        for sid in HEAD_IDS:
            print(f'  ID {sid}  mode={bus.read(sid, ADDR_OPERATING_MODE)}  pos={bus.position(sid)}  {bus.read(sid, ADDR_PRESENT_VOLTAGE) / 10.0:.1f} V  {bus.read(sid, ADDR_PRESENT_TEMPERATURE)}C')
        if args.configure:
            return configure_head(bus)
        if args.recentre:
            return recentre_head(bus)
        pan = record_axis(bus, 'STEP 1 — turn the head LEFT and RIGHT only (pan).')
        tilt = record_axis(bus, 'STEP 2 — tilt the head UP and DOWN only.')
        pan_id = max(HEAD_IDS, key=lambda s: pan[s][2])
        tilt_id = max(HEAD_IDS, key=lambda s: tilt[s][2])
        print('\n' + '=' * 62)
        print('RESULT — both servos, both steps, so coupling is visible')
        print('=' * 62)
        print(f"  {'step':<22}{'servo':<8}{'range':>18}{'span':>8}{'degrees':>10}  wraps")
        for step_label, data in (('STEP 1 pan (L-R)', pan), ('STEP 2 tilt (U-D)', tilt)):
            for sid in HEAD_IDS:
                lo, hi, span, wrapped = data[sid]
                degrees = span * 360 / ENCODER_RANGE
                mark = '  <-- moved most' if span == max((data[s][2] for s in HEAD_IDS)) else ''
                print(f"  {step_label:<22}ID {sid:<5}{f'{lo} .. {hi}':>18}{span:>8}{degrees:>9.0f}°{wrapped:>6}{mark}")
            print()
        for label, sid, data in (('pan  (left-right)', pan_id, pan), ('tilt (up-down)  ', tilt_id, tilt)):
            degrees = data[sid][2] * 360 / ENCODER_RANGE
            if degrees > 300:
                print(f'  NOTE: {label} spans {degrees:.0f}° — more than a camera mount should')
                print(f"        manage. Either that servo's shaft is not attached to anything,")
                print(f'        or the axis really does rotate freely. Check by hand.')
        if pan_id == tilt_id:
            print('\n  WARNING: the same servo moved most in both steps. Either only one axis is')
            print('  actually connected, or the two steps were not done separately. Re-run.')
            return 1
        print(f'\n  Put these into vr_teleop.py when wiring the right thumbstick:')
        print(f'    HEAD_PAN_ID  = {pan_id}   safe range {pan[pan_id][0] + DRIVE_MARGIN} .. {pan[pan_id][1] - DRIVE_MARGIN}')
        print(f'    HEAD_TILT_ID = {tilt_id}   safe range {tilt[tilt_id][0] + DRIVE_MARGIN} .. {tilt[tilt_id][1] - DRIVE_MARGIN}')
        print(f'  (a {DRIVE_MARGIN}-count margin is kept away from each mechanical stop)')
        if not args.drive:
            print('\nPassive discovery only — nothing was powered. Re-run with --drive to test')
            print('a gentle powered move inside the range you just measured.')
            return 0
        print('\n' + '=' * 62)
        print('POWERED TEST — weak torque, small moves, inside the measured range only')
        print('=' * 62)
        print('These servos are in VELOCITY mode. Position control needs mode 0, which is an')
        print('EEPROM write. That is a persistent change to the servo, so it needs your say-so.')
        answer = input('Switch ID 7/8 to position mode and run the gentle test? (yes/no): ').strip().lower()
        if answer not in ('y', 'yes'):
            print('Skipped. Servos left exactly as they were.')
            return 0
        for label, sid, data in (('pan', pan_id, pan), ('tilt', tilt_id, tilt)):
            lo, hi = (data[sid][0], data[sid][1])
            lo, hi = (lo + DRIVE_MARGIN, hi - DRIVE_MARGIN)
            if hi <= lo:
                print(f'  {label} (ID {sid}): measured range too small to test safely, skipping.')
                continue
            start = bus.position(sid)
            target = max(lo, min(hi, start + 150))
            print(f'\n  {label} (ID {sid}): {start} -> {target}  (safe range {lo}..{hi})')
            bus.write(sid, ADDR_OPERATING_MODE, 0)
            bus.write(sid, ADDR_TORQUE_LIMIT, DRIVE_TORQUE_LIMIT)
            bus.write(sid, ADDR_GOAL_POSITION, start)
            bus.write(sid, ADDR_TORQUE_ENABLE, 1)
            goal = start
            stuck = 0
            last = start
            t0 = time.time()
            while abs(goal - target) > 2 and time.time() - t0 < 10:
                goal += DRIVE_STEP if goal < target else -DRIVE_STEP
                goal = max(lo, min(hi, goal))
                bus.write(sid, ADDR_GOAL_POSITION, goal)
                time.sleep(DRIVE_TICK)
                pos, load = (bus.position(sid), bus.load(sid))
                if load is not None and load > MAX_LOAD:
                    print(f'    load {load} exceeded {MAX_LOAD} at position {pos} — stopping.')
                    break
                stuck = stuck + 1 if pos is not None and abs(pos - last) < 2 else 0
                last = pos if pos is not None else last
                if stuck > 20:
                    print(f'    not moving at {pos} while commanded {goal} — stopping.')
                    break
            print(f'    ended at {bus.position(sid)}, load {bus.load(sid)}')
            bus.write(sid, ADDR_TORQUE_ENABLE, 0)
        return 0
    finally:
        for sid in HEAD_IDS:
            bus.write(sid, ADDR_GOAL_SPEED, 0)
            bus.write(sid, ADDR_TORQUE_ENABLE, 0)
        print('\nHead servos left with torque disabled.')
        bus.close()
if __name__ == '__main__':
    sys.exit(main())
