#!/usr/bin/env python3
"""Torque off, you rest the gripper tip on the table by hand, it reads the joints and computes the table height in the arm's own frame.

Usage:
    python measure_table.py --arm left --port /dev/ttyACM1
    python measure_table.py --arm right --port <port> --pivot   # measure gripper length

Adapt before use:
    - Expects ~/XLeRobot/software/src (for SO101Kinematics) and so_follower calibration files. Redo after any gripper change.
"""
from __future__ import annotations
import argparse
import math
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
    sys.exit(f'scservo_sdk not found and no python at {LEROBOT_PYTHON}')
XLE_MODEL_PATH = Path.home() / 'XLeRobot' / 'software' / 'src'
if XLE_MODEL_PATH.is_dir():
    sys.path.insert(0, str(XLE_MODEL_PATH))
import teleop_config
BAUD = 1000000
RESOLUTION = 4096
ADDR_PRESENT_POSITION = 56
ADDR_TORQUE_ENABLE = 40
SHOULDER_LIFT_ID, ELBOW_FLEX_ID = (2, 3)
WRIST_FLEX_ID = 4
SHOULDER_PAN_ID = 1
FULL_EXT = 0.2509
URDF_GRIPPER_LEN_M = 0.1574

def read_joint_deg(packet, port, sid: int, cal: dict) -> float:
    raw, comm, err = packet.read2ByteTxRx(port, sid, ADDR_PRESENT_POSITION)
    if comm != COMM_SUCCESS or err != 0:
        raise OSError(f'servo {sid} did not answer (comm={comm}, err={err})')
    mid = (cal['range_min'] + cal['range_max']) / 2
    return (raw - mid) * 360.0 / (RESOLUTION - 1)

def load_calibration(side: str) -> dict:
    import json
    path = Path.home() / '.cache' / 'huggingface' / 'lerobot' / 'calibration' / 'robots' / 'so_follower' / f'{side}_arm.json'
    if not path.is_file():
        sys.exit(f'calibration file not found: {path}')
    return json.loads(path.read_text())

def _json_dumps(obj):
    import json as _json
    return _json.dumps(obj)

def fit_circle(pts):
    import numpy as np
    P = np.asarray(pts, dtype=float)
    A = np.column_stack([2 * P[:, 0], 2 * P[:, 1], np.ones(len(P))])
    b = (P ** 2).sum(axis=1)
    (cy, cz, c), *_ = np.linalg.lstsq(A, b, rcond=None)
    r = math.sqrt(max(c + cy * cy + cz * cz, 0.0))
    resid = np.hypot(P[:, 0] - cy, P[:, 1] - cz) - r
    return (cy, cz, r, float(np.sqrt((resid ** 2).mean())))

def fit_uncertainty(pts, draws=80, seed=0):
    import numpy as np
    rng = np.random.default_rng(seed)
    P = np.asarray(pts, dtype=float)
    zs, rs = ([], [])
    for _ in range(draws):
        sample = P[rng.integers(0, len(P), len(P))]
        try:
            _, cz, r, _ = fit_circle(sample)
        except Exception:
            continue
        zs.append(cz)
        rs.append(r)
    if len(zs) < draws // 2:
        return (float('inf'), float('inf'))
    return (float(np.std(zs)), float(np.std(rs)))

def arc_span_deg(pts):
    import numpy as np
    P = np.asarray(pts, dtype=float)
    d = ((P[:, None, :] - P[None, :, :]) ** 2).sum(-1)
    i, j = np.unravel_index(d.argmax(), d.shape)
    a, b = (P[i], P[j])
    chord = float(np.hypot(*b - a))
    if chord < 0.02:
        return 0.0
    n = (b - a) / chord
    sag = float(np.abs((P - a) @ np.array([-n[1], n[0]])).max())
    if sag < 1e-09:
        return 0.0
    r = (chord * chord / 4 + sag * sag) / (2 * sag)
    return math.degrees(2 * math.asin(min(1.0, chord / (2 * r))))

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--arm', choices=('left', 'right'), required=True)
    ap.add_argument('--port', required=True, help='serial port CURRENTLY holding this arm — check_arms.py tells you which is which')
    ap.add_argument('--delay', type=float, default=None, help='sample this many seconds after start instead of waiting for Enter — for when both hands are holding the arm')
    ap.add_argument('--pivot', type=float, metavar='SECONDS', nargs='?', const=25.0, help="MEASURE THIS ROBOT'S OWN GRIPPER. Keep the tip pinned on ONE spot and rock the arm through as wide an arc as it reaches for this long. Every wrist position then lies on a circle centred on the contact point, so fitting it returns the table height (centre) AND the wrist-to-tip length (radius) from THIS hardware — no drawing, no ruler, and no requirement to hold the gripper at any particular angle.")
    ap.add_argument('--json', action='store_true', help="print one machine-readable JSON line instead of the human report — used by the dashboard's calibration wizard")
    ap.add_argument('--samples', type=int, default=5, help='readings to average once you confirm contact (default 5)')
    args = ap.parse_args()
    bus_guard.require_free('measure_table.py')
    try:
        import arm_kinematics
    except ImportError:
        sys.exit(f'arm_kinematics not importable — expected XLeRobot at {XLE_MODEL_PATH}')
    calib = load_calibration(args.arm)
    port = PortHandler(args.port)
    if not port.openPort():
        sys.exit(f'cannot open {args.port}')
    port.setBaudRate(BAUD)
    packet = PacketHandler(0)

    def torque_state(sid: int) -> int:
        v, comm, err = packet.read1ByteTxRx(port, sid, ADDR_TORQUE_ENABLE)
        return v if comm == COMM_SUCCESS and err == 0 else -1
    try:
        for sid in (SHOULDER_LIFT_ID, ELBOW_FLEX_ID):
            if torque_state(sid) == 1:
                if args.json:
                    import json as _json
                    print(_json.dumps({'ok': False, 'error': 'torque_on', 'servo': sid}), flush=True)
                    return 1
                print(f'{args.arm} arm is holding torque (servo {sid}).', file=sys.stderr)
                print('Release it first:  python check_arms.py --release', file=sys.stderr)
                print('(The arm will go limp — hold it before you run that.)', file=sys.stderr)
                return 1
        sl = calib['shoulder_lift']
        ef = calib['elbow_flex']
        wf = calib.get('wrist_flex')
        if args.pivot:
            if not args.json:
                print(f'\n{args.arm.upper()} arm, torque off.')
                print('Put the GRIPPER TIP on ONE spot on the table and KEEP IT THERE.')
                print('Then rock the arm slowly through as wide a range as it will reach --')
                print('upright, leaning forward, leaning back -- WITHOUT sliding the tip.')
                print(f'Sampling for {args.pivot:.0f}s. Wider swing = better fit.\n')
                for remaining in range(3, 0, -1):
                    print(f'  starting in {remaining}...', flush=True)
                    time.sleep(1)
            sp = calib.get('shoulder_pan')
            pts, j4p, j1p, t0 = ([], [], [], time.time())
            while time.time() - t0 < args.pivot:
                j2 = read_joint_deg(packet, port, SHOULDER_LIFT_ID, sl)
                j3 = read_joint_deg(packet, port, ELBOW_FLEX_ID, ef)
                pts.append(arm_kinematics.forward(j2, j3))
                if wf:
                    j4p.append(read_joint_deg(packet, port, WRIST_FLEX_ID, wf))
                if sp:
                    j1p.append(read_joint_deg(packet, port, SHOULDER_PAN_ID, sp))
                if not args.json and len(pts) % 10 == 0:
                    print(f'  {len(pts)} samples, {args.pivot - (time.time() - t0):.0f}s left', flush=True)
                time.sleep(0.08)
            if len(pts) < 20:
                msg = f'only {len(pts)} samples — too few to fit anything'
                print(_json_dumps({'ok': False, 'error': msg}) if args.json else f'\n  !! {msg}')
                return 1
            cy, cz, radius, rms = fit_circle(pts)
            span = arc_span_deg(pts)
            sd_z, sd_r = fit_uncertainty(pts)
            pan_swing = max(j1p) - min(j1p) if j1p else None
            problems = []
            if span == 0.0:
                problems.append('the arm barely moved — the wrist travelled less than 2 cm, so there is no arc to fit. Rock it through a big visible sweep.')
            elif span < 45:
                problems.append(f'the arm only swept {span:.0f}° of arc — below ~45° the centre is biased in a way resampling cannot see; swing it wider')
            if pan_swing is not None and pan_swing > 3:
                problems.append(f'shoulder_pan moved {pan_swing:.1f}° during the sweep — the arm was TWISTED, not just rocked. The model assumes one vertical plane, so this alone puts the points about {200 * (1 - math.cos(math.radians(pan_swing))):.1f} mm off. Hold the upper arm so it cannot rotate sideways, and redo.')
            if rms > 0.004:
                cause = 'the tip slid or rolled on the table (shoulder_pan was steady, so it is not a twist)' if pan_swing is not None and pan_swing <= 3 else 'the tip slid, or the arm was twisted out of its vertical plane'
                problems.append(f'points sit {rms * 1000:.1f} mm off the circle — {cause}')
            if sd_z > 0.002 and span >= 45 and (rms <= 0.004):
                problems.append(f'table height is only pinned to ±{sd_z * 1000:.1f} mm despite a clean fit — swing wider than {span:.0f}° and re-run')
            elif sd_z > 0.002:
                problems.append(f'table height is only pinned to ±{sd_z * 1000:.1f} mm — that follows from the scatter above, not from the sweep ({span:.0f}° is already plenty)')
            if not 0.05 < radius < 0.35:
                problems.append(f'radius {radius:.3f} m is not a plausible gripper length')
            if args.json:
                print(_json_dumps({'ok': not problems, 'mode': 'pivot', 'arm': args.arm, 'table_z': round(cz, 4), 'table_y': round(cy, 4), 'gripper_len_m': round(radius, 4), 'urdf_gripper_len_m': URDF_GRIPPER_LEN_M, 'rms_mm': round(rms * 1000, 2), 'arc_span_deg': round(span, 1), 'table_z_sigma_mm': round(sd_z * 1000, 2), 'gripper_len_sigma_mm': round(sd_r * 1000, 2), 'samples': len(pts), 'wrist_flex_range_deg': None if not j4p else [round(min(j4p), 1), round(max(j4p), 1)], 'shoulder_pan_swing_deg': None if pan_swing is None else round(pan_swing, 1), 'problems': problems}), flush=True)
                return 0 if not problems else 1
            print(f'\n  {len(pts)} samples, {span:.0f}° of arc swept, points lie {rms * 1000:.2f} mm from the fitted circle')
            print(f'  resampling says: table height ±{sd_z * 1000:.2f} mm, gripper length ±{sd_r * 1000:.2f} mm (1 sigma)')
            print(f'\n  GRIPPER LENGTH (wrist -> the point you held on the table)')
            print(f'    measured on THIS robot = {radius:.4f} m  ({radius * 1000:.1f} mm)')
            print(f'    upstream URDF says       {URDF_GRIPPER_LEN_M:.4f} m  (difference {abs(radius - URDF_GRIPPER_LEN_M) * 1000:.1f} mm)')
            print(f'\n  TABLE SURFACE (the contact point, in the shoulder frame)')
            print(f'    y = {cy:+.4f} m   z = {cz:+.4f} m')
            print(f'\n  This z is the TIP height and is pose-independent — it did not depend on')
            print(f'  holding the gripper at any particular angle. The wrist bound to put in the')
            print(f'  config is this z plus however high the wrist rides in the pose you will')
            print(f'  actually work in; with the gripper vertical that is z + {radius:.3f} = {cz + radius:+.4f}.')
            if j4p:
                print(f'\n  wrist_flex spanned {min(j4p):+.1f}..{max(j4p):+.1f} deg during the sweep')
            if pan_swing is not None:
                print(f"  shoulder_pan moved {pan_swing:.1f} deg ({('OK' if pan_swing <= 3 else 'TOO MUCH — this is the fault')})")
            for w in problems:
                print(f'\n  !! {w}')
            return 1 if problems else 0
        if not args.json:
            print(f'\n{args.arm.upper()} arm, torque off. Place the GRIPPER TIP on the table')
            print('surface where cups will actually stand and hold it still.')
            print('(Ctrl-C to abort. Nothing is written to the servos at any point.)\n')
        if args.delay is not None:
            for remaining in range(int(args.delay), 0, -1):
                if not args.json:
                    print(f'  measuring in {remaining}...', flush=True)
                time.sleep(1)
        else:
            input('  ready > ')
        ys, zs, j4s = ([], [], [])
        for i in range(args.samples):
            j2 = read_joint_deg(packet, port, SHOULDER_LIFT_ID, sl)
            j3 = read_joint_deg(packet, port, ELBOW_FLEX_ID, ef)
            j4 = read_joint_deg(packet, port, WRIST_FLEX_ID, wf) if wf else None
            y, z = arm_kinematics.forward(j2, j3)
            ys.append(y)
            zs.append(z)
            if j4 is not None:
                j4s.append(j4)
            if not args.json:
                w = f' wrist_flex={j4:+.1f}deg' if j4 is not None else ''
                print(f'  sample {i + 1}: shoulder_lift={j2:+.1f}deg elbow_flex={j3:+.1f}deg{w} ->  y={y:+.4f}  z={z:+.4f}')
            time.sleep(0.15)
        y = sum(ys) / len(ys)
        z = sum(zs) / len(zs)
        spread = max(zs) - min(zs)
        if spread > 0.01:
            if args.json:
                import json as _json
                print(_json.dumps({'ok': False, 'error': 'arm_moved', 'spread_mm': round(spread * 1000, 1)}), flush=True)
            else:
                print(f'\n  !! z varied by {spread * 1000:.0f} mm across samples — the arm was moving. Hold it still and run again.')
            return 1
        j4 = sum(j4s) / len(j4s) if j4s else None
        stops = []
        for jname, jsid in (('shoulder_pan', 1), ('shoulder_lift', SHOULDER_LIFT_ID), ('elbow_flex', ELBOW_FLEX_ID), ('wrist_flex', WRIST_FLEX_ID)):
            c = calib.get(jname)
            if not c:
                continue
            deg = read_joint_deg(packet, port, jsid, c)
            if deg is None:
                continue
            mid = (c['range_min'] + c['range_max']) / 2
            lo = (c['range_min'] - mid) * 360.0 / (RESOLUTION - 1)
            hi = (c['range_max'] - mid) * 360.0 / (RESOLUTION - 1)
            room = min(deg - lo, hi - deg)
            if room < 8:
                stops.append({'joint': jname, 'deg': round(deg, 1), 'room_deg': round(room, 1)})
        reach = math.hypot(y, z)
        cfg = teleop_config.load()
        cur = cfg.arm(args.arm).z[0]
        advice = []
        for st in stops:
            advice.append(f"{st['joint']} is {st['room_deg']:.1f} deg from its limit ({st['deg']:+.1f} deg) — the arm is jammed against a stop, so the gripper cannot be brought vertical. Put the tip CLOSER to the robot.")
        if reach > 0.235:
            advice.append(f'the wrist is {reach:.3f} m from the shoulder, near the {FULL_EXT:.3f} m limit — bring the contact point in to about 0.20 m')
        if args.json:
            import json as _json
            print(_json.dumps({'ok': True, 'arm': args.arm, 'y': round(y, 4), 'z': round(z, 4), 'spread_mm': round(spread * 1000, 1), 'current_z_min': cur, 'suggested_z_min': round(z, 3), 'radius': round(math.hypot(y, z), 4), 'wrist_flex_deg': None if j4 is None else round(j4, 1), 'reach': round(reach, 4), 'joint_stops': stops, 'advice': advice, 'urdf_gripper_len_m': URDF_GRIPPER_LEN_M}), flush=True)
            return 0
        print(f'\nWrist position with the gripper tip on the table ({args.arm} arm):')
        print(f'  y = {y:+.4f} m   z = {z:+.4f} m   (shoulder frame; negative z = below shoulder)')
        print(f'\nCurrent arms.{args.arm}.z[0] = {cur:+.3f}')
        print(f'Suggested                     = {z:+.3f}   (wrist height at table contact)')
        if j4 is not None:
            print(f'  wrist_flex at contact         = {j4:+.1f} deg   <- compare this between arms and between sessions')
        for a in advice:
            print(f'\n  !! {a}')
        print('\nThis is the WRIST height, not the table. Converting it to a table height needs')
        print("this robot's own wrist-to-tip length AND the gripper's tilt, neither of which this")
        print('single-pose mode can see. Run --pivot for a table height that does not depend on')
        print(f'either. (The upstream URDF says the gripper is {URDF_GRIPPER_LEN_M * 1000:.1f} mm, but ours was supplied by the host and may not')
        print(' be that part at all.)')
        print('\nThat bound lets the WRIST come down exactly to where it was just now — i.e. the')
        print('gripper tip at table level. It is a per-table number: re-run this after moving')
        print('the robot or the table. Apply it yourself, from the panel or the YAML — this')
        print('script deliberately does not write config.')
        return 0
    finally:
        port.closePort()
if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print('\naborted, nothing changed')
        sys.exit(130)
