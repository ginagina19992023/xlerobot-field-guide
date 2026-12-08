#!/usr/bin/env python3
"""From a recording log, how many frames were clamped by the workspace envelope, where, and where to place the object so they are not.

Usage:
    python clamp_report.py
    python clamp_report.py --log <record.log>
    python clamp_report.py --envelope

Adapt before use:
    - Looks for logs named /tmp/robot_job_record-*.log (our dashboard's naming) and parses our clamp log lines.
"""
from __future__ import annotations
import argparse
import collections
import glob
import math
import os
import re
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
GRIPPER_LEN = 0.159
CLAMP_BUDGET = 0.1
CLAMP_RE = re.compile('\\[(left|right)\\] workspace clamp(?: -- ([A-Z ]+))?: \\(([-+0-9.]+),([-+0-9.]+)\\) -> \\(([-+0-9.]+),([-+0-9.]+)\\)(?:.*?\\[(\\d+)% of frames clamped)?')

def newest_log() -> str | None:
    logs = sorted(glob.glob('/tmp/robot_job_record-*.log'), key=os.path.getmtime)
    return logs[-1] if logs else None

def envelope():
    import teleop_config
    c = teleop_config.load()
    out = {}
    for side in ('left', 'right'):
        a = c.arm(side)
        out[side] = {'y': tuple(a.y), 'z': tuple(a.z), 'reach': a.max_reach_m, 'table_z_wrist': a.z[0], 'table': a.z[0] - GRIPPER_LEN}
    return (out, c)

def report_envelope() -> None:
    env, c = envelope()
    print('\nREACHABLE BAND (origin = shoulder pivot; y = forward, z = wrist height)')
    for side, e in env.items():
        print(f"\n  {side.upper()}  reach<= {e['reach']:.3f} m   y {e['y'][0]:.3f}..{e['y'][1]:.3f}   z {e['z'][0]:+.3f}..{e['z'][1]:+.3f}")
        print(f"    table surface at z {e['table']:+.3f} (wrist z {e['table_z_wrist']:+.3f} puts the gripper TIP on it)")
        print(f"    {'tip above table':>16} {'wrist z':>9} {'max forward y':>15}")
        for tip_mm in (0, 25, 50, 100, 150):
            zw = e['table_z_wrist'] + tip_mm / 1000.0
            if zw > e['z'][1]:
                continue
            inner = e['reach'] ** 2 - zw ** 2
            ymax = math.sqrt(inner) if inner > 0 else 0.0
            ymax = min(ymax, e['y'][1])
            flag = '  <- unreachable' if ymax <= e['y'][0] else ''
            print(f'    {tip_mm:>13} mm {zw:>+9.3f} {ymax:>15.3f}{flag}')
    e = env['right']
    zw = e['table_z_wrist'] + 0.02
    ymax = math.sqrt(max(e['reach'] ** 2 - zw ** 2, 0.0))
    lo, hi = (e['y'][0] + 0.03, ymax - 0.03)
    print(f'\n  SWEET SPOT: place the object about {(lo + hi) / 2:.2f} m ({(lo + hi) * 50:.0f} cm) forward of the SHOULDER PIVOT')
    print(f'    usable forward band with 30 mm margin on each limit: {lo:.3f} .. {hi:.3f} m')
    print(f'    home pose sits at y={c.home_pose[1]:.3f}, z={c.home_pose[2]:.3f} -- the middle of the envelope, so home is a good place to aim for')
    print('    closer than that hits the y floor; further hits the reach arc; pressing down hits the table.')

def report_log(path: str) -> int:
    kinds = collections.Counter()
    arms = collections.Counter()
    pct_seen: list[int] = []
    radii: list[float] = []
    with open(path, errors='replace') as fh:
        for line in fh:
            m = CLAMP_RE.search(line)
            if not m:
                continue
            arm, tag, y0, z0, y1, z1 = (m.group(1), m.group(2), *map(float, m.groups()[2:6]))
            arms[arm] += 1
            r0 = math.hypot(y0, z0)
            radii.append(r0)
            if tag:
                kind = tag.strip().title()
            elif abs(y1 - 0.05) < 1e-06 and abs(z1 - z0) < 1e-09:
                kind = 'Forward floor (y<0.05) -- too close to the body'
            elif r0 - math.hypot(y1, z1) > 0.0001:
                kind = 'Reach arc -- too far out'
            else:
                kind = 'Other'
            kinds[kind] += 1
            if m.group(7):
                pct_seen.append(int(m.group(7)))
    print(f'\nCLAMP REPORT  {os.path.basename(path)}')
    if not arms:
        print('  no workspace clamp events -- nothing was pushing a limit')
        return 0
    print(f"  {sum(arms.values())} clamp events   left {arms['left']}  right {arms['right']}")
    for kind, n in kinds.most_common():
        print(f'    {n:>4}  {kind}')
    if radii:
        over = [r for r in radii if r > 0.235]
        print(f'  requested radius: {min(radii):.3f}..{max(radii):.3f} m ({len(over)} beyond the 0.235 arc)')
    if pct_seen:
        settled = pct_seen[-1]
        verdict = 'OK' if settled < CLAMP_BUDGET * 100 else 'OVER BUDGET'
        print(f'\n  clamp rate: {settled}% settled   (early peak {max(pct_seen)}% is one clamp out of one frame, ignore it)')
        print(f'  budget {CLAMP_BUDGET:.0%}  ->  {verdict}')
        return 0 if settled < CLAMP_BUDGET * 100 else 1
    print('\n  no running percentage found in the log')
    return 0

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--log', help='a robot_job_record-*.log (default: the newest)')
    ap.add_argument('--envelope', action='store_true', help='only print the reachable band')
    a = ap.parse_args()
    if a.envelope:
        report_envelope()
        return 0
    path = a.log or newest_log()
    if not path:
        print('no recording log found under /tmp/robot_job_record-*.log', file=sys.stderr)
        report_envelope()
        return 1
    rc = report_log(path)
    report_envelope()
    return rc
if __name__ == '__main__':
    raise SystemExit(main())
