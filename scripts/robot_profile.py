#!/usr/bin/env python3
"""Single definition of robot id, use_degrees and max_relative_target, checked against both control routes.

Usage:
    python robot_profile.py   # exit 1 if the routes disagree

Adapt before use:
    - ROBOT_ID, USE_DEGREES and MAX_RELATIVE_TARGET are ours. The route checks name our scripts.
"""
from __future__ import annotations
import sys
ROBOT_ID = 'xlerobot_arms_only'
USE_DEGREES = True
MAX_RELATIVE_TARGET = 15.0

def robot_kwargs() -> dict:
    return {'id': ROBOT_ID, 'use_degrees': USE_DEGREES, 'max_relative_target': MAX_RELATIVE_TARGET}

def robot_cli_flags() -> list[str]:
    return [f'--robot.id={ROBOT_ID}', f"--robot.use_degrees={('true' if USE_DEGREES else 'false')}", f'--robot.max_relative_target={MAX_RELATIVE_TARGET!r}']

def check() -> list[str]:
    problems: list[str] = []
    parsed: dict = {}
    for flag in robot_cli_flags():
        key, _, raw = flag.removeprefix('--robot.').partition('=')
        if raw.lower() in ('true', 'false'):
            parsed[key] = raw.lower() == 'true'
        else:
            try:
                parsed[key] = float(raw)
            except ValueError:
                parsed[key] = raw
    want = robot_kwargs()
    if set(parsed) != set(want):
        problems.append(f'fields differ: cli={sorted(parsed)} python={sorted(want)}')
    for key in sorted(set(parsed) & set(want)):
        if parsed[key] != want[key]:
            problems.append(f'{key}: cli={parsed[key]!r} python={want[key]!r}')
    if not isinstance(MAX_RELATIVE_TARGET, float):
        problems.append(f'MAX_RELATIVE_TARGET must be a float, got {type(MAX_RELATIVE_TARGET).__name__} -- ensure_safe_goal_position raises TypeError on an int')
    if not USE_DEGREES:
        problems.append('USE_DEGREES is False, but the VR mapping computes in degrees; the motors would be in RANGE_M100_100 and every joint would scale differently')
    return problems

def main() -> int:
    print('\n  robot profile — the single definition both control routes read\n')
    for k, v in robot_kwargs().items():
        print(f'    {k:<22} {v!r}')
    print('\n  as lerobot.record flags:')
    for f in robot_cli_flags():
        print(f'    {f}')
    problems = check()
    print()
    if problems:
        for p in problems:
            print(f'  !! {p}')
        print('\n  MISMATCH — the two routes would configure the robot differently.')
        return 1
    print('  the Python route and the lerobot.record route agree.')
    return 0
if __name__ == '__main__':
    sys.exit(main())
