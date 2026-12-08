#!/usr/bin/env python3
"""Library and CLI that refuses to open a serial bus another process already holds, and names that process.

Usage:
    python bus_guard.py   # who holds which port; exit 1 if anything is held
    from bus_guard import require_free_buses
require_free_buses(["/dev/ttyACM0"], who="my_script")

Adapt before use:
    - Linux only (/proc).
"""
from __future__ import annotations
import os
import sys
from pathlib import Path

def bus_holders(dev: str) -> list[tuple[int, str]]:
    try:
        target = os.path.realpath(dev)
    except OSError:
        return []
    me = os.getpid()
    out: list[tuple[int, str]] = []
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():
            continue
        pid = int(p.name)
        if pid == me:
            continue
        fd_dir = p / 'fd'
        try:
            fds = list(fd_dir.iterdir())
        except (PermissionError, FileNotFoundError, ProcessLookupError):
            continue
        for fd in fds:
            try:
                if os.path.realpath(fd) == target:
                    try:
                        cmd = (p / 'cmdline').read_bytes().replace(b'\x00', b' ').decode().strip()
                    except OSError:
                        cmd = '?'
                    out.append((pid, cmd or '?'))
                    break
            except OSError:
                continue
    return out
COOPERATIVE = ('xle_dashboard.py',)
EXCLUSIVE = ('lerobot.record', 'vr_teleop.py', 'check_arms.py', 'safe_replay.py', 'measure_table.py')

def _classify(cmd: str) -> str:
    if any((pat in cmd for pat in EXCLUSIVE)):
        return 'exclusive'
    if any((pat in cmd for pat in COOPERATIVE)):
        return 'cooperative'
    return 'unknown'

def require_free_buses(devs, who: str='this program', force: bool=False) -> None:
    held: dict[str, list[tuple[int, str]]] = {}
    coop: dict[str, list[tuple[int, str]]] = {}
    for dev in devs:
        if not dev:
            continue
        for pid, cmd in bus_holders(dev):
            (coop if _classify(cmd) == 'cooperative' else held).setdefault(dev, []).append((pid, cmd))
    if coop and (not held):
        who_list = ', '.join(sorted({c.split('/')[-1][:40] for v in coop.values() for _, c in v}))
        print(f'  bus held by {who_list}, which yields on request -- proceeding', file=sys.stderr)
    if not held:
        return
    print('', file=sys.stderr)
    print('=' * 78, file=sys.stderr)
    print(f'  SERIAL BUS ALREADY IN USE -- {who} refuses to start', file=sys.stderr)
    print('=' * 78, file=sys.stderr)
    for dev, holders in held.items():
        for pid, cmd in holders:
            print(f'  {dev}  held by PID {pid}', file=sys.stderr)
            print(f'      {cmd[:110]}', file=sys.stderr)
    print('', file=sys.stderr)
    print('  Two programs on one bus can kill a recording mid-episode and drop', file=sys.stderr)
    print('  both arms onto the table. If that other process is a recording, WAIT for it.', file=sys.stderr)
    print('', file=sys.stderr)
    if force:
        print('  --force given: proceeding anyway. You own this decision.', file=sys.stderr)
        return
    print('  Override with --force only if you are certain the holder is stale.', file=sys.stderr)
    sys.exit(2)

def serial_devices() -> list[str]:
    import glob as _glob
    return sorted(_glob.glob('/dev/ttyACM*'))

def port_holders(devices=None) -> dict:
    out = {}
    for dev in devices if devices is not None else serial_devices():
        users = bus_holders(dev)
        if users:
            out[dev] = users
    return out

def teleop_pids() -> list[int]:
    pids = []
    me = os.getpid()
    try:
        for proc in Path('/proc').iterdir():
            if not proc.name.isdigit() or int(proc.name) == me:
                continue
            try:
                cmd = (proc / 'cmdline').read_bytes().decode(errors='replace').replace('\x00', ' ')
            except OSError:
                continue
            if 'vr_teleop.py' in cmd and ' -c ' not in cmd:
                pids.append(int(proc.name))
    except OSError:
        pass
    return pids

def require_free(what: str='this script', force: bool=False) -> None:
    require_free_buses(serial_devices(), who=what, force=force)

def main() -> int:
    devs = sys.argv[1:] or sorted((str(p) for p in Path('/dev').glob('ttyACM*')))
    if not devs:
        print('  no /dev/ttyACM* present')
        return 0
    busy = 0
    for dev in devs:
        holders = bus_holders(dev)
        if holders:
            busy += 1
            for pid, cmd in holders:
                print(f'  BUSY  {dev}  PID {pid}  {cmd[:90]}')
        else:
            print(f'  free  {dev}')
    return 1 if busy else 0
if __name__ == '__main__':
    sys.exit(main())
