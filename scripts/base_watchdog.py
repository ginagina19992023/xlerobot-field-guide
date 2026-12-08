#!/usr/bin/env python3
"""Separate process that zeroes the wheels when the teleop process dies without cleaning up.

Usage:
    setsid python base_watchdog.py > /tmp/base_watchdog.log 2>&1 &
    python base_watchdog.py --once   # stop the wheels now

Adapt before use:
    - Watches for a process named vr_teleop and its heartbeat file. Point it at your own teleop process.
"""
import argparse
import os
import signal
import sys
import time
LEROBOT_PYTHON = os.path.expanduser('~/miniconda3/envs/lerobot/bin/python')
try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:
    if sys.executable != LEROBOT_PYTHON and os.path.isfile(LEROBOT_PYTHON):
        os.execv(LEROBOT_PYTHON, [LEROBOT_PYTHON, os.path.abspath(__file__), *sys.argv[1:]])
    sys.exit('scservo_sdk not found. Is the lerobot env installed?')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bus_guard
WHEEL_IDS = (7, 8, 9)
WHEEL_BUS_PROBE_ID = 9
BAUD_RATE = 1000000
ADDR_TORQUE_ENABLE = (40, 1)
ADDR_GOAL_SPEED = (46, 2)
ADDR_PRESENT_SPEED = (58, 2)
POLL_S = 0.25
HEARTBEAT_PATH = '/tmp/vr_teleop.heartbeat'
HUNG_AFTER_S = 10.0
KILL_GRACE_S = 5.0
RETRY_SWEEP_S = 5.0
MAX_SWEEP_RETRIES = 12

def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)

def decode_speed(raw):
    magnitude = raw & 32767
    return -magnitude if raw & 32768 else magnitude

def _stop_one(packet, port, sid):
    for _ in range(3):
        packet.write2ByteTxRx(port, sid, ADDR_GOAL_SPEED[0], 0)
        packet.write1ByteTxRx(port, sid, ADDR_TORQUE_ENABLE[0], 0)
        goal, comm_g, _ = packet.read2ByteTxRx(port, sid, ADDR_GOAL_SPEED[0])
        torque, comm_t, _ = packet.read1ByteTxRx(port, sid, ADDR_TORQUE_ENABLE[0])
        if comm_g == COMM_SUCCESS and comm_t == COMM_SUCCESS and (goal == 0) and (torque == 0):
            speed, comm_s, _ = packet.read2ByteTxRx(port, sid, ADDR_PRESENT_SPEED[0])
            coasting = comm_s == COMM_SUCCESS and abs(decode_speed(speed)) > 20
            log(f'    ID {sid}: Goal_Speed=0, Torque_Enable=0 verified' + (' (still coasting)' if coasting else ''))
            return True
    log(f'    ID {sid}: could NOT verify stop after 3 attempts')
    return False

def stop_wheels(reason):
    log(f'stopping wheels: {reason}')
    held = bus_guard.port_holders()
    for device, users in sorted(held.items()):
        names = ', '.join((f'pid {pid} ({cmd[:60]})' for pid, cmd in users))
        log(f"  {device}: skipped, held by {names} — that program's own cleanup owns the bus")
    candidates = [d for d in bus_guard.serial_devices() if d not in held]
    if not candidates:
        log('  no free serial device to check')
        return False
    for device in candidates:
        if bus_guard.teleop_pids():
            log('  a new vr_teleop appeared — leaving the bus to its dead-man switch')
            return True
        port = PortHandler(device)
        if not port.openPort():
            log(f'  {device}: cannot open')
            continue
        try:
            port.setBaudRate(BAUD_RATE)
            packet = PacketHandler(0)
            if packet.ping(port, WHEEL_BUS_PROBE_ID)[1] != COMM_SUCCESS:
                continue
            log(f'  wheel bus is {device}')
            all_stopped = True
            for sid in WHEEL_IDS:
                all_stopped &= _stop_one(packet, port, sid)
            return all_stopped
        finally:
            port.closePort()
    log('  no free bus answered on ID 9 — wheels unreachable (unpowered, unplugged, or held)')
    return False

def _kill(pid, sig):
    try:
        os.kill(pid, sig)
    except ProcessLookupError:
        pass

def watch(no_kill):
    log(f'watching for vr_teleop every {POLL_S}s; no serial port is held while it lives')
    guarded = None
    hb_prev = None
    hb_live = False
    hb_fresh_t = 0.0
    termed_t = None
    retries = 0
    next_retry = 0.0
    if not bus_guard.teleop_pids():
        stop_wheels('startup with no vr_teleop running — clearing anything a dead run left')
    while True:
        now = time.time()
        pids = bus_guard.teleop_pids()
        if pids:
            pid = pids[0]
            if guarded != pid:
                extra = f' (and {len(pids) - 1} more?! hang-kill disabled)' if len(pids) > 1 else ''
                log(f'guarding vr_teleop pid {pid}{extra}')
                guarded, hb_prev, hb_live, termed_t = (pid, None, False, None)
                hb_fresh_t = now
            retries = 0
            try:
                mtime = os.path.getmtime(HEARTBEAT_PATH)
            except OSError:
                mtime = None
            if mtime is not None and mtime != hb_prev:
                if hb_prev is not None:
                    hb_live = True
                hb_prev = mtime
                hb_fresh_t = now
            hung = hb_live and now - hb_fresh_t > HUNG_AFTER_S
            if hung and (not no_kill) and (len(pids) == 1):
                if termed_t is None:
                    log(f'pid {pid} is alive but its heartbeat went stale {now - hb_fresh_t:.0f}s ago — the control loop (and its dead-man switch) is hung. SIGTERM, so its cleanup can still run.')
                    _kill(pid, signal.SIGTERM)
                    termed_t = now
                elif now - termed_t > KILL_GRACE_S:
                    log(f'pid {pid} survived SIGTERM for {KILL_GRACE_S:.0f}s — SIGKILL')
                    _kill(pid, signal.SIGKILL)
                    termed_t = now
        elif guarded is not None:
            ok = stop_wheels(f'vr_teleop pid {guarded} is gone')
            guarded = None
            retries = 0 if ok else MAX_SWEEP_RETRIES
            next_retry = now + RETRY_SWEEP_S
        elif retries > 0 and now >= next_retry:
            ok = stop_wheels(f'retrying ({retries} attempts left)')
            retries = 0 if ok else retries - 1
            next_retry = now + RETRY_SWEEP_S
            if retries == 0 and (not ok):
                log('GIVING UP on this incident — the wheels could not be reached. If the base is moving, CUT ITS POWER. Still watching for the next run.')
        time.sleep(POLL_S)

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--once', action='store_true', help='stop the wheels now (if no teleop is alive and the bus is free), then exit')
    ap.add_argument('--no-kill', action='store_true', help='never kill a hung vr_teleop; act only after it exits on its own')
    args = ap.parse_args()
    if args.once:
        if bus_guard.teleop_pids():
            log('vr_teleop is running — its own dead-man switch owns the wheels. Nothing to do.')
            return 1
        return 0 if stop_wheels('--once') else 1
    try:
        watch(args.no_kill)
    except KeyboardInterrupt:
        log('watchdog stopped. NOTE: nothing is guarding the wheels now.')
    return 0
if __name__ == '__main__':
    sys.exit(main())
