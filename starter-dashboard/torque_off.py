#!/usr/bin/env python3
"""Emergency stop helper: broadcast Torque_Enable = 0 on every servo bus.

    python torque_off.py              # all /dev/ttyACM* and /dev/ttyUSB* ports
    python torque_off.py /dev/ttyACM0 # one port

Sends one Feetech (STS/SCS protocol 0) WRITE packet to the broadcast ID 254, setting
register 40 (Torque_Enable) to 0, three times per port at 1 Mbaud. Broadcast packets get no
reply, so this cannot confirm that a servo obeyed: after an e-stop, run a read-only check
before you trust the robot again. Arms go limp: hold or support them first.

Needs pyserial (it comes with LeRobot's feetech extra). Written for the starter dashboard;
check it on your own robot with the arms supported before you rely on it.
"""
from __future__ import annotations

import glob
import sys
import time

BROADCAST_ID = 0xFE
INST_WRITE = 0x03
ADDR_TORQUE_ENABLE = 40
BAUD = 1_000_000


def packet(servo_id: int, address: int, value: int) -> bytes:
    params = [address, value]
    length = len(params) + 2
    body = [servo_id, length, INST_WRITE, *params]
    checksum = (~sum(body)) & 0xFF
    return bytes([0xFF, 0xFF, *body, checksum])


def main(argv: list[str]) -> int:
    try:
        import serial
    except ImportError:
        print("pyserial is not installed in this Python; run it from your LeRobot environment")
        return 2
    ports = argv or sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if not ports:
        print("no serial ports found")
        return 1
    pkt = packet(BROADCAST_ID, ADDR_TORQUE_ENABLE, 0)
    failed = 0
    for port in ports:
        try:
            with serial.Serial(port, BAUD, timeout=0.05) as s:
                for _ in range(3):
                    s.write(pkt)
                    s.flush()
                    time.sleep(0.02)
            print(f"{port}: torque-off sent")
        except (OSError, serial.SerialException) as e:
            failed += 1
            print(f"{port}: FAILED ({e})")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
