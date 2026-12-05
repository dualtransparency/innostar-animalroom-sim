#!/usr/bin/env python3
"""AmazingHand dual-hand gesture demo (no ROS).

Canonical location: amazing_hand package.
  ros2 run amazing_hand amazing_hand_demo_both
  # or before install:
  python3 src/amazing_hand/amazing_hand/demo_both.py
"""

from __future__ import annotations

import argparse
import time

import numpy as np
from rustypot import Scs0009PyController

try:
    from amazing_hand.joint_map import (
        FINGER_IDS,
        JOINT_IDS,
        MIDDLE_POS_LEFT,
        MIDDLE_POS_RIGHT,
        mirror_left,
    )
except ImportError:  # running as loose script from package dir
    from joint_map import (  # type: ignore
        FINGER_IDS,
        JOINT_IDS,
        MIDDLE_POS_LEFT,
        MIDDLE_POS_RIGHT,
        mirror_left,
    )

MaxSpeed = 7
CloseSpeed = 3
BUS_DELAY = 0.003
BUS_RETRIES = 5

MiddlePos_1 = list(MIDDLE_POS_RIGHT)
MiddlePos_2 = list(MIDDLE_POS_LEFT)

c = None  # set in main()


def bus_call(fn, *args, **kwargs):
    """Retry bus writes; avoid killing the demo on a single timeout."""
    last = None
    for attempt in range(BUS_RETRIES):
        try:
            result = fn(*args, **kwargs)
            time.sleep(BUS_DELAY)
            return result
        except Exception as exc:  # noqa: BLE001
            last = exc
            time.sleep(0.01 * (attempt + 1))
    print(f"bus_call failed after {BUS_RETRIES} tries: {last}")
    return None


def enable_all(on=True):
    vals = [bool(on)] * len(JOINT_IDS)
    bus_call(c.sync_write_torque_enable, JOINT_IDS, vals)


def move_pair(id1, id2, angle1, angle2, speed, middle):
    pos1 = float(np.deg2rad(middle[0] + angle1))
    pos2 = float(np.deg2rad(middle[1] + angle2))
    bus_call(c.sync_write_goal_speed, [id1, id2], [float(speed), float(speed)])
    bus_call(c.sync_write_goal_position, [id1, id2], [pos1, pos2])


def move_finger(finger: str, angle1, angle2, speed, hand: int):
    id1, id2 = FINGER_IDS[finger][hand]
    off = {"index": 0, "middle": 2, "ring": 4, "thumb": 6}[finger]
    mp = MiddlePos_1 if hand == 1 else MiddlePos_2
    middle = mp[off : off + 2]
    if hand == 2:
        angle1, angle2 = mirror_left(angle1, angle2)
    move_pair(id1, id2, angle1, angle2, speed, middle)


def Move_Index(a1, a2, speed, hand):
    move_finger("index", a1, a2, speed, hand)


def Move_Middle(a1, a2, speed, hand):
    move_finger("middle", a1, a2, speed, hand)


def Move_Ring(a1, a2, speed, hand):
    move_finger("ring", a1, a2, speed, hand)


def Move_Thumb(a1, a2, speed, hand):
    move_finger("thumb", a1, a2, speed, hand)


def OpenHand():
    for f in ("index", "middle", "ring", "thumb"):
        move_finger(f, -35, 35, MaxSpeed, 1)
        move_finger(f, -35, 35, MaxSpeed, 2)


def CloseHand():
    for f in ("index", "middle", "ring"):
        move_finger(f, 90, -90, CloseSpeed, 1)
        move_finger(f, 90, -90, CloseSpeed, 2)
    move_finger("thumb", 90, -90, CloseSpeed + 4, 1)
    move_finger("thumb", 90, -90, CloseSpeed + 4, 2)


def OpenHand_Progressive():
    for f in ("index", "middle", "ring", "thumb"):
        move_finger(f, -35, 35, MaxSpeed - 2, 1)
        move_finger(f, -35, 35, MaxSpeed - 2, 2)
        time.sleep(0.2)


def SpreadHand():
    Move_Index(4, 90, MaxSpeed, 1)
    Move_Index(4, 90, MaxSpeed, 2)
    Move_Middle(-32, 32, MaxSpeed, 1)
    Move_Middle(-32, 32, MaxSpeed, 2)
    Move_Ring(-90, -4, MaxSpeed, 1)
    Move_Ring(-90, -4, MaxSpeed, 2)
    Move_Thumb(-90, -4, MaxSpeed, 1)
    Move_Thumb(-90, -4, MaxSpeed, 2)


def ClenchHand():
    Move_Index(-60, 0, MaxSpeed, 1)
    Move_Index(-60, 0, MaxSpeed, 2)
    Move_Middle(-35, 35, MaxSpeed, 1)
    Move_Middle(-35, 35, MaxSpeed, 2)
    Move_Ring(0, 70, MaxSpeed, 1)
    Move_Ring(0, 70, MaxSpeed, 2)
    Move_Thumb(-4, 90, MaxSpeed, 1)
    Move_Thumb(-4, 90, MaxSpeed, 2)


def Index_Pointing():
    Move_Index(-40, 40, MaxSpeed, 1)
    Move_Index(-40, 40, MaxSpeed, 2)
    for f in ("middle", "ring", "thumb"):
        move_finger(f, 90, -90, MaxSpeed, 1)
        move_finger(f, 90, -90, MaxSpeed, 2)


def Nonono():
    Index_Pointing()
    for _ in range(3):
        time.sleep(0.2)
        Move_Index(-10, 80, MaxSpeed, 1)
        Move_Index(-10, 80, MaxSpeed, 2)
        time.sleep(0.2)
        Move_Index(-80, 10, MaxSpeed, 1)
        Move_Index(-80, 10, MaxSpeed, 2)
    Move_Index(-35, 35, MaxSpeed, 1)
    Move_Index(-35, 35, MaxSpeed, 2)
    time.sleep(0.4)


def Perfect():
    Move_Index(55, -55, MaxSpeed - 3, 1)
    Move_Index(55, -55, MaxSpeed - 3, 2)
    Move_Middle(0, 0, MaxSpeed, 1)
    Move_Middle(0, 0, MaxSpeed, 2)
    Move_Ring(-20, 20, MaxSpeed, 1)
    Move_Ring(-20, 20, MaxSpeed, 2)
    Move_Thumb(85, 10, MaxSpeed, 1)
    Move_Thumb(85, 10, MaxSpeed, 2)


def Victory():
    Move_Index(-15, 65, MaxSpeed, 1)
    Move_Index(-15, 65, MaxSpeed, 2)
    Move_Middle(-65, 15, MaxSpeed, 1)
    Move_Middle(-65, 15, MaxSpeed, 2)
    Move_Ring(90, -90, MaxSpeed, 1)
    Move_Ring(90, -90, MaxSpeed, 2)
    Move_Thumb(90, -90, MaxSpeed, 1)
    Move_Thumb(90, -90, MaxSpeed, 2)


def Pinched():
    for f in ("index", "middle", "ring"):
        move_finger(f, 90, -90, MaxSpeed, 1)
        move_finger(f, 90, -90, MaxSpeed, 2)
    Move_Thumb(5, -75, MaxSpeed, 1)
    Move_Thumb(5, -75, MaxSpeed, 2)


def Scissors():
    Victory()
    for _ in range(3):
        time.sleep(0.2)
        Move_Index(-50, 20, MaxSpeed, 1)
        Move_Middle(-20, 50, MaxSpeed, 1)
        Move_Index(-50, 20, MaxSpeed, 2)
        Move_Middle(-20, 50, MaxSpeed, 2)
        time.sleep(0.2)
        Move_Index(-15, 65, MaxSpeed, 1)
        Move_Middle(-65, 15, MaxSpeed, 1)
        Move_Index(-15, 65, MaxSpeed, 2)
        Move_Middle(-65, 15, MaxSpeed, 2)


def Fuck():
    Move_Index(90, -90, MaxSpeed, 1)
    Move_Index(90, -90, MaxSpeed, 2)
    Move_Middle(-35, 35, MaxSpeed, 1)
    Move_Middle(-35, 35, MaxSpeed, 2)
    Move_Ring(90, -90, MaxSpeed, 1)
    Move_Ring(90, -90, MaxSpeed, 2)
    Move_Thumb(5, -75, MaxSpeed, 1)
    Move_Thumb(5, -75, MaxSpeed, 2)


def run_loop():
    enable_all(True)
    time.sleep(0.2)
    while True:
        OpenHand()
        time.sleep(0.5)
        CloseHand()
        time.sleep(4)
        OpenHand_Progressive()
        time.sleep(0.5)
        SpreadHand()
        time.sleep(0.6)
        ClenchHand()
        time.sleep(0.6)
        OpenHand()
        time.sleep(0.2)
        Index_Pointing()
        time.sleep(0.4)
        Nonono()
        time.sleep(0.5)
        OpenHand()
        time.sleep(0.3)
        Perfect()
        time.sleep(0.8)
        OpenHand()
        time.sleep(0.4)
        Victory()
        time.sleep(0.5)
        Scissors()
        time.sleep(0.5)
        OpenHand()
        time.sleep(0.4)
        Pinched()
        time.sleep(1.5)
        Fuck()
        time.sleep(0.8)


def main(args=None) -> None:
    global c
    parser = argparse.ArgumentParser(
        description="AmazingHand dual-hand demo (default: enable only, no motion loop)"
    )
    parser.add_argument(
        "--port",
        default="/dev/ttyACM0",
        help="Serial port (default /dev/ttyACM0)",
    )
    parser.add_argument("--baudrate", type=int, default=1000000)
    parser.add_argument("--timeout", type=float, default=0.5)
    parser.add_argument(
        "--loop",
        action="store_true",
        help="Run continuous gesture demo loop (otherwise only enable and idle)",
    )
    ns = parser.parse_args(args=args)

    c = Scs0009PyController(
        serial_port=ns.port,
        baudrate=ns.baudrate,
        timeout=ns.timeout,
    )
    print(f"AmazingHand demo on {ns.port} @ {ns.baudrate}")
    if ns.loop:
        print("Starting gesture loop (--loop). Ctrl+C to stop.")
        run_loop()
    else:
        enable_all(True)
        print("Torque enabled, idle (no motion). Pass --loop to run gestures.")
        try:
            while True:
                time.sleep(1.0)
        except KeyboardInterrupt:
            print("exit")
            enable_all(False)


if __name__ == "__main__":
    main()
