#!/usr/bin/env python3
"""The first movement: slowly 10 degrees left and right, then the body 5 degrees up and down.   python3 small_move.py

It asks before moving. Ctrl-C stops it where it is and switches the motors off.
"""
import socket
import time

import calibration
from calibration import NAMES
from dxl_bus2 import open_bus
from motors import BOW, IDS, TICKS_PER_DEG, TURN, Motors, catch_stop_signals, finish_first, stop_alarms

SPEED = 20                      # about 14 degrees a second
ACCEL = {TURN: 5, BOW: 5}       # about 43 degrees per second, per second
STEP = {TURN: 10, BOW: 5}
CLOSE_DEG = 2                   # arrived = this close
LATE_S = 4                      # extra time before we say it's stuck
OUTSIDE_DEG = 12                # further outside the measured range than this: the calibration is wrong


class Stuck(Exception):
    pass


def plan(joints, here):
    """[(motor, degrees)], all inside the limits. Raises SystemExit if KIP is somewhere it can't be."""
    steps = []
    for i in IDS:
        j, step, now = joints[i], STEP[i], joints[i].degrees(here[i])
        if not j.low_deg - OUTSIDE_DEG <= now <= j.high_deg + OUTSIDE_DEG:
            raise SystemExit(f"{NAMES[i]} is at {now:+.0f} degrees, outside the measured {j.low_deg:+.0f} to "
                             f"{j.high_deg:+.0f}. Turn KIP to its front, or run measure_limits.py again.")
        middle = max(j.low_deg + step, min(j.high_deg - step, now))
        steps += [(i, middle), (i, middle + step), (i, middle - step), (i, middle)]
    return steps


def go(motors, joints, sid, deg):
    """Move one motor and wait until it's there. Raises Stuck if it doesn't arrive or reports an alarm."""
    goal = joints[sid].ticks(deg)
    now = motors.positions()[sid]
    motors.send({sid: goal})
    end = time.monotonic() + abs(goal - now) / TICKS_PER_DEG / 14 + LATE_S
    while True:
        now = motors.positions()[sid]
        if alarms := stop_alarms(motors.bus):
            raise Stuck(alarms)
        if abs(now - goal) <= CLOSE_DEG * TICKS_PER_DEG:
            break
        if time.monotonic() > end:
            raise Stuck(f"{NAMES[sid]} should be at {deg:+.1f} degrees but is at {joints[sid].degrees(now):+.1f}")
        time.sleep(0.05)
    print(f"  {NAMES[sid]} {deg:+.1f} degrees: arrived at {joints[sid].degrees(now):+.1f}", flush=True)
    time.sleep(0.4)


def stop(motors):
    """Hold still, then switch both motors off. True = confirmed off."""
    with finish_first():
        try:
            motors.send(motors.positions())
            time.sleep(0.3)
        except (IOError, ValueError):
            pass
        off = motors.torque_off()
        print("Motors off (verified)." if off else "COULD NOT CONFIRM THE MOTORS ARE OFF: unplug the 12 V supply.", flush=True)
    return off


def main(ask=input):
    joints = calibration.load(socket.gethostname())
    with open_bus() as bus:
        motors = Motors(bus)
        _, why = motors.health()
        if why:
            print(f"Not moving: {why}")
            return 1
        here = motors.positions()
        joints = calibration.apply(motors, joints, here)
        plan(joints, here)
        print("KIP will turn about 10 degrees each way, then raise and lower its body about 5 degrees, slowly.\n"
              "Stand clear, keep the cable loose, and keep a hand near the 12 V plug. Ctrl-C stops it.")
        if ask("Type move to start: ").strip().lower() != "move":
            print("Nothing moved.")
            return 0
        catch_stop_signals()
        here = motors.positions()                       # it may have been turned while we asked
        joints = calibration.apply(motors, joints, here)
        steps = plan(joints, here)
        try:
            motors.torque_on(SPEED, ACCEL)
            for sid, deg in steps:
                go(motors, joints, sid, deg)
        except (Stuck, IOError) as err:
            print(f"STOPPED: {err}", flush=True)
            return 1
        finally:
            stop(motors)
    print("\nDONE: both motors moved as asked.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nStopped by you.")
