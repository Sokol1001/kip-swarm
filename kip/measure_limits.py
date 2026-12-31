#!/usr/bin/env python3
"""Measure how far this KIP can go. YOU move it by hand; the motors stay off.   python3 measure_limits.py

Three steps: put it in its normal pose, move the body through everything it can do, turn it both ways. It works out
by itself which end is which. The limits stay inside the places you really reached, so a careless measurement only makes them smaller.

Writes calibration.json, and every reading to measure_log.txt. It changes a motor's own setting only if the range
crosses that motor's zero point, and only after you type yes.
If it can't tell which end of the body is which, it asks you to show it the forward one.
  --body A B   the body's two ends are already known (motor numbers), so skip that step
  --last       use the readings of the last measurement again, and only show the forward end
"""
import argparse
import ast
import select
import socket
import sys
import time
from pathlib import Path

import calibration
from calibration import NAMES, Joint
from dxl_bus2 import open_bus
from motors import BOW, IDS, MULTI_TURN, TICKS_PER_DEG, TURN, Motors

LOG = Path(__file__).with_name("measure_log.txt")
BOW_MARGIN, TURN_MARGIN = 5, 10         # soft limits stay this many degrees inside what was reached
TURN_MAX = 150                          # and never turn further than this
MIN_TURN, MIN_BODY = 20, 60             # less than this means the step was skipped or cut short
READ_GAP_S = 0.03
SHOW_S = 0.5


class Follow:
    """Follows a motor through its 4095 -> 0 jump, so positions keep counting, and remembers the furthest ends."""
    def __init__(self, raw):
        self.raw = self.position = self.low = self.high = raw

    def update(self, raw):
        self.position += (raw - self.raw + 2048) % 4096 - 2048
        self.raw = raw
        self.low, self.high = min(self.low, self.position), max(self.high, self.position)
        return self.position


def enter_pressed():
    if select.select([sys.stdin], [], [], 0)[0]:
        if not sys.stdin.readline():
            raise KeyboardInterrupt
        return True
    return False


def follow_until_enter(motors, follow, watch, zero, pressed):
    """Read all the time until Enter. watch: the motor whose reach is shown, None = none."""
    show_at = 0
    while not pressed():
        for i, raw in motors.positions().items():
            follow[i].update(raw)
        if watch and time.monotonic() >= show_at:
            show_at = time.monotonic() + SHOW_S
            f = follow[watch]
            print(f"\r     reached so far: {(f.high - zero) / TICKS_PER_DEG:3.0f} degrees one way, "
                  f"{(zero - f.low) / TICKS_PER_DEG:3.0f} the other   ", end="", flush=True)
        time.sleep(READ_GAP_S)


def record(motors, body=None, pressed=enter_pressed):
    """{motor: (zero, lowest, highest)}, from the person moving KIP by hand."""
    follow = {i: Follow(p) for i, p in motors.positions().items()}
    steps = 2 if body else 3
    print(f"\n1/{steps}  Put KIP in its NORMAL POSE: turned to its front with the cable loose, the body leaning\n"
          "     back a little and the face level. Then press Enter.")
    follow_until_enter(motors, follow, None, None, pressed)
    zero = {i: follow[i].position for i in IDS}
    for i in IDS:
        follow[i].low = follow[i].high = zero[i]
    if not body:
        print(f"\n2/{steps}  Move the BODY slowly through everything it can do: all the way one way until it stops, then "
              "all\n     the way the other way. The order doesn't matter. Then press Enter.")
        follow_until_enter(motors, follow, BOW, zero[BOW], pressed)
        body = follow[BOW].low, follow[BOW].high
        print()
    print(f"\n{steps}/{steps}  TURN KIP slowly to one side until the cable just starts to pull (at most half a turn), then "
          "back\n     through the front and to the other side. Then press Enter.")
    follow[TURN].low = follow[TURN].high = follow[TURN].position
    follow_until_enter(motors, follow, TURN, zero[TURN], pressed)
    print()
    return {TURN: (zero[TURN], follow[TURN].low, follow[TURN].high), BOW: (zero[BOW], min(body), max(body))}


class WhichEnd(ValueError):
    """The readings are fine, but don't say which end of the body is the low one."""


def work_out(seen, forward_pose=None):
    """The two Joints. Raises ValueError, in words for the person, if the readings can't be used.
    forward_pose: where the body motor is with the body tipped fully forward, if the person showed it."""
    zero, low, high = seen[TURN]
    left, right = ((x / TICKS_PER_DEG) - TURN_MARGIN for x in (high - zero, zero - low))
    if min(left, right) < MIN_TURN:
        raise ValueError(f"KIP turned only {max(0, min(left, right) + TURN_MARGIN):.0f} degrees to one side")
    turn = Joint(zero, 1, -round(min(TURN_MAX, right), 1), round(min(TURN_MAX, left), 1))   # left = higher on every KIP
    zero, low, high = seen[BOW]
    # Standing normally, KIP is just above its low end: folding down is the short way, up and forward the long way.
    up, down = (high - zero) / TICKS_PER_DEG, (zero - low) / TICKS_PER_DEG
    total = up + down
    if total - 2 * BOW_MARGIN < MIN_BODY:
        raise ValueError(f"the body moved only {total:.0f} degrees in all")
    if forward_pose is not None:
        forward_pose += 4096 * round(((low + high) / 2 - forward_pose) / 4096)          # counted in the same turn
        from_low, from_high = abs(forward_pose - low) / TICKS_PER_DEG, abs(forward_pose - high) / TICKS_PER_DEG
        if min(from_low, from_high) > total / 4:
            raise ValueError(f"the forward pose is {from_low:.0f} degrees from one end and {from_high:.0f} from the other, "
                             "so it isn't clearly at either end")
        low_is_low = from_high < from_low
    elif max(up, down) < 1.5 * min(up, down):
        raise WhichEnd(f"the body went about as far both ways ({up:.0f} and {down:.0f} degrees)")
    else:
        low_is_low = down < up
    end, sign = (low, 1) if low_is_low else (high, -1)
    bow = Joint(end, sign, BOW_MARGIN, round(total - BOW_MARGIN, 1))
    return {TURN: turn.near(2048), BOW: bow.near(2048)}


def last_readings(robot):
    """What record() returned the last time, from the log."""
    if not LOG.exists():
        raise SystemExit("There is no earlier measurement on this robot: run measure_limits.py without --last.")
    name, readings = LOG.read_text().splitlines()[-1].split(" ", 3)[2:]
    if name != robot:
        raise SystemExit(f"The last measurement is of {name}, not {robot}.")
    readings = ast.literal_eval(readings)
    return {i: tuple(readings[NAMES[i]][k] for k in ("zero", "lowest", "highest")) for i in IDS}


def show_forward_end(motors, ask):
    """Where the body motor is when the person has tipped the body fully forward."""
    ask("\nOne more pose: tip the BODY FORWARD, the way the face points, as far as it goes. Then press Enter. ")
    return motors.positions()[BOW]


def allow_range(motors, joints, ask=input):
    """Make sure each motor can reach its whole range. True = yes."""
    for i in IDS:
        stored, (low, high) = motors.stored[i], joints[i].range()
        if stored == MULTI_TURN or stored[0] <= low and high <= stored[1]:
            continue
        print(f"\nThe {NAMES[i]} motor is set to {stored[0]}..{stored[1]}, but this KIP needs {low}..{high}.")
        new = (0, 4095) if joints[i].fits_single_turn() else MULTI_TURN
        kind = "its full single-turn range" if new != MULTI_TURN else "multi-turn mode, as on kip1"
        if ask(f"Store {kind} in the motor? It won't move. Type yes: ").strip().lower() != "yes":
            return False
        motors.write(i, "torque_enable", 0)
        for name, value in zip(("cw_limit", "ccw_limit"), new):
            motors.write(i, name, value)
        motors.stored[i] = new
    return True


def main(argv=None, pressed=enter_pressed, ask=input):
    p = argparse.ArgumentParser()
    p.add_argument("--body", type=int, nargs=2, metavar=("A", "B"))
    p.add_argument("--last", action="store_true")
    args = p.parse_args(argv)
    robot = socket.gethostname()
    print(f"Measuring {robot}. The motors stay off and you do the moving. Ctrl-C stops without saving.")
    with open_bus() as bus:
        motors = Motors(bus)
        if any(motors.read(i, "torque_enable") for i in IDS):
            print("A motor is switched on, so don't move KIP by hand. Turn its 12 V supply off and on, then try again.")
            return 1
        seen = last_readings(robot) if args.last else record(motors, args.body, pressed)
        readings = {NAMES[i]: dict(zip(("zero", "lowest", "highest"), seen[i])) for i in IDS}
        print("Readings:", readings)
        if not args.last:
            with LOG.open("a") as f:
                f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {robot} {readings}\n")
        try:
            try:
                joints = work_out(seen, show_forward_end(motors, ask) if args.last else None)
            except WhichEnd:
                joints = work_out(seen, show_forward_end(motors, ask))
        except ValueError as err:
            print(f"\nNOT SAVED: {err}.\nThe readings are kept. Send this text to Claude; there's no need to repeat it yet.")
            return 1
        if not allow_range(motors, joints, ask):
            print("NOT SAVED.")
            return 1
    t, b = joints[TURN], joints[BOW]
    print(f"Limits: turn {t.high_deg:.0f} left and {-t.low_deg:.0f} right, body {b.low_deg:.0f} to "
          f"{b.high_deg:.0f} up from its low end (degrees)")
    calibration.save(joints, robot, readings)
    print("\nSAVED to calibration.json. Now turn KIP back to its front, with the cable loose.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nStopped. Nothing was saved.")
