#!/usr/bin/env python3
"""Play one behaviour on this KIP.   python3 play.py nodding --size 60 --seconds 30

Behaviours: still, breathing, scanning, each-other, glancing, nodding. It asks before moving; Ctrl-C stops at once.
Robots started separately stay together, because each works out its moves from the clock.
"""
import argparse
import socket
import time

import calibration
from behaviours import BEHAVIOURS, COORDINATION, REST, Settings, aim, load_room
from calibration import NAMES
from dxl_bus2 import open_bus
from motors import BOW, IDS, TICKS_PER_DEG, TURN, Motors, catch_stop_signals, stop_alarms
from small_move import OUTSIDE_DEG, Stuck, stop
from spring import Spring

RATE = 50
FEEL = {TURN: (6, 80, 220), BOW: (6, 45, 130)}      # spring: stiffness, top speed deg/s, top acceleration deg/s^2
START_FEEL = {TURN: (3, 25, 40), BOW: (3, 25, 40)}  # gentler, while going to the first pose and back to rest
SPEED_CAP = 150             # the motors' own limit, about 100 deg/s: only a safety net
WATCH_S = 0.25              # look this often whether the motors follow
BEHIND_DEG, BEHIND_S = 15, 0.8      # further behind than this, for this long = something is holding KIP
HEALTH_S = 5
SILENT = 8                  # this many failed looks in a row = a motor has stopped answering
SETTLE_S = 12


class Body:
    """The two motors, moving smoothly toward whatever target they are given."""
    def __init__(self, motors, joints, here):
        self.motors, self.joints = motors, joints
        self.springs = {i: Spring(here[i], *START_FEEL[i]) for i in IDS}
        for i in IDS:               # it may start a little outside its range (folded right down): let it come in smoothly
            low, high = joints[i].range()
            motors.set_limits(i, min(low, here[i]), max(high, here[i]))
        self.behind_since, self.missed, self.look_at, self.next_watch, self.next_health = None, 0, 0, 0, HEALTH_S
        self.time = 0.0
        self.temps = {}

    def feel(self, feel):
        for i in IDS:
            omega, speed, accel = feel[i]
            s = self.springs[i]
            s.omega, s.max_v, s.max_a = omega, speed * TICKS_PER_DEG, accel * TICKS_PER_DEG

    def step(self, yaw, pitch, dt):
        target = {TURN: self.joints[TURN].ticks(yaw), BOW: self.joints[BOW].ticks(pitch)}
        self.motors.send({i: self.springs[i].step(target[i], dt) for i in IDS})
        self.time += dt
        if self.time >= self.next_watch:
            self.next_watch = self.time + WATCH_S
            self.watch()
        return max(abs(self.springs[i].pos - target[i]) for i in IDS) / TICKS_PER_DEG

    def watch(self):
        """Raises Stuck if a motor doesn't follow, is hot, reports an alarm or goes silent. Looks at one motor a time."""
        i = IDS[self.look_at % 2]
        self.look_at += 1
        try:
            raw = self.motors.read(i, "present_position", tries=1)
            if self.time >= self.next_health:
                self.next_health = self.time + HEALTH_S
                self.temps, why = self.motors.health()
                if why:
                    raise Stuck(why)
            self.missed = 0
        except IOError:
            self.missed += 1
            if self.missed >= SILENT:
                raise Stuck("a motor has stopped answering") from None
            return
        if alarms := stop_alarms(self.motors.bus):
            raise Stuck(alarms)
        off = abs((raw - self.springs[i].pos + 2048) % 4096 - 2048) / TICKS_PER_DEG
        if off <= BEHIND_DEG:
            if self.behind_since and self.behind_since[0] == i:
                self.behind_since = None
        elif self.behind_since is None:
            self.behind_since = (i, self.time)
        elif self.behind_since[0] == i and self.time - self.behind_since[1] >= BEHIND_S:
            raise Stuck(f"{NAMES[i]} is {off:.0f} degrees behind: something is holding it")


def loop(body, target, seconds, until=None):
    """Follow target() for a while. until: end early once KIP is this close (degrees) to it."""
    end, last = time.monotonic() + seconds, time.monotonic()
    while (now := time.monotonic()) < end:
        off = body.step(*target(), min(0.05, max(0.001, now - last)))
        last = now
        if until is not None and off < until:
            return
        time.sleep(max(0.0, now + 1 / RATE - time.monotonic()))


def main(argv=None, ask=input):
    p = argparse.ArgumentParser(description="Play one behaviour on this KIP.")
    p.add_argument("behaviour", choices=BEHAVIOURS)
    p.add_argument("--coordination", choices=COORDINATION, default="together")
    p.add_argument("--size", type=float, default=100, help="percent, 20 to 160")
    p.add_argument("--speed", type=float, default=1, help="0.5 to 2")
    p.add_argument("--interval", type=float, default=7, help="seconds between glances or nods, 3 to 20")
    p.add_argument("--delay", type=float, default=0.7, help="seconds between robots in a wave, 0.1 to 2")
    p.add_argument("--seconds", type=float, default=30)
    args = p.parse_args(argv)
    began = time.time() // 3600 * 3600                  # the same on every robot, whenever each was started
    try:
        settings = Settings(args.behaviour, args.coordination, args.size, args.speed, args.interval, args.delay,
                            began=began, since=began).checked()
    except ValueError as err:
        raise SystemExit(str(err)) from None
    robot, room = socket.gethostname(), load_room()
    if robot not in room["robots"]:
        raise SystemExit(f"{robot} isn't in room.json, which has {', '.join(room['robots'])}.")
    joints = calibration.load(robot)

    with open_bus() as bus:
        motors = Motors(bus)
        _, why = motors.health()
        if why:
            print(f"Not moving: {why}")
            return 1
        print(f"{robot} will go to its resting pose and play '{args.behaviour}' for {args.seconds:.0f} seconds.\n"
              "Stand clear, keep the cable loose, and keep a hand near the 12 V plug. Ctrl-C stops it.")
        if ask("Type move to start: ").strip().lower() != "move":
            print("Nothing moved.")
            return 0
        catch_stop_signals()
        here = motors.positions()
        joints = calibration.apply(motors, joints, here)
        for i in IDS:
            now, j = joints[i].degrees(here[i]), joints[i]
            if not j.low_deg - OUTSIDE_DEG <= now <= j.high_deg + OUTSIDE_DEG:
                raise SystemExit(f"{NAMES[i]} is at {now:+.0f} degrees, outside its measured range. Turn KIP to its front.")
        limits = {"yaw": (joints[TURN].low_deg, joints[TURN].high_deg),
                  "pitch": (joints[BOW].low_deg, joints[BOW].high_deg)}
        rest = (0.0, max(limits["pitch"][0], min(limits["pitch"][1], REST)))
        try:
            body = Body(motors, joints, here)
            motors.torque_on(30, {i: 0 for i in IDS})
            for i in IDS:
                motors.write(i, "moving_speed", SPEED_CAP)
            print("Going to the resting pose...", flush=True)
            loop(body, lambda: rest, SETTLE_S, until=1)
            print(f"Playing {args.behaviour}...", flush=True)
            body.feel(FEEL)
            loop(body, lambda: aim(settings, robot, room, time.time(), limits), args.seconds)
            print("Going back to rest...", flush=True)
            body.feel(START_FEEL)
            loop(body, lambda: rest, SETTLE_S, until=1)
        except (Stuck, IOError) as err:
            print(f"STOPPED: {err}", flush=True)
            return 1
        finally:
            stop(motors)
    print("\nDONE.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nStopped by you.")
