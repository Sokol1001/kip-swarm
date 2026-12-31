#!/usr/bin/env python3
"""Runs on each robot while the operator screen is open. The laptop starts it over SSH; you never start it yourself.

The laptop sends one JSON line ten times a second on standard input: the clock, whether to move, and what to play.
This program answers on standard output with where KIP is and how it's doing. The motors switch off when the laptop
says stop, when it goes quiet for QUIET_S, when the connection closes, and when something is wrong with a motor.
After any of these KIP moves again only after a new Start (a higher "go" number). A short silence keeps the
connection, so nobody has to type a password again; after GONE_S this program ends.
"""
import json
import signal
import socket
import sys
import threading
import time
from collections import deque

import calibration
from behaviours import REST, Settings, aim
from calibration import NAMES
from dxl_bus2 import only_user, open_bus
from motors import BOW, IDS, TURN, Motors, catch_stop_signals
from play import FEEL, RATE, SETTLE_S, SPEED_CAP, START_FEEL, Body
from small_move import OUTSIDE_DEG, Stuck, stop

QUIET_S = 2.0               # no word from the laptop for this long = stop
GONE_S = 20                 # and for this long = end
RETRY_S = 3                 # try this often when the motors or limits aren't ready
REPORT_S = 0.2
IDLE_LOOK_S = 0.5           # with the motors off, look this often where KIP is
CLOCK_WINDOW_S = 20


class Laptop:
    """What the laptop last said, and the laptop's clock."""
    def __init__(self, lines):
        self.lines, self.said, self.heard, self.closed = lines, None, time.monotonic(), False
        self.delays = deque()
        threading.Thread(target=self._listen, daemon=True).start()

    def _listen(self):
        try:
            for line in self.lines:
                said, now = json.loads(line), time.monotonic()
                self.delays.append((now, now - said["t"]))
                while self.delays[0][0] < now - CLOCK_WINDOW_S:
                    self.delays.popleft()
                self.said, self.heard = said, now
        except (ValueError, KeyError, OSError) as err:
            print(f"unreadable message: {err}", file=sys.stderr, flush=True)
        self.closed = True

    def clock(self):
        """The laptop's clock now. The fastest recent message is the best estimate, and it's the same on every robot."""
        return time.monotonic() - min(d for _, d in list(self.delays))

    def quiet(self):
        return self.closed or time.monotonic() - self.heard > QUIET_S

    def gone(self):
        return self.closed or time.monotonic() - self.heard > GONE_S


class Named:
    """Puts the robot's name in front of every line it prints, since all robots print in the same window."""
    def __init__(self, out, name):
        self.out, self.name, self.fresh = out, name, True

    def write(self, text):
        for line in text.splitlines(keepends=True):
            self.out.write(f"[{self.name}] {line}" if self.fresh else line)
            self.fresh = line.endswith("\n")

    def flush(self):
        self.out.flush()


class Agent:
    def __init__(self, laptop, out, motors, joints, robot):
        self.laptop, self.out, self.motors, self.joints, self.robot = laptop, out, motors, joints, robot
        self.state, self.why, self.done_go = "off", "", 0       # off, starting, moving, problem (or unready, below)
        self.degrees, self.temps, self.next_report = {}, motors.temperatures(), 0

    def report(self, now=False):
        if not now and time.monotonic() < self.next_report:
            return
        self.next_report = time.monotonic() + REPORT_S
        self.say(state=self.state, why=self.why, yaw=round(self.degrees.get(TURN, 0), 1),
                 pitch=round(self.degrees.get(BOW, 0), 1), temp=max(self.temps.values(), default=0), go=self.done_go,
                 heard=self.laptop.said["t"] if self.laptop.said else None)

    def say(self, **what):
        print(json.dumps(what), file=self.out, flush=True)

    def wanted(self):
        """The go number to move for, or None."""
        said = self.laptop.said
        return said["go"] if said and said["run"] and not self.laptop.quiet() else None

    def serve(self):
        while not self.laptop.gone():
            go = self.wanted()
            if go and go > self.done_go:
                self.done_go = go
                self.move(go)
                continue
            self.look()
            self.report()
            end = time.monotonic() + IDLE_LOOK_S
            while time.monotonic() < end and not self.laptop.gone() and (self.wanted() or 0) <= self.done_go:
                time.sleep(0.02)

    def look(self):
        try:
            here = self.motors.positions()
            self.temps = self.motors.temperatures()
            self.degrees = {i: self.joints[i].near(here[i]).degrees(here[i]) for i in IDS}
        except IOError as err:
            self.state, self.why = "problem", str(err)

    def move(self, go):
        """Start, play until told otherwise, and always end with the motors off."""
        self.state, self.why = "starting", ""
        self.report(now=True)
        powered = False
        try:
            self.temps, why = self.motors.health()
            if why:
                raise Stuck(why)
            here = self.motors.positions()
            joints = calibration.apply(self.motors, self.joints, here)
            for i in IDS:
                now, j = joints[i].degrees(here[i]), joints[i]
                if not j.low_deg - OUTSIDE_DEG <= now <= j.high_deg + OUTSIDE_DEG:
                    raise Stuck(f"{NAMES[i]} is at {now:+.0f} degrees, outside its measured range: turn KIP to its front")
            limits = {"yaw": (joints[TURN].low_deg, joints[TURN].high_deg),
                      "pitch": (joints[BOW].low_deg, joints[BOW].high_deg)}
            body = Body(self.motors, joints, here)
            powered = True
            self.motors.torque_on(30, {i: 0 for i in IDS})
            for i in IDS:
                self.motors.write(i, "moving_speed", SPEED_CAP)
            self.play(go, body, joints, limits)
            if self.laptop.quiet():
                raise Stuck("it didn't hear the laptop for a moment. Press Start to go on")
            self.state = "off"
        except (Stuck, IOError, SystemExit) as err:
            self.state, self.why = "problem", str(err)
        finally:
            if powered and not stop(self.motors):
                self.state, self.why = "problem", "Could not confirm the motors are off: unplug its 12 V supply"
            try:
                self.report(now=True)
            except OSError:             # the connection is gone, and the motors are already dealt with
                pass

    def play(self, go, body, joints, limits):
        rest = (0.0, max(limits["pitch"][0], min(limits["pitch"][1], REST)))
        last = time.monotonic()
        settled_by = last + SETTLE_S
        while self.wanted() == go:
            now = time.monotonic()
            said = self.laptop.said
            target = rest if self.state == "starting" else aim(Settings(**said["settings"]), self.robot, said["room"],
                                                               self.laptop.clock(), limits)
            off = body.step(*target, min(0.05, max(0.001, now - last)))
            last = now
            if self.state == "starting" and (off < 1 or now > settled_by):
                body.feel(FEEL)
                self.state = "moving"
            self.degrees = {i: joints[i].degrees(body.springs[i].pos) for i in IDS}
            self.temps = body.temps or self.temps
            self.report()
            time.sleep(max(0.0, now + 1 / RATE - time.monotonic()))


def run(laptop, out, robot):
    """Get the motors and limits ready, then serve until the laptop is gone."""
    only_user()
    if calibration.adopt(robot, calibration.FILE.with_name("calibration.new.json")):
        print("now using the corrected limits", flush=True)
    joints = calibration.load(robot)
    with open_bus() as bus:
        motors = Motors(bus)
        if any(motors.read(i, "torque_enable") for i in IDS) and not motors.torque_off():
            raise SystemExit("a motor is on and won't switch off: unplug the 12 V supply")
        agent = Agent(laptop, out, motors, joints, robot)
        agent.say(hello=robot, calibration=json.loads(calibration.FILE.read_text()))
        agent.serve()


def main():
    robot = socket.gethostname()
    out, sys.stdout = sys.stdout, Named(sys.stderr, robot)      # standard output is for the laptop
    catch_stop_signals()
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, signal.getsignal(signal.SIGTERM))
    laptop = Laptop(sys.stdin)
    why, again = "Getting ready", 0
    try:
        while True:
            print(json.dumps({"state": "unready", "why": why}), file=out, flush=True)
            if why != "Getting ready" and time.monotonic() < again:
                time.sleep(1)
                if laptop.gone():
                    return 0
                continue
            try:
                run(laptop, out, robot)
            except BrokenPipeError:
                return 0
            except (SystemExit, IOError) as err:
                why, again = str(err), time.monotonic() + RETRY_S
                continue
            return 0                    # served until the laptop was gone
    except (BrokenPipeError, KeyboardInterrupt):
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
