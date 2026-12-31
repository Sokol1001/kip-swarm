"""What each KIP should do at any moment: Ofir's six behaviours, adapted from four joints to KIP's two motors.

aim() is pure arithmetic: the same settings, robot and time always give the same answer. So robots whose clocks agree
stay together without talking about every move, and everything can be tested on a laptop.

Angles are in degrees. yaw: + = the robot's own left. pitch: 0 = folded low, + = up, and much further on, tipping
forward. One motor moves the body along that single path, so KIP nods by dipping toward its low end and coming back.
"""
import json
import math
from dataclasses import dataclass
from pathlib import Path

ROOM_FILE = Path(__file__).with_name("room.json")
BEHAVIOURS = ("still", "breathing", "scanning", "each-other", "glancing", "nodding")
COORDINATION = ("together", "wave", "independent")

REST = 30                   # the pose between moves: raised a little, so there is room to dip
BREATH, BREATH_S = 3, 5.6
SCAN, SCAN_BOB, SCAN_S = 53, 3, 10
PAIR_S, PAIR_LEAN = 3.7, 8
GLANCE_S, GLANCE_LEAN = 3.2, 6
NOD_S, NOD_LEAN, NOD = 4.5, 4, 22       # slower than in the simulation: a fast nod rocks the real base
EACH_ITS_OWN = ((1, 0), (0.811, 0.36), (1.191, 0.72))   # independent: each robot's own pace, and where it starts


@dataclass
class Settings:
    """What the operator chooses. The ranges are the simulation's."""
    behaviour: str = "still"
    coordination: str = "together"
    size: float = 100               # %, 20..160
    speed: float = 1                # 0.5..2
    interval: float = 7             # s between glances or nods, 3..20
    delay: float = 0.7              # s between robots in a wave, 0.1..2
    person: tuple | None = None     # where the person is (x, y); None = where room.json says
    began: float = 0                # clock time when this behaviour began
    phase: float = 0                # how far into it the robots were at `since`, so changing the speed doesn't jump
    since: float = 0

    def checked(self):
        if self.behaviour not in BEHAVIOURS or self.coordination not in COORDINATION:
            raise ValueError(f"unknown behaviour or coordination: {self.behaviour}, {self.coordination}")
        for name, low, high in (("size", 20, 160), ("speed", 0.5, 2), ("interval", 3, 20), ("delay", 0.1, 2)):
            if not low <= getattr(self, name) <= high:
                raise ValueError(f"{name} must be {low} to {high}")
        return self


def load_room(path=ROOM_FILE):
    return json.loads(path.read_text())


def smooth(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3 - 2 * x)


def there_and_back(x, up, down):
    """0 -> 1 -> 0 while x goes 0 -> 1, spending `up` of it rising and `down` of it falling."""
    return smooth(x / up) * smooth((1 - x) / down)


def bearing(place, x, y):
    """How far a robot must turn from its front to face a point."""
    deg = math.degrees(math.atan2(y - place["y"], x - place["x"])) - place["facing"]
    return (deg + 180) % 360 - 180


def aim(settings, robot, room, now, limits):
    """(yaw, pitch) for this robot at clock time `now`. limits = {"yaw": (low, high), "pitch": (low, high)}."""
    names = list(room["robots"])
    n = names.index(robot)
    here = room["robots"][robot]
    size = settings.size / 100
    late = n * settings.delay if settings.coordination == "wave" else 0
    pace, offset = EACH_ITS_OWN[n % 3] if settings.coordination == "independent" else (1, 0)
    # `moved` runs with the speed slider; `clock` is plain time (glances come every `interval` seconds at any speed).
    moved = max(0.0, settings.phase + settings.speed * (now - settings.since) - late * settings.speed) * pace
    clock = (now - settings.began - late) * pace
    yaw, pitch, kind = 0.0, float(REST), settings.behaviour
    if clock < 0 or kind == "still":
        return clamp(yaw, pitch, limits)
    if kind == "breathing":
        pitch += BREATH * size * math.sin(2 * math.pi * (moved / BREATH_S + offset))
    elif kind == "scanning":
        turn = 2 * math.pi * (moved / SCAN_S + offset)
        room_to_turn = min(-limits["yaw"][0], limits["yaw"][1])
        yaw = min(SCAN * size, room_to_turn) * math.sin(turn)
        pitch += SCAN_BOB * size * math.sin(2 * turn)
    elif kind == "each-other":
        # Two robots face each other for a moment, then the next pair; the odd one out rests.
        turns, count = moved / PAIR_S + offset * 3, len(names)
        step = int(turns)
        part = (n - step) % count
        if count > 1 and part < 2:
            other = room["robots"][names[(n + (1 if part == 0 else -1)) % count]]
            weight = there_and_back(turns - step, 0.3, 0.3)
            yaw = weight * within(bearing(here, other["x"], other["y"]), limits["yaw"])
            pitch += PAIR_LEAN * size * weight
    else:
        nodding = kind == "nodding"
        length = min(settings.interval * 0.86, (NOD_S if nodding else GLANCE_S) / settings.speed)
        x = ((clock + offset * settings.interval) % settings.interval) / length
        weight = there_and_back(x, 0.26, 0.24)
        person = settings.person or (room["person"]["x"], room["person"]["y"])
        yaw = weight * within(bearing(here, *person), limits["yaw"])
        pitch += (NOD_LEAN if nodding else GLANCE_LEAN) * weight * size
        if nodding:
            deepest = REST + NOD_LEAN * size - limits["pitch"][0]      # a big nod must fit, not be cut off
            pitch -= max(0.0, min(NOD * size, deepest)) * smooth((x - 0.32) / 0.17) * smooth((0.72 - x) / 0.2)
    return clamp(yaw, pitch, limits)


def within(value, limits):
    return max(limits[0], min(limits[1], value))


def clamp(yaw, pitch, limits):
    return within(yaw, limits["yaw"]), within(pitch, limits["pitch"])
