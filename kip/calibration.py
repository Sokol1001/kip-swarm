"""One robot's own measurements: where its front and its low end are, and how far each motor may go.

measure_limits.py writes calibration.json on the robot; everything that moves the robot reads it. Never copy one
robot's calibration.json to another robot.

Angles are in degrees. yaw: 0 = its front, + = its own left. pitch: 0 = the body folded as low as it was measured,
+ = up, and from there on tipping forward.
"""
import json
from dataclasses import asdict, dataclass
from pathlib import Path

from motors import BOW, IDS, MULTI_TURN, TICKS_PER_DEG, TURN

FILE = Path(__file__).with_name("calibration.json")
NAMES = {TURN: "turn", BOW: "bow"}
VERSION = 2                 # 1 counted the pitch from "upright", with forward and back mixed up


@dataclass
class Joint:
    zero: int           # motor position at 0 degrees
    sign: int           # +1: positive degrees are higher motor numbers, -1: lower
    low_deg: float      # soft limits: the code never goes past these
    high_deg: float

    def ticks(self, deg):
        return round(self.zero + self.sign * deg * TICKS_PER_DEG)

    def degrees(self, ticks):
        return (ticks - self.zero) * self.sign / TICKS_PER_DEG

    def range(self):
        """(lowest, highest) motor position allowed."""
        return tuple(sorted((self.ticks(self.low_deg), self.ticks(self.high_deg))))

    def near(self, position):
        """The same joint, counted in the turn the motor is in now.

        A multi-turn motor can count one position as 21 or 4117 (a full turn apart), depending on where it was
        switched on. The allowed range is less than a full turn, so the nearest one is the right one."""
        low, high = self.range()
        turns = round((position - (low + high) / 2) / 4096)
        return Joint(self.zero + 4096 * turns, self.sign, self.low_deg, self.high_deg)

    def fits_single_turn(self):
        low, high = self.range()
        return 0 <= low and high <= 4095


def save(joints, robot, measured, path=FILE):
    data = {"version": VERSION, "robot": robot, **{NAMES[i]: asdict(joints[i]) for i in IDS}, "measured": measured}
    path.write_text(json.dumps(data, indent=2) + "\n")


def load(robot, path=FILE):
    if not path.exists():
        raise SystemExit("There is no calibration.json yet: run measure_limits.py first.")
    data = json.loads(path.read_text())
    if data.get("version") != VERSION:
        raise SystemExit("calibration.json was made by an older version, which had the body's ends mixed up. "
                         "Run measure_limits.py again, or copy the corrected file from Claude.")
    if data["robot"] != robot:
        raise SystemExit(f"calibration.json belongs to {data['robot']}, but this is {robot}. Run measure_limits.py here.")
    return {i: Joint(**data[NAMES[i]]) for i in IDS}


def apply(motors, joints, here):
    """Set the soft limits in `motors`. Returns the joints counted in the motors' current turn.
    Raises SystemExit if a motor's own settings would stop it from reaching its range."""
    now = {}
    for i in IDS:
        now[i] = joints[i].near(here[i])
        low, high = now[i].range()
        stored = motors.stored[i]
        if stored != MULTI_TURN and not (stored[0] <= low and high <= stored[1]):
            raise SystemExit(f"The {NAMES[i]} motor's stored limits {stored} don't cover {low}..{high}. "
                             "Run measure_limits.py again.")
        motors.set_limits(i, low, high)
    return now


def adopt(robot, new):
    """Use a corrected calibration that was worked out from this robot's readings, sent along with the code.

    It replaces only the measurement it corrects, an older kind of file, or nothing: never a newer measurement."""
    if not new.exists():
        return False
    data = json.loads(new.read_text())
    if data["robot"] != robot:
        return False
    if FILE.exists():
        now = json.loads(FILE.read_text())
        if now.get("version") == VERSION and now.get("measured") != data["corrects"]:
            return False
        FILE.replace(FILE.with_name("calibration.old.json"))
    new.replace(FILE)
    return True
