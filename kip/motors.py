"""Both of a KIP's motors, with the safety rules built in. Used by BOTH robots.

    with DxlBus() as bus:
        motors = Motors(bus)
        try:
            motors.torque_on(speed=400, accel={TURN: 0, BOW: 0})
            motors.send({TURN: 2000, BOW: 2100})
        finally:
            with finish_first():
                motors.torque_off()

- Writes get no reply (Status Return Level 1) and can be lost, so every setup write is read back.
- torque_on() works completely or not at all: if any step fails, both motors are relaxed again.
- Every goal is clamped to `limits`: the limits stored in the motor, unless set_limits() replaces them.
- send() only sends. A read can stall for tens of milliseconds, so motion loops shouldn't read.

What differs between the robots (limits, speeds, poses) stays in each robot's own folder.
"""
import signal
from contextlib import contextmanager

from dxl_bus import ALARMS, write_verified

TURN, BOW = 1, 2                    # motor 1 turns KIP left/right, motor 2 bows it
IDS = (TURN, BOW)
TICKS_PER_DEG = 4096 / 360
STOP_ALARMS = (0x04, 0x20)          # overheating, overload
HOT_C, COOL_C = 60, 50              # both robots: rest at 60 C, until both motors are under 50 C (the MX-28 is rated to 80)
MULTI_TURN = (4095, 4095)           # both stored limits at 4095 = multi-turn mode: no limits in the motor


def signed(value):
    """16-bit register -> signed number (multi-turn positions can be negative)."""
    return value - 0x10000 if value >= 0x8000 else value


def stop_alarms(bus):
    """The alarms that mean "stop moving" in the motors' latest replies, as text ("" = none).

    Voltage and angle-limit alarms don't count: the driver logs them. Alarms are only news after a read."""
    return ", ".join(f"ID {sid}: {ALARMS[bit]}" for sid, bits in sorted(bus.alarms.items())
                     for bit in STOP_ALARMS if bits & bit)


class Motors:
    def __init__(self, bus):
        self.bus = bus
        self.stored = {i: (self.read(i, "cw_limit"), self.read(i, "ccw_limit")) for i in IDS}
        self.limits = {i: None if self.stored[i] == MULTI_TURN else self.stored[i] for i in IDS}
        self.original_accel = {i: self.read(i, "goal_acceleration") for i in IDS}

    # --- careful access: for setup and shutdown, not for motion loops ---
    def read(self, sid, name, tries=6):
        return self.bus.read(sid, name, tries)

    def write(self, sid, name, value):
        """Write and confirm. Raises IOError if the motor doesn't take the value."""
        if not write_verified(self.bus, sid, name, value):
            raise IOError(f"motor {sid} didn't take {name} = {value}")

    def positions(self):
        return {i: signed(self.read(i, "present_position")) for i in IDS}

    def temperatures(self):
        return {i: self.read(i, "temperature") for i in IDS}

    def health(self, resting=False):
        """(temperatures, why): why KIP must rest now, as text ("" = fine to move). The same rule for both robots.

        resting: KIP is already resting for this, so it must get down under COOL_C, not just HOT_C.
        Raises IOError if a motor can't be read: then we don't know, so don't start moving."""
        temps = self.temperatures()
        hot = max(temps.values()) >= (COOL_C if resting else HOT_C)
        return temps, stop_alarms(self.bus) or (f"hot {temps}" if hot else "")

    def set_limits(self, sid, low, high):
        """Clamp this motor's goals to low..high (required for a multi-turn motor)."""
        if low > high:
            raise ValueError(f"motor {sid}: limits {low}..{high} are the wrong way round")
        self.limits[sid] = (low, high)

    def clamp(self, sid, position):
        if self.limits[sid] is None:
            raise ValueError(f"motor {sid} is multi-turn, so it has no stored limits: call set_limits first")
        low, high = self.limits[sid]
        return int(round(max(low, min(high, position))))

    def torque_on(self, speed, accel):
        """Hold the pose KIP is in now and switch torque on. Returns that pose, {id: position}.

        speed: speed cap for both motors (never 0, which means full speed).
        accel: {id: Goal Acceleration}, 0 = no ramp in the motor."""
        if not 1 <= speed <= 1023:
            raise ValueError(f"speed must be 1..1023, not {speed}")
        here = self.positions()
        try:
            for i in IDS:
                # A motor refuses goals outside its STORED limits, and a relaxed joint can lie outside them.
                low, high = (here[i], here[i]) if self.stored[i] == MULTI_TURN else self.stored[i]
                hold = max(low, min(high, here[i]))
                self.write(i, "moving_speed", speed)
                self.write(i, "goal_acceleration", accel[i])
                self.write(i, "goal_position", hold & 0xFFFF)
                self.write(i, "torque_enable", 1)
        except BaseException:           # also a stop signal: never leave one motor on
            with finish_first():
                self.torque_off()
            raise
        return here

    def torque_off(self):
        """Relax both motors and restore their acceleration. Never raises IOError, so the second motor is
        always tried. Returns True if both are confirmed off."""
        all_off = True
        for i in IDS:
            for name, value in (("torque_enable", 0), ("goal_acceleration", self.original_accel[i])):
                try:
                    self.write(i, name, value)
                except IOError as err:
                    all_off = all_off and name != "torque_enable"
                    print(f"WARNING: {err} - check motor {i} by hand", flush=True)
        return all_off

    # --- motion ---
    def send(self, goals, speeds=None):
        """Send goals {id: position}, and optionally speeds {id: 1..1023}, in ONE packet. Never waits."""
        rows = {}
        for i, position in goals.items():
            data = (self.clamp(i, position) & 0xFFFF).to_bytes(2, "little")
            if speeds is not None:                      # Moving Speed sits right after Goal Position
                data += max(1, min(1023, int(speeds[i]))).to_bytes(2, "little")
            rows[i] = data
        self.bus.sync_write("goal_position", rows)


# --- stopping: Ctrl-C and `systemctl --user stop kip` (SIGTERM) both become KeyboardInterrupt ---
def catch_stop_signals():
    def handler(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, handler)
    signal.signal(signal.SIGINT, handler)       # programs started in the background ignore Ctrl-C otherwise


@contextmanager
def finish_first():
    """Let a cleanup finish even if a stop signal arrives; the stop is then raised afterwards."""
    pending = []
    old = {s: signal.signal(s, lambda *_: pending.append(True)) for s in (signal.SIGTERM, signal.SIGINT)}
    try:
        yield
    finally:
        for s, handler in old.items():
            signal.signal(s, handler)
    if pending:
        raise KeyboardInterrupt
