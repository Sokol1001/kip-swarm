"""The spring that makes KIP glide: it pulls a motor's goal smoothly toward a target that may jump.

The target can change at any moment (a new detection, a new state); the spring's position never jumps, so it can be
sent straight to the motor 50 times a second. The motor's own acceleration ramp is off (0): this shapes the motion.
"""
from motors import TICKS_PER_DEG

OMEGA = 8.0              # stiffness (rad/s): higher = snappier, lower = lazier
MAX_SPEED_DEG = 90.0     # speed limit, deg/s
MAX_ACCEL_DEG = 300.0    # acceleration limit, deg/s^2 (keeps KIP from rocking)


class Spring:
    """Critically damped spring with speed and acceleration limits (all in motor ticks).

    Each tick: accel = omega^2 * (target - pos) - 2 * omega * vel   (pull toward target, with
    exactly enough damping to arrive without overshooting), then clamp accel and speed.
    """

    def __init__(self, pos, omega=OMEGA, max_speed=MAX_SPEED_DEG, max_accel=MAX_ACCEL_DEG):
        self.pos, self.vel = float(pos), 0.0
        self.omega = omega
        self.max_v = max_speed * TICKS_PER_DEG
        self.max_a = max_accel * TICKS_PER_DEG

    def step(self, target, dt):
        accel = self.omega ** 2 * (target - self.pos) - 2 * self.omega * self.vel
        accel = max(-self.max_a, min(self.max_a, accel))
        self.vel = max(-self.max_v, min(self.max_v, self.vel + accel * dt))
        self.pos += self.vel * dt
        return self.pos
