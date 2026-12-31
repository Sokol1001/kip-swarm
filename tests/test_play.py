"""The behaviours and the player, against pretend motors. Run on a laptop:  python3 tests/test_play.py"""
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "kip")]
import fake_motors as fake                      # noqa: E402  (first: it stands in for the hardware libraries)
import calibration                              # noqa: E402
import play                                     # noqa: E402
from behaviours import BEHAVIOURS, COORDINATION, REST, Settings, aim, load_room  # noqa: E402
from calibration import Joint                   # noqa: E402
from motors import BOW, TURN                    # noqa: E402

DEG = 4096 / 360
ROOM = load_room()
ROBOTS = list(ROOM["robots"])
LIMITS = {"yaw": (-87.4, 84.4), "pitch": (5, 96)}
FILE = Path(tempfile.mkdtemp()) / "calibration.json"
calibration.load.__defaults__ = calibration.save.__defaults__ = (FILE,)
calibration.save({TURN: Joint(2040, 1, -87.4, 84.4), BOW: Joint(2296, -1, 5, 96)}, "kip2o", {})
play.socket.gethostname = lambda: "kip2o"


def at(robot, t, **kw):
    return aim(Settings(**kw), robot, ROOM, t, LIMITS)


def track(robot, seconds=60, **kw):
    return [at(robot, k / 50, **kw) for k in range(int(seconds * 50))]


def test_always_inside_the_limits_and_never_jumps():
    for b in BEHAVIOURS:
        for c in COORDINATION:
            for size, speed, interval in ((20, 0.5, 20), (100, 1, 7), (160, 2, 3)):
                for robot in ROBOTS:
                    last = None
                    for yaw, pitch in track(robot, 40, behaviour=b, coordination=c, size=size, speed=speed, interval=interval):
                        assert -87.4 <= yaw <= 84.4 and 5 <= pitch <= 96
                        assert last is None or abs(yaw - last[0]) < 10 and abs(pitch - last[1]) < 5, (b, c, size, last, yaw, pitch)
                        last = yaw, pitch


def test_still_rests():
    assert set(track("kip1o", behaviour="still")) == {(0, REST)}


def test_a_nod_dips_and_comes_back():
    pitch = [p[1] for p in track("kip1o", 7, behaviour="nodding")]
    assert min(pitch) < REST - 15 and max(pitch) <= REST + 4.1 and pitch[0] == pitch[-1] == REST
    assert min(p[1] for p in track("kip1o", 7, behaviour="nodding", size=160)) >= 5


def test_every_other_behaviour_moves_every_robot():
    for b in BEHAVIOURS[1:]:
        for robot in ROBOTS:
            assert len(set(track(robot, behaviour=b))) > 50, (b, robot)


def test_together_wave_independent():
    for b in ("breathing", "scanning"):
        a, c = ([track(r, behaviour=b, coordination=how) for r in ROBOTS] for how in ("together", "wave"))
        assert a[0] == a[1] == a[2]
        for n in (1, 2):                                # the wave: the same moves, 0.7 s later per robot
            for k in range(200, 2000, 37):
                assert abs(c[n][k + 35 * n][0] - c[0][k][0]) < 1e-6 and abs(c[n][k + 35 * n][1] - c[0][k][1]) < 1e-6
        i = [track(r, behaviour=b, coordination="independent") for r in ROBOTS]
        assert i[0] != i[1] != i[2]


def test_glance_looks_at_the_person_and_follows_the_map():
    room = {"robots": {"a": {"x": 0, "y": 0, "facing": 90}}, "person": {"x": 1, "y": 1}}
    look = lambda person: max((aim(Settings("glancing", person=person), "a", room, k / 50, LIMITS)[0] for k in range(350)), key=abs)
    assert abs(look(None) + 45) < 0.5 and abs(look((-1, 1)) - 45) < 0.5         # right of its front = negative


def test_changing_speed_does_not_jump():
    s = Settings("scanning", speed=1)
    t = 13.3
    faster = Settings("scanning", speed=2, phase=t, since=t)
    a, b = (aim(x, "kip1o", ROOM, t, LIMITS) for x in (s, faster))
    assert abs(a[0] - b[0]) < 1e-6


def test_pairs_face_each_other():
    yaw = {r: [p[0] for p in track(r, 3.7, behaviour="each-other")] for r in ROBOTS}
    assert max(map(abs, yaw["kip1o"])) > 20 and max(map(abs, yaw["kip2o"])) > 20 and not any(yaw["kip3o"])


def test_settings_are_checked():
    for bad in ({"size": 500}, {"speed": 0}, {"interval": 1}, {"delay": 9}, {"behaviour": "jump"}):
        try:
            Settings(**bad).checked()
        except ValueError:
            continue
        raise AssertionError(bad)


def robot(turn=2040, bow=2187):
    return fake._connect(fake.FakeMotor(0, 4095, turn), fake.FakeMotor(0, 4095, bow))


def goals(sid):
    out = []
    for p in fake.FakeSerial.packets:
        if p[4] == 0x83:
            for k in range(7, len(p) - 1, 3):
                if p[k] == sid:
                    out.append(p[k + 1] | p[k + 2] << 8)
    return out


def run(*argv, events=()):
    clock = fake.FakeClock()
    clock.events = list(events)
    with clock:
        return play.main(list(argv), lambda _: "move")


def test_plays_smoothly_and_relaxes():
    for b in BEHAVIOURS:
        for turn, bow in ((2040, 2187), (932, 2296), (2040, 1147)):
            m = robot(turn, bow)
            assert run(b, "--seconds", "25", "--size", "160", "--speed", "2", "--interval", "3") == 0, b
            for sid, start, low, high, most in ((TURN, turn, 1046, 3000, 80), (BOW, bow, 1204, 2239, 45)):
                g = goals(sid)
                assert abs(g[0] - start) < 12, (b, sid, start, g[0])
                assert min(g) >= min(low, start) - 1 and max(g) <= max(high, start) + 1, (b, sid, min(g), max(g))
                assert max(abs(x - y) for x, y in zip(g, g[1:])) <= most * DEG / 50 + 3, (b, sid)
                assert m[sid].mem[24] == 0 and m[sid].mem[73] == 7
            assert fake.goals_while_relaxed() == 0


def hold(m):
    """Something holds the turn motor: it takes goals but doesn't move."""
    f = m[TURN]
    f.store = lambda addr, data: f.mem.__setitem__(slice(addr, addr + len(data)), data)


def test_stops_when_held():
    m = robot()
    assert run("scanning", "--seconds", "60", events=[(15, lambda: hold(m))]) == 1
    assert m[TURN].mem[24] == m[BOW].mem[24] == 0


def test_stops_on_alarm_heat_or_silence():
    for trouble in (lambda m: setattr(m[BOW], "error", 0x20), lambda m: m[TURN].mem.__setitem__(43, 65),
                    lambda m: m[TURN].mute.add(36) or m[BOW].mute.add(36)):
        m = robot()
        assert run("nodding", "--seconds", "60", events=[(15, lambda: trouble(m))]) == 1
        assert m[TURN].mem[24] == m[BOW].mem[24] == 0


def test_ctrl_c_relaxes():
    m = robot()

    def interrupt():
        raise KeyboardInterrupt
    try:
        run("nodding", events=[(15, interrupt)])
        raise AssertionError("not interrupted")
    except KeyboardInterrupt:
        pass
    assert m[TURN].mem[24] == m[BOW].mem[24] == 0


def test_nothing_moves_without_the_word():
    robot()
    with fake.FakeClock():
        assert play.main(["nodding"], lambda _: "") == 0
    assert not [p for p in fake.FakeSerial.packets if p[4] in (3, 0x83)]


fake.run_tests(globals())
