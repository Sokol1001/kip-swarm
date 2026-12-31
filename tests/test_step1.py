"""Step 1 tools against pretend motors. Run on a laptop:  python3 tests/test_step1.py"""
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "kip")]
import fake_motors as fake                      # noqa: E402  (first: it stands in for the hardware libraries)
import calibration                              # noqa: E402
import check_motors                             # noqa: E402
import measure_limits as ml                     # noqa: E402
import small_move as sm                         # noqa: E402
from calibration import Joint                   # noqa: E402
from dxl_bus import DxlBus                      # noqa: E402
from motors import BOW, MULTI_TURN, TURN, Motors  # noqa: E402

DEG = 4096 / 360
calibration.FILE = Path(tempfile.mkdtemp()) / "calibration.json"
calibration.load.__defaults__ = calibration.save.__defaults__ = (calibration.FILE,)
sm.socket.gethostname = lambda: "kip3"


def motors(turn=2048, bow=2048, stored=(0, 4095)):
    m = fake._connect(fake.FakeMotor(*stored, turn), fake.FakeMotor(0, 4095, bow))
    for x in m.values():
        x.mem[0], x.mem[42], x.mem[4] = 29, 120, 34
    return m


def put(motor, position):
    motor.mem[36:38] = (position % 4096).to_bytes(2, "little")


def by_hand(m, steps_of_poses, steps=12):
    """A pressed() that moves the pretend robot through each step's poses, then presses Enter."""
    at, queue = dict(steps_of_poses[0][0]), []
    for poses in steps_of_poses:
        for pose in poses:
            queue += [({i: at[i] + (pose[i] - at[i]) * k / steps for i in m}, False) for k in range(1, steps + 1)]
            at = pose
        queue.append((at, True))

    def pressed():
        where, enter = queue.pop(0)
        for i in m:
            put(m[i], round(where[i]))
        return enter
    return pressed


def measure(home, upright, left=170, right=-170, forward=101, low=-9, bow_sign=1, stored=(0, 4095), body=None):
    at = lambda yaw, pitch: {TURN: round(home + yaw * DEG), BOW: round(upright + bow_sign * pitch * DEG)}
    path = [[at(0, 0)], [at(0, forward), at(0, low)], [at(left, low), at(right, low)]]
    if body:
        del path[1]
    m = motors(home % 4096, upright, stored)
    with DxlBus() as bus, fake.FakeClock():
        mo = Motors(bus)
        seen = ml.record(mo, body, by_hand(m, path))
        return m, mo, ml.work_out(seen), seen


def near(a, b, tol=0.3):
    assert abs(a - b) <= tol, (a, b)


def writes():
    return [p for p in fake.FakeSerial.packets if p[4] in (0x03, 0x83)]


def test_check_reads_only():
    motors()
    assert check_motors.main() == 0 and not writes()


def test_check_finds_missing_motor():
    m = motors()
    m[7] = m.pop(BOW)
    assert check_motors.main() == 1 and not writes()


def test_check_reports_low_voltage():
    motors()[TURN].mem[42] = 70
    assert check_motors.main() == 1


def test_measure_middle_and_both_bow_directions():
    for sign in (1, -1):
        _, _, j, seen = measure(2048, 2048, bow_sign=sign)
        assert j[BOW].sign == sign and j[TURN].sign == 1
        assert abs(j[BOW].zero - (2048 - sign * 102)) <= 1             # 0 = the low end
        near(j[BOW].low_deg, 5), near(j[BOW].high_deg, 105)
        near(j[TURN].high_deg, 150), near(j[TURN].low_deg, -150)
        assert not writes()


def test_measure_follows_through_zero():
    for home in (0, 10, 4090, 500, 3600):
        _, _, j, _ = measure(home, 2900)
        near(j[TURN].high_deg, 150), near(j[TURN].low_deg, -150)
        assert (j[TURN].zero - home) % 4096 == 0


def test_measure_refuses_nonsense():
    for bad in ({"left": -90}, {"right": -15}, {"forward": 40}, {"forward": 80, "low": -70}):
        try:
            measure(2048, 2900, **bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_kip3o_with_the_body_already_measured():
    _, _, j, _ = measure(1988, 2187, left=100, right=-95, low=0, body=(1147, 2296))
    assert j[BOW].sign == -1 and j[BOW].zero == 2296 and j[BOW].range() == (1204, 2239)         # inside what was reached by hand
    near(j[TURN].high_deg, 90), near(j[TURN].low_deg, -85)


def test_a_failed_measurement_ends_and_keeps_the_readings():
    m = motors(2048, 2900)
    ml.LOG = calibration.FILE.with_name("log.txt")
    calibration.FILE.unlink(missing_ok=True)
    with fake.FakeClock():
        assert ml.main([], lambda: True) == 1
    assert "2048" in ml.LOG.read_text() and not calibration.FILE.exists() and not writes()


def kip1o_again(pose, answer="yes"):
    """kip1o's real readings of 2026-12-28, used again with --last."""
    ml.LOG = Path(tempfile.mkdtemp()) / "log.txt"
    ml.LOG.write_text("2026-12-28 15:26:00 kip3 {'turn': {'zero': 4072, 'lowest': 3238, 'highest': 5410}, "
                      "'bow': {'zero': 1559, 'lowest': 663, 'highest': 2507}}\n")
    calibration.FILE.unlink(missing_ok=True)
    m, asked = motors(4072, pose, (184, 3911)), []

    def ask(text):
        asked.append(text)
        return answer
    return m, ml.main(["--last"], None, ask), asked


def test_the_forward_end_is_shown_by_hand():
    for pose, end, sign in ((2490, 663, 1), (690, 2507, -1)):
        m, result, asked = kip1o_again(pose)
        assert result == 0 and len(asked) == 2 and not any(x.mem[24] for x in m.values())
        assert (m[TURN].word(6), m[TURN].word(8)) == MULTI_TURN
        j = calibration.load("kip3")
        assert (j[BOW].zero, j[BOW].sign) == (end, sign)
        low, high = j[BOW].range()
        assert 663 < low and high < 2507
        with fake.FakeClock():
            assert sm.main(lambda _: "move") == 0
    for pose, answer in ((1559, "yes"), (690, "no")):                # not at an end; setting refused
        m, result, _ = kip1o_again(pose, answer)
        assert result == 1 and not calibration.FILE.exists() and m[TURN].word(6) == 184


def test_setting_changes_only_after_yes():
    m, mo, j, _ = measure(10, 2900)
    assert not ml.allow_range(mo, j, lambda _: "no") and not writes()
    with fake.FakeClock():
        assert ml.allow_range(mo, j, lambda _: "yes")
    assert (m[TURN].word(6), m[TURN].word(8)) == MULTI_TURN and m[TURN].mem[24] == 0
    assert (m[BOW].word(6), m[BOW].word(8)) == (0, 4095)


def calibrated(home=2048, upright=2900, **kw):
    calibration.save({TURN: Joint(home, 1, -150, 150), BOW: Joint(upright, 1, -117, 21)}, "kip3", {})
    return motors(home % 4096, upright, **kw)


def goals(sid):
    out = []
    for p in fake.FakeSerial.packets:
        if p[4] == 0x83 and p[7] == sid:
            v = p[8] | p[9] << 8
            out.append(v - 65536 if v > 32767 else v)
    return out


def test_small_move_and_off():
    for home, stored in ((2048, (0, 4095)), (4117, MULTI_TURN), (10, MULTI_TURN)):
        m = calibrated(home, stored=stored)
        with fake.FakeClock():
            assert sm.main(lambda _: "move") == 0
        for sid, zero, step in ((TURN, home % 4096, 10), (BOW, 2900, 5)):
            g = goals(sid)
            assert max(g) - zero <= step * DEG + 1 and zero - min(g) <= step * DEG + 1, (sid, g)
            assert m[sid].mem[24] == 0 and m[sid].mem[73] == 7
        assert fake.goals_while_relaxed() == 0


def test_nothing_moves_without_the_word():
    calibrated()
    with fake.FakeClock():
        assert sm.main(lambda _: "") == 0
    assert not writes()


def test_from_folded_down_stays_inside():
    m = calibrated()
    put(m[BOW], round(2900 - 122.6 * DEG))
    with fake.FakeClock():
        assert sm.main(lambda _: "move") == 0
    assert min(goals(BOW)[:-1]) >= 2900 - 117 * DEG - 1


def test_stuck_motor_stops_and_relaxes():
    m = calibrated()
    m[TURN].stuck.add(36)
    m[TURN].store = lambda addr, data, f=m[TURN]: f.mem.__setitem__(slice(addr, addr + len(data)), data)
    with fake.FakeClock():
        assert sm.main(lambda _: "move") == 1
    assert not goals(BOW)[:-1] and m[TURN].mem[24] == m[BOW].mem[24] == 0


def test_overload_alarm_stops():
    m = calibrated()
    real = sm.go

    def alarm(*a):
        m[TURN].error = 0x20
        real(*a)
    sm.go = alarm
    try:
        with fake.FakeClock():
            assert sm.main(lambda _: "move") == 1
    finally:
        sm.go = real
    assert m[TURN].mem[24] == m[BOW].mem[24] == 0


def test_ctrl_c_relaxes():
    m = calibrated()
    clock = fake.FakeClock()
    clock.events = [(1.0, lambda: (_ for _ in ()).throw(KeyboardInterrupt))]
    with clock:
        try:
            sm.main(lambda _: "move")
            raise AssertionError("not interrupted")
        except KeyboardInterrupt:
            pass
    assert m[TURN].mem[24] == m[BOW].mem[24] == 0


def test_refuses_wrong_robot_and_wrong_place():
    calibrated()
    sm.socket.gethostname = lambda: "kip4"
    try:
        sm.main(lambda _: "move")
        raise AssertionError("ran with another robot's calibration")
    except SystemExit:
        pass
    finally:
        sm.socket.gethostname = lambda: "kip3"
    put(calibrated()[BOW], 3500)
    try:
        sm.main(lambda _: "move")
        raise AssertionError("ran from outside the range")
    except SystemExit:
        pass
    assert not writes()


fake.run_tests(globals())
