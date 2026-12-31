"""The newer motors (protocol 2), against pretend ones. Run on a laptop:  python3 tests/test_protocol2.py"""
import socket
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "kip")]
import fake_motors as fake                      # noqa: E402  (first: it stands in for the hardware libraries)
import calibration                              # noqa: E402
import check_motors                             # noqa: E402
import dxl_bus                                  # noqa: E402
import measure_limits as ml                     # noqa: E402
import play                                     # noqa: E402
import small_move as sm                         # noqa: E402
from calibration import Joint                   # noqa: E402
from dxl_bus2 import HEADER, DxlBus2, crc16, open_bus, packet  # noqa: E402
from motors import BOW, TURN, Motors            # noqa: E402

DEG = 4096 / 360
FILE = Path(tempfile.mkdtemp()) / "calibration.json"
calibration.load.__defaults__ = calibration.save.__defaults__ = (FILE,)
socket.gethostname = lambda: "kip3o"
log = []                                        # (instruction, id, address, data)


class Motor2:
    def __init__(self, position, mode=3):
        self.mem, self.error, self.held, self.mute = bytearray(160), 0, False, False
        self.goal_follows_when_off = False      # some versions show the position as the goal while off
        for addr, size, value in ((0, 2, 30), (6, 1, 45), (8, 1, 1), (11, 1, mode), (48, 4, 4095), (68, 1, 2),
                                  (100, 2, 885), (132, 4, position), (144, 2, 120), (146, 1, 30)):
            self.put(addr, size, value)

    def put(self, addr, size, value):
        self.mem[addr:addr + size] = value.to_bytes(size, "little", signed=value < 0)

    def get(self, addr, size=4):
        return int.from_bytes(self.mem[addr:addr + size], "little", signed=size == 4)

    @property
    def on(self):
        return self.mem[64]

    def store(self, addr, data):
        """Returns the error number."""
        if addr < 64 and self.on:
            return 7
        if addr in (112, 116):
            goal = int.from_bytes(data[-4:], "little", signed=True)
            if self.mem[11] == 3 and addr + len(data) == 120 and not self.get(52) <= goal <= self.get(48):
                return 6
        self.mem[addr:addr + len(data)] = data
        if addr == 11:
            self.put(108, 8, 0)
        if addr == 64 and data[0] and self.mem[11] == 3:
            self.put(132, 4, self.get(132) % 4096)
            if self.goal_follows_when_off:
                self.put(116, 4, self.get(132))
        if self.on and not self.held:
            self.put(132, 4, self.get(116))
        elif not self.on and self.goal_follows_when_off:
            self.put(116, 4, self.get(132))
        return 0


class Serial2(fake.FakeSerial):
    """Speaks protocol 2 only: an older ping or read gets no answer."""
    def write(self, pkt):
        assert fake.pin["level"] == 1
        if pkt[:4] != HEADER + b"\0":
            return
        assert crc16(pkt[:-2]) == pkt[-2] | pkt[-1] << 8 and len(pkt) == 7 + (pkt[5] | pkt[6] << 8), "bad packet"
        sid, inst, params = pkt[4], pkt[7], pkt[8:-2].replace(HEADER + b"\xfd", HEADER)
        addr = params[0] | params[1] << 8
        if inst == 0x83:
            size = params[2] | params[3] << 8
            for k in range(4, len(params), size + 1):
                log.append((inst, params[k], addr, params[k + 1:k + 1 + size]))
                self.motors[params[k]].store(addr, params[k + 1:k + 1 + size])
            return
        m = self.motors.get(sid)
        if m is None or m.mute:
            return
        error, data = 0, b""
        if inst == 2:
            data = bytes(m.mem[addr:addr + (params[2] | params[3] << 8)])
        else:
            log.append((inst, sid, addr, params[2:]))
            error = m.store(addr, params[2:])
        body = (bytes([0x55, error | (0x80 if m.error else 0)]) + data).replace(HEADER, HEADER + b"\xfd")
        head = HEADER + bytes([0, sid]) + (len(body) + 2).to_bytes(2, "little")
        self.inbox = head + body + crc16(head + body).to_bytes(2, "little")


dxl_bus.serial.Serial = Serial2


def motors(turn=2048, bow=2900, **kw):
    log.clear()
    Serial2.motors = {TURN: Motor2(turn, **kw), BOW: Motor2(bow)}
    return Serial2.motors


def goals(sid):
    return [int.from_bytes(d[-4:], "little", signed=True) for inst, i, addr, d in log if inst == 0x83 and i == sid]


def writes():
    return [x for x in log if x[0] in (3, 0x83)]


def test_packets_match_the_manual():
    assert packet(1, 2, (0x84, 0, 4, 0)).hex() == "fffffd000107000284000400" + "1d15"
    assert packet(1, 3, (0x74, 0, 0, 2, 0, 0)).hex() == "fffffd0001090003740000020000" + "ca89"
    both = (0x74, 0, 4, 0, 1, 0x96, 0, 0, 0, 2, 0xAA, 0, 0, 0)
    assert packet(0xFE, 0x83, both).hex() == "fffffd00fe110083" + bytes(both).hex() + "8287"
    # what kip3o's motor 1 really answered
    real = bytes.fromhex("fffffd00010700550 01e002dbf44".replace(" ", ""))
    assert crc16(real[:-2]) == real[-2] | real[-1] << 8


def test_check_reads_only():
    motors()
    with fake.FakeClock():
        assert check_motors.main() == 0
    assert not writes()


def test_a_hardware_error_is_reported():
    m = motors()
    with open_bus() as bus:
        mo = Motors(bus)
        assert mo.health()[1] == ""
        for error, stops in ((0x20, True), (0x04, True), (0x10, True), (0x08, True), (0x01, False)):
            m[BOW].error = error
            m[BOW].mem[70] = error
            assert bool(mo.health()[1]) == stops, error


def test_position_past_a_full_turn_while_off():
    for real, shown in ((2048 + 4096, 2048), (-100, 3996), (5000, 904)):
        motors(turn=real)
        with open_bus() as bus:
            assert Motors(bus).positions()[TURN] == shown


def test_speed_and_acceleration_read_back_as_written():
    motors()
    with open_bus() as bus, fake.FakeClock():
        mo = Motors(bus)
        for value in (1, 5, 20, 30, 150, 400, 1023):
            mo.write(TURN, "moving_speed", value)
        for value in (0, 5, 10, 25):
            mo.write(BOW, "goal_acceleration", value)
        mo.write(TURN, "moving_speed", 150)
    assert Serial2.motors[TURN].get(112) == 75 and Serial2.motors[BOW].get(108) == 10


def test_switching_on_never_moves_it():
    for follows in (False, True):
        for start in (2048, 5000, -100):
            m = motors(turn=start)
            m[TURN].goal_follows_when_off = m[BOW].goal_follows_when_off = follows
            with open_bus() as bus, fake.FakeClock():
                mo = Motors(bus)
                mo.torque_on(30, {TURN: 0, BOW: 0})
                assert m[TURN].on and m[TURN].get(132) == start % 4096 and m[BOW].get(132) == 2900
                assert mo.torque_off() and not m[TURN].on


def test_multi_turn_setting():
    m = motors(turn=10)
    joints = {TURN: Joint(10, 1, -150, 150), BOW: Joint(2900, 1, -117, 21)}
    with open_bus() as bus, fake.FakeClock():
        mo = Motors(bus)
        assert ml.allow_range(mo, joints, lambda _: "yes")
        mo.torque_on(30, {TURN: 0, BOW: 0})
        mo.set_limits(TURN, *joints[TURN].range())
        mo.send({TURN: -900})
        assert m[TURN].mem[11] == 4 and m[TURN].get(132) == -900 and mo.positions()[TURN] == -900
        mo.torque_off()


def test_measuring():
    m = motors(turn=2040, bow=2187)
    ends = [[(2040, 2187)], [(2040, 1147), (2040, 2296)], [(3114, 2296), (932, 2296)]]
    at, queue = ends[0][0], []
    for step in ends:
        for pose in step:
            queue += [(tuple(x + (y - x) * k / 12 for x, y in zip(at, pose)), False) for k in range(1, 13)]
            at = pose
        queue.append((at, True))

    def pressed():
        where, enter = queue.pop(0)
        for i, p in zip((TURN, BOW), where):
            m[i].put(132, 4, round(p))
        return enter
    ml.LOG = FILE.with_name("log.txt")
    with fake.FakeClock():
        assert ml.main([], pressed) == 0
    j = calibration.load("kip3o")
    assert j[BOW].sign == -1 and j[BOW].zero == 2296 and abs(j[BOW].high_deg - 96) < 0.2 and abs(j[TURN].high_deg - 84.4) < 0.2
    assert not writes()


def calibrated(turn=2048, bow=2900, **kw):
    calibration.save({TURN: Joint(2048, 1, -90, 90), BOW: Joint(1505, 1, 5, 125)}, "kip3o", {})
    return motors(turn, bow, **kw)


def test_small_move():
    for start in (2048, 2048 + 4096):
        m = calibrated(start, 2100)
        with fake.FakeClock():
            assert sm.main(lambda _: "move") == 0
        for sid, zero, step in ((TURN, 2048, 10), (BOW, 2100, 5)):
            assert goals(sid) and all(abs(g - zero) <= step * DEG + 1 for g in goals(sid)) and not m[sid].on


def test_play_every_behaviour():
    for b in play.BEHAVIOURS:
        m = calibrated(bow=1510)
        with fake.FakeClock():
            assert play.main([b, "--seconds", "20", "--speed", "2", "--size", "160"], lambda _: "move") == 0
        for sid, low, high, most in ((TURN, -90, 90, 80), (BOW, 0, 125, 45)):
            zero, g = {TURN: 2048, BOW: 1505}[sid], goals(sid)
            assert min(g) >= zero + low * DEG - 1 and max(g) <= zero + high * DEG + 1
            assert max(abs(x - y) for x, y in zip(g, g[1:])) <= most * DEG / 50 + 3
            assert not m[sid].on


def test_play_stops_when_held_in_alarm_or_silent():
    for trouble in (lambda m: setattr(m[TURN], "held", True), lambda m: (setattr(m[BOW], "error", 1), m[BOW].put(70, 1, 0x20))):
        m = calibrated()
        clock = fake.FakeClock()
        clock.events = [(15, lambda: trouble(m))]
        with clock:
            assert play.main(["scanning", "--seconds", "60"], lambda _: "move") == 1
        assert not m[TURN].on and not m[BOW].on


def test_refuses_time_based_moves_and_mixed_modes():
    m = motors()
    m[TURN].mem[10] = 4
    try:
        open_bus()
        raise AssertionError("accepted time-based moves")
    except SystemExit:
        pass


fake.run_tests(globals())
