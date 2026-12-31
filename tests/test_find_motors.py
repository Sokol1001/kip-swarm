"""find_motors.py against a pretend motor line. On a laptop:  python3 tests/test_find_motors.py"""
import contextlib
import io
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "kip")]
import fake_motors as fake                      # noqa: E402  (first: it stands in for the hardware libraries)
import find_motors as fm                        # noqa: E402
from diagnose import crc16                      # noqa: E402


class Motor:
    def __init__(self, sid, baud, protocol, low=1):
        self.sid, self.baud, self.protocol, self.send_level, self.lit = sid, baud, protocol, low, 0

    def answer(self, pkt):
        if self.protocol == 1 and pkt[2] in (self.sid, 0xFE) and pkt[:4] != b"\xff\xff\xfd\x00":
            if pkt[4] == 1:
                body = [self.sid, 2, 0]
                return bytes([255, 255, *body, ~sum(body) & 255])
            assert pkt[4:6] == bytes([3, 25]), pkt.hex()        # only the light may be written
            self.lit += 1
        if self.protocol == 2 and pkt[:4] == b"\xff\xff\xfd\x00" and pkt[4] in (self.sid, 0xFE):
            if pkt[7] == 1:
                p = bytes([255, 255, 253, 0, self.sid, 7, 0, 0x55, 0, 30, 0, 45])
                return p + crc16(p).to_bytes(2, "little")
            assert pkt[7:10] == bytes([3, 65, 0]), pkt.hex()
            self.lit += 1
        return b""


class Serial:
    motors, deaf_pi = [], False

    def __init__(self, _port, baud, timeout=0):
        self.baudrate, self.inbox, self.timeout, self.break_condition = baud, b"", timeout, False

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def fileno(self):
        return 0

    def reset_input_buffer(self):
        self.inbox = b""

    @property
    def in_waiting(self):
        return len(self.inbox)

    def read(self, n):
        out, self.inbox = self.inbox[:n], self.inbox[n:]
        return out

    def write(self, pkt):
        for m in self.motors:
            if m.baud == self.baudrate and m.send_level == fake.pin["level"]:
                heard = m.answer(pkt)
                self.inbox += b"" if self.deaf_pi else heard


def go(motors, deaf_pi=False, eyes="n"):
    Serial.motors, Serial.deaf_pi = motors, deaf_pi
    fm.serial.Serial, fm.serial.SerialException = Serial, OSError
    fm.only_user, fm.all_sent, fm.counters = lambda: None, lambda _: True, lambda _: {}
    fm.run, fm.test_serial_chip, fm.test_pins = lambda _: "", lambda: True, lambda _: True
    out = io.StringIO()
    with fake.FakeClock(), contextlib.redirect_stdout(out):
        fm.main(lambda q: "" if "Enter to" in q else eyes)
    assert fake.pin["level"] == 0
    return out.getvalue()


def test_finds_motors_the_other_tests_miss():
    for m in (Motor(7, 57_600, 1), Motor(1, 250_000, 1), Motor(2, 400_000, 2), Motor(1, 2_000_000 // 12, 1), Motor(1, 57_600, 1, 0)):
        text = go([m])
        assert f"FOUND: protocol {m.protocol}, ID {m.sid}" in text and "RESULT: The motors ANSWER" in text, text
        assert m.lit == 0


def test_silent_motors():
    text = go([])
    assert "don't reach the motors" in text
    assert "weren't seen" in go([], eyes="")


def test_a_broken_way_back():
    m = Motor(1, 57_600, 2)
    text = go([m], deaf_pi=True, eyes="y")
    assert m.lit > 10 and "HEAR us" in text, text


fake.run_tests(globals())
