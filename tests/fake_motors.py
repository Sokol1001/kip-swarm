"""Two pretend MX-28s on a pretend serial port, and a pretend clock, so the real driver can be tested on the laptop.

Import this BEFORE dxl_bus or motors: it stands in for the `serial` and `lgpio` libraries. Never deploy it to a robot.
"""
import contextlib
import io
import sys
import time
import types

pin = {"level": 0}                  # GPIO18: 1 = the Pi sends, 0 = it listens


class FakeMotor:
    def __init__(self, cw, ccw, position):
        self.mem = bytearray(80)
        for addr, value in ((6, cw), (8, ccw), (36, position & 0xFFFF)):
            self.mem[addr:addr + 2] = value.to_bytes(2, "little")
        self.mem[43], self.mem[73] = 40, 7          # 40 C, acceleration 7
        self.stuck = set()                          # addresses that ignore writes
        self.mute = set()                           # addresses that don't answer reads
        self.error = 0                              # error byte in every reply

    def word(self, addr):
        return self.mem[addr] | self.mem[addr + 1] << 8

    def store(self, addr, data):
        if addr in self.stuck:
            return
        if addr == 30:                              # refuses goals outside its stored limits
            low, high = self.word(6), self.word(8)
            if (low, high) != (4095, 4095) and not low <= data[0] | data[1] << 8 <= high:
                return
        self.mem[addr:addr + len(data)] = data
        if addr == 30 and self.mem[24]:             # with torque on it is at its goal at once (a real one takes time)
            self.mem[36:38] = data[:2]


class FakeSerial:
    motors, lose, packets = {}, 0, []

    def __init__(self, *_, **__):
        self.inbox = b""

    def reset_input_buffer(self):
        self.inbox = b""

    def close(self):
        pass

    def read(self, n):
        assert pin["level"] == 0, "read while GPIO18 is still set to send"
        out, self.inbox = self.inbox[:n], self.inbox[n:]
        return out

    def write(self, pkt):
        assert pin["level"] == 1, "wrote without setting GPIO18 to send"
        if pkt[:4] == b"\xff\xff\xfd\x00":          # protocol 2: these older motors ignore it
            return
        assert pkt[:2] == b"\xff\xff" and pkt[3] == len(pkt) - 4 and sum(pkt[2:]) & 0xFF == 0xFF, "bad packet"
        FakeSerial.packets.append(bytes(pkt))
        if FakeSerial.lose:
            FakeSerial.lose -= 1
            return
        sid, inst, params = pkt[2], pkt[4], pkt[5:-1]
        if sid != 0xFE and sid not in self.motors:
            return
        if inst == 0x02:                            # READ: the only instruction that gets a reply
            if params[0] in self.motors[sid].mute:
                return
            data = self.motors[sid].mem[params[0]:params[0] + params[1]]
            body = bytes([sid, len(data) + 2, self.motors[sid].error, *data])
            self.inbox = b"\xff\xff" + body + bytes([~sum(body) & 0xFF])
        elif inst == 0x03:                          # WRITE
            self.motors[sid].store(params[0], params[1:])
        elif inst == 0x83:                          # SYNC_WRITE
            addr, size = params[:2]
            for k in range(2, len(params), size + 1):
                self.motors[params[k]].store(addr, params[k + 1:k + 1 + size])


sys.modules["serial"] = types.SimpleNamespace(Serial=FakeSerial)
sys.modules["lgpio"] = types.SimpleNamespace(
    gpiochip_open=lambda _: 0, gpio_claim_output=lambda *_: 0, gpio_free=lambda *_: 0,
    gpiochip_close=lambda _: 0, gpio_write=lambda _h, _p, level: pin.update(level=level))


def kip1_motors(turn=-20, bow=1953):
    """kip1: the turn motor is multi-turn (both stored limits 4095)."""
    return _connect(FakeMotor(4095, 4095, turn), FakeMotor(0, 4095, bow))


def kip2_motors(turn=2000, bow=2200):
    return _connect(FakeMotor(1037, 3668, turn), FakeMotor(959, 2406, bow))


def _connect(turn, bow):
    FakeSerial.motors = {1: turn, 2: bow}
    FakeSerial.lose, FakeSerial.packets = 0, []
    return FakeSerial.motors


def goals_while_relaxed():
    """How many goals were streamed while a motor had torque off."""
    on, count = {1: 0, 2: 0}, 0
    for p in FakeSerial.packets:
        if p[4] == 0x03 and p[5] == 24:
            on[p[2]] = p[6]
        count += p[4] == 0x83 and not all(on.values())
    return count


class FakeClock:
    """While active, time.sleep() returns at once and moves the clock forward instead."""
    def __init__(self, now=1_800_000_000.0):
        self.now, self.spin = now, 0.0
        self.start, self.events = now, []                         # events: (seconds from the start, what to do)

    def sleep(self, seconds):
        self.now += seconds
        while self.events and self.now - self.start >= self.events[0][0]:
            self.events.pop(0)[1]()

    def perf_counter(self):                                       # ends the driver's busy-wait straight away
        self.spin += 1.0
        return self.spin

    def __enter__(self):
        self.real = time.time, time.sleep, time.perf_counter, time.localtime, time.monotonic
        time.time, time.sleep, time.perf_counter = lambda: self.now, self.sleep, self.perf_counter
        time.localtime, time.monotonic = lambda: self.real[3](self.now), lambda: self.now
        return self

    def __exit__(self, *_):
        time.time, time.sleep, time.perf_counter, time.localtime, time.monotonic = self.real


def run_tests(namespace):
    """Run every test_* function, print one line each, and exit with an error if any failed."""
    failed = 0
    for name, test in list(namespace.items()):
        if name.startswith("test_"):
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    test()
                print("ok  ", name)
            except (Exception, KeyboardInterrupt) as err:
                failed += 1
                print("FAIL", name, type(err).__name__, err)
    print("OK" if not failed else f"{failed} failing")
    sys.exit(failed > 0)
