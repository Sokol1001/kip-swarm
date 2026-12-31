#!/usr/bin/env python3
"""Everything we can still try from software when the motors stay silent.   python3 find_motors.py

It covers what check_motors.py, diagnose.py and pin_search.py don't: whether another program holds the motors, the Pi's
own serial port, unusual speeds and timings, every ID by ping, other adapters, and whether the motors HEAR us, shown by
their own lights. No motor turns, and no saved setting changes: it only pings, and switches the lights on and off.
"""
import array
import fcntl
import subprocess
import termios
import time
from pathlib import Path

import lgpio
import serial

from diagnose import DIR_PIN, EVERYONE, PORT, crc16, ping1, ping2
from dxl_bus2 import only_user
from timing_test import all_sent

USUAL = (57_600, 1_000_000)
BAUDS = USUAL + (115_200, 9_600, 19_200, 38_400, 200_000, 222_222, 250_000, 400_000, 500_000, 2_000_000, 2_250_000,
                 2_500_000, 3_000_000)
ODD = tuple(b for v in range(255) if (b := 2_000_000 // (v + 1)) not in BAUDS)       # every speed an older motor can hold
# (wait before the first byte, wait after the last one) before listening: slow boards, and motors that answer at once
TIMINGS = ((0, 100e-6), (5e-3, 100e-6), (0, 0), (0, 1e-3), (5e-3, 0))
LISTEN_S = 0.02
LOOP = 0x8000               # TIOCM_LOOP: the serial chip hears itself, inside the Pi
COUNTERS = 0x545D           # TIOCGICOUNT
NAMES = {4: "bytes heard", 5: "bytes sent", 6: "garbled", 7: "lost", 9: "line held low"}


def led1(on):
    """Protocol 1: everyone, light on or off (register 25, not a saved setting)."""
    body = [EVERYONE, 4, 3, 25, on]
    return bytes([0xFF, 0xFF, *body, ~sum(body) & 0xFF])


def led2(on):
    """Protocol 2: the same (register 65, not a saved setting)."""
    pkt = bytes([0xFF, 0xFF, 0xFD, 0, EVERYONE, 6, 0, 3, 65, 0, on])
    return pkt + crc16(pkt).to_bytes(2, "little")


def reply(heard):
    """'protocol 1, ID 5' if these bytes hold a motor's answer to a ping, else None."""
    for i in range(len(heard)):
        p = heard[i:i + 6]
        if len(p) == 6 and p[:2] == b"\xff\xff" and p[2] < 0xFE and p[3] == 2 and ~sum(p[2:5]) & 0xFF == p[5] and p[4] != 1:
            return f"protocol 1, ID {p[2]}"
        p = heard[i:i + 14]
        if len(p) == 14 and p[:4] == b"\xff\xff\xfd\x00" and p[7] == 0x55 and crc16(p[:12]) == p[12] | p[13] << 8:
            return f"protocol 2, ID {p[4]}, model {p[9] | p[10] << 8}"
    return None


class Line:
    """The motor line, with every byte that comes back kept."""
    def __init__(self, chip, port=PORT, pin=DIR_PIN):
        self.chip, self.port, self.pin = chip, port, pin
        self.found, self.noise = {}, {}

    def direction(self, level):
        if self.pin is not None:
            lgpio.gpio_write(self.chip, self.pin, level)

    def ask(self, ser, packet, send=1, before=0.0, after=100e-6, listen=LISTEN_S):
        ser.reset_input_buffer()
        self.direction(send)
        try:
            time.sleep(before)
            start = time.perf_counter()
            ser.write(packet)
            took = len(packet) * 10 / ser.baudrate
            while (now := time.perf_counter()) < start + took or (not all_sent(ser.fileno()) and now < start + took + 0.1):
                pass
            while time.perf_counter() < now + after:
                pass
        finally:
            self.direction(1 - send)
        if not listen:
            return b""
        time.sleep(listen)
        return ser.read(ser.in_waiting) if ser.in_waiting else b""

    def ping(self, ser, sid, how, **timing):
        for make in (ping1, ping2):
            packet = make(sid)
            heard = self.ask(ser, packet, **timing)
            if not heard:
                continue
            who, where = reply(heard), f"{ser.baudrate} baud, {how}"
            if who and who not in self.found:
                self.found[who] = where
                print(f"  FOUND: {who} at {where}", flush=True)
            elif not who:
                what = "only an echo of our own message" if heard == packet else f"noise: {heard[:16].hex(' ')}"
                if (what, how) not in self.noise and len(self.noise) < 12:
                    self.noise[what, how] = where
                    print(f"  {what} at {where}", flush=True)


def run(command):
    try:
        done = subprocess.run(command, shell=True, capture_output=True, text=True, timeout=10)
        return (done.stdout + done.stderr).strip()
    except subprocess.TimeoutExpired:
        return "(took too long)"


def counters(ser):
    seen = array.array("i", [0] * 20)
    fcntl.ioctl(ser.fileno(), COUNTERS, seen)
    return {name: seen[i] for i, name in NAMES.items()}


def test_serial_chip():
    """True if the Pi's serial chip hears itself. This happens inside the chip: nothing goes to the board."""
    good = []
    for baud in USUAL:
        with serial.Serial(PORT, baud, timeout=0.2) as ser:
            bits = array.array("i", [LOOP])
            fcntl.ioctl(ser.fileno(), termios.TIOCMBIS, bits)
            try:
                ser.reset_input_buffer()
                text = bytes(range(0, 250, 5))
                ser.write(text)
                good.append(ser.read(len(text)) == text)
            finally:
                fcntl.ioctl(ser.fileno(), termios.TIOCMBIC, bits)
    return all(good)


def test_pins(line):
    """What the Pi's send and receive pins show while we hold the send pin low, in both directions."""
    seen = {}
    with serial.Serial(PORT, USUAL[0], timeout=0.02) as ser:
        for direction in (0, 1):
            for held in (False, True):
                line.direction(direction)
                ser.break_condition = held
                time.sleep(0.05)
                levels = ["low" if "| lo" in run(f"pinctrl get {pin}") else "high" for pin in (14, 15)]
                seen[direction, held] = levels
                print(f"  direction pin {'high' if direction else 'low '}, sending {'low ' if held else 'rest'}: "
                      f"send pin {levels[0]}, receive pin {levels[1]}")
            ser.break_condition = False
    line.direction(0)
    return all(seen[d, True][0] == "low" and seen[d, False][0] == "high" for d in (0, 1))


def search(line):
    for baud in BAUDS:
        try:
            with serial.Serial(line.port, baud, timeout=0.02) as ser:
                for send in (1, 0) if line.pin is not None else (1,):
                    for before, after in TIMINGS:
                        how = f"send = {'high' if send else 'low'}, timing {before * 1000:g}/{after * 1000:g} ms"
                        for sid in (1, 2, EVERYONE):
                            line.ping(ser, sid, how, send=send, before=before, after=after)
        except (serial.SerialException, ValueError, OSError, termios.error) as err:
            print(f"  {baud} baud isn't possible here ({err})")
    for baud in ODD:
        try:
            with serial.Serial(line.port, baud, timeout=0.02) as ser:
                for sid in (1, 2, EVERYONE):
                    line.ping(ser, sid, "odd speed")
        except (serial.SerialException, ValueError, OSError, termios.error):
            pass
    line.direction(0)


def search_ids(line):
    for baud in USUAL:
        with serial.Serial(line.port, baud, timeout=0.02) as ser:
            for sid in range(253):
                line.ping(ser, sid, "every ID", listen=0.008)
            ser.timeout = 1
            for make in (ping1, ping2):                 # with everyone called at once, high IDs answer last
                if who := reply(line.ask(ser, make(EVERYONE), listen=0.9)):
                    line.found.setdefault(who, f"{baud} baud, everyone called")


def blink(line, bauds, seconds, send=1):
    """Every motor that hears this switches its light on and off, once a second."""
    for baud in bauds:
        with serial.Serial(line.port, baud, timeout=0.02) as ser:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                for on in (1, 0):
                    for make in (led1, led2):
                        line.ask(ser, make(on), send=send, before=1e-3, listen=0)
                        time.sleep(0.01)
                    time.sleep(0.45)
    line.direction(0)


def test_lights(line, ask):
    """'yes', 'no' or 'could not see'."""
    print("  The motors have a small red light on their case. Look for it through the gaps in KIP's base, best in\n"
          "  the dark; a phone camera held close can help. If they hear us, it now blinks once a second.")
    seen = "no"
    for name, bauds, seconds, send in (("the usual speed", USUAL[:1], 12, 1), ("all other speeds", BAUDS[1:], 3, 1),
                                       ("the direction pin the other way round", USUAL, 5, 0)):
        ask(f"  Press Enter to blink at {name} ({len(bauds) * seconds} seconds). ")
        blink(line, bauds, seconds, send)
        answer = ask("  Did a light blink? y = yes, n = no, Enter = couldn't see: ").strip().lower()[:1]
        if answer == "y":
            return f"yes, at {name}"
        if answer != "n":
            seen = "could not see"
    return seen


def other_ports(chip):
    found = {}
    ports = [p for pattern in ("ttyUSB*", "ttyACM*") for p in sorted(Path("/dev").glob(pattern))]
    print("  " + (", ".join(map(str, ports)) or "none"))
    for port in ports:
        line = Line(chip, str(port), None)
        search(line)
        found.update(line.found)
    return found


def verdict(found, noise, chip_ok, pins_ok, lights):
    if found:
        return "The motors ANSWER. The way they do it is listed above."
    if not chip_ok:
        return "The Pi's own serial port fails its self-test: a fault in the Pi or its settings, not in the motors."
    if not pins_ok:
        return "The Pi's send pin doesn't follow the serial port: a fault in the Pi, or the board holds that pin."
    if lights.startswith("yes"):
        return "The motors HEAR us, but no answer comes back: the fault is on the way back, in the board or the Pi's receive pin."
    if noise:
        return "Something comes back, but not a proper answer: a bad connection, or a kind of motor we don't know."
    return ("The Pi sends properly, and nothing came back at any speed, timing or ID. "
            + ("No light blinked either, so the messages don't reach the motors: board, cable or motors."
               if lights == "no" else "The lights weren't seen, so we don't know yet if the motors hear us."))


def main(ask=input):
    print("[1. another program using the motors]")
    only_user()
    others = run(f"fuser {PORT} 2>/dev/null; pgrep -af 'agent.py|kip_|dance' | grep -v find_motors")
    print("  " + (others.replace("\n", "\n  ") or "none"))
    chip = lgpio.gpiochip_open(0)
    try:
        lgpio.gpio_claim_output(chip, DIR_PIN, 0)
        line = Line(chip)
        print("[2. the Pi's serial chip hears itself]")
        try:
            chip_ok = test_serial_chip()
            print("  " + ("good" if chip_ok else "FAILED"))
        except OSError as err:
            chip_ok = True
            print(f"  couldn't test it ({err})")
        print("[3. the Pi's pins]")
        pins_ok = test_pins(line)
        print(f"[4. {len(BAUDS) + len(ODD)} speeds, {len(TIMINGS)} timings, direction pin both ways: about two minutes]", flush=True)
        search(line)
        print("[5. every ID from 0 to 252, by ping]", flush=True)
        search_ids(line)
        try:
            with serial.Serial(PORT, USUAL[0]) as ser:
                print("  counted by the Pi:", ", ".join(f"{k} {v}" for k, v in counters(ser).items()))
        except OSError as err:
            print(f"  the Pi doesn't keep count ({err})")
        print("[6. adapters on USB]")
        line.found.update(other_ports(chip))
        lights = "not needed"
        if not line.found:
            print("[7. do the motors hear us?]")
            lights = test_lights(line, ask)
        print("\nRESULT:", verdict(line.found, line.noise, chip_ok, pins_ok, lights))
        print("Lights:", lights)
        for who, where in line.found.items():
            print(f"  {who}: {where}")
    finally:
        try:
            lgpio.gpio_write(chip, DIR_PIN, 0)
            lgpio.gpio_free(chip, DIR_PIN)
        finally:
            lgpio.gpiochip_close(chip)
    print("\nEND. Send all of this to Claude.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped by you.")
