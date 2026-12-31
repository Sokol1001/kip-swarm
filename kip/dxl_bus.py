#!/usr/bin/env python3
"""Minimal Dynamixel Protocol 1.0 bus for the Butter HAT (no SDK needed).

/dev/ttyAMA0, 57600 baud, direction pin BCM GPIO18 (HIGH send / LOW listen),
switched back with a timed busy-wait (ser.flush() returns too late).
Run directly for a read-only status dump of IDs 1 and 2.
"""
import time

import lgpio
import serial

# MX-28 Protocol 1 control table: name -> (address, size)
REG = {
    "model": (0, 2), "firmware": (2, 1), "id": (3, 1), "baud": (4, 1),
    "cw_limit": (6, 2), "ccw_limit": (8, 2), "max_torque": (14, 2),
    "status_return": (16, 1), "alarm_shutdown": (18, 1),
    "torque_enable": (24, 1), "led": (25, 1), "goal_position": (30, 2),
    "moving_speed": (32, 2), "torque_limit": (34, 2), "present_position": (36, 2),
    "present_speed": (38, 2), "present_load": (40, 2), "voltage": (42, 1),
    "temperature": (43, 1), "moving": (46, 1),
    "goal_acceleration": (73, 1),   # 0 = no limit; unit ~8.583 deg/s^2
}

# Error byte of a status reply. An alarm describes the motor's condition and the data in the reply is still good;
# the other bits mean our packet was rejected.
ALARMS = {0x01: "voltage out of range", 0x02: "angle limit", 0x04: "overheating", 0x20: "overload"}
ALARM_LOG_S = 60                    # print each motor's alarm at most this often


def _chk(body):
    return (~sum(body)) & 0xFF


class DxlBus:
    def __init__(self, port="/dev/ttyAMA0", baud=57_600, dir_pin=18):
        self.baud, self.dir_pin = baud, dir_pin
        self.alarms = {}                    # {id: alarm bits in its latest reply}, 0 = none
        self._alarm_printed = {}            # {(id, bit): when}
        self.ser = serial.Serial(port, baud, timeout=0.02)
        self.h = lgpio.gpiochip_open(0)
        lgpio.gpio_claim_output(self.h, dir_pin, 0)

    def close(self):
        try:
            lgpio.gpio_write(self.h, self.dir_pin, 0)
            lgpio.gpio_free(self.h, self.dir_pin)
            lgpio.gpiochip_close(self.h)
        finally:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _send(self, sid, inst, params=()):
        body = [sid, len(params) + 2, inst, *params]
        pkt = bytes([0xFF, 0xFF, *body, _chk(body)])
        self.ser.reset_input_buffer()
        lgpio.gpio_write(self.h, self.dir_pin, 1)
        try:
            self.ser.write(pkt)
            end = time.perf_counter() + len(pkt) * 10 / self.baud + 100e-6
            while time.perf_counter() < end:
                pass
        finally:
            lgpio.gpio_write(self.h, self.dir_pin, 0)

    def _status(self, sid, nparams, retries_left=0):
        want = 6 + nparams
        buf = self.ser.read(want)
        i = buf.find(bytes([0xFF, 0xFF, sid]))
        if i < 0 or len(buf) < i + want:
            raise IOError(f"ID {sid}: no/short status ({buf.hex(' ') or 'nothing'})")
        pkt = buf[i:i + want]
        if _chk(pkt[2:-1]) != pkt[-1]:
            raise IOError(f"ID {sid}: bad checksum {pkt.hex(' ')}")
        self._note_alarms(sid, pkt[4])
        if pkt[4] & ~sum(ALARMS):
            raise IOError(f"ID {sid}: error byte 0x{pkt[4]:02x}")
        return pkt[5:-1]

    def _note_alarms(self, sid, error):
        self.alarms[sid] = error & sum(ALARMS)
        now = time.monotonic()
        for bit, name in ALARMS.items():
            if error & bit and now - self._alarm_printed.get((sid, bit), -ALARM_LOG_S) >= ALARM_LOG_S:
                self._alarm_printed[sid, bit] = now
                print(f"MOTOR ALARM: ID {sid}: {name}", flush=True)

    def read(self, sid, name, tries=3):
        addr, size = REG[name]
        for attempt in range(tries):
            try:
                self._send(sid, 0x02, (addr, size))
                d = self._status(sid, size)
                return d[0] if size == 1 else d[0] | d[1] << 8
            except IOError:
                if attempt == tries - 1:
                    raise

    def write(self, sid, name, value):
        """Write without waiting for a reply (Status Return Level may be 1)."""
        addr, size = REG[name]
        data = (value & 0xFF,) if size == 1 else (value & 0xFF, value >> 8 & 0xFF)
        self._send(sid, 0x03, (addr, *data))
        time.sleep(0.002)

    def sync_write(self, name, rows):
        """One packet for several motors: rows = {id: bytes to write, starting at register `name`}.

        Broadcast, so nobody replies: it returns once the packet is sent and never waits."""
        size = len(next(iter(rows.values())))
        params = [REG[name][0], size]
        for sid, data in rows.items():
            params += [sid, *data]
        self._send(0xFE, 0x83, params)


def write_verified(bus, sid, name, value, tries=5):
    """Write, then read back until it sticks (writes get no status reply)."""
    for _ in range(tries):
        bus.write(sid, name, value)
        time.sleep(0.01)
        try:
            if bus.read(sid, name) == value:
                return True
        except IOError:
            pass
    return False


def dump(bus, sid):
    out = {}
    for name in ("model", "firmware", "baud", "cw_limit", "ccw_limit", "status_return",
                 "alarm_shutdown", "torque_enable", "moving_speed", "torque_limit",
                 "present_position", "voltage", "temperature"):
        out[name] = bus.read(sid, name)
    out["angle_deg"] = round(out["present_position"] * 360 / 4096, 1)
    out["voltage"] = out["voltage"] / 10
    return out


if __name__ == "__main__":
    with DxlBus() as bus:
        for sid in (1, 2):
            print(f"ID {sid}:", dump(bus, sid))
