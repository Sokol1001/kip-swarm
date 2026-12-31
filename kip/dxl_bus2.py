"""The motor bus for MX-28s with the newer motor software (Dynamixel protocol 2.0), and open_bus(), which picks the
right one of the two.

DxlBus2 looks exactly like Roy's DxlBus from the outside: the same names, and the same units as the older motors. So
everything built on it (motors.py, the measuring, the behaviours) works on both kinds without knowing which it has.
Register addresses and units: ROBOTIS e-manual, MX-28 (2.0).
"""
import fcntl
import time
from pathlib import Path

import dxl_bus
from dxl_bus import DxlBus
from motors import IDS

OLD, NEW = 29, 30           # model numbers: MX-28 with protocol 1.0, and with protocol 2.0
SINGLE_TURN, MANY_TURNS = 3, 4      # operating modes; many turns = what the older motors call multi-turn

# name in dxl_bus.REG -> (address, size) here
REG2 = {
    "model": (0, 2), "firmware": (6, 1), "id": (7, 1), "baud": (8, 1), "drive_mode": (10, 1), "mode": (11, 1),
    "ccw_limit": (48, 4), "cw_limit": (52, 4), "alarm_shutdown": (63, 1), "torque_enable": (64, 1), "led": (65, 1),
    "status_return": (68, 1), "hardware_error": (70, 1), "torque_limit": (100, 2), "goal_acceleration": (108, 4),
    "moving_speed": (112, 4), "goal_position": (116, 4), "moving": (122, 1), "present_position": (132, 4),
    "voltage": (144, 2), "temperature": (146, 1),
}
# one old unit in new units: speed 0.114 -> 0.229 rpm, acceleration 8.583 -> 21.458 deg/s^2
SCALE = {"moving_speed": 0.114 / 0.229, "goal_acceleration": 8.583 / 21.4577}
# hardware errors -> the older motors' alarm bits. Encoder faults and electrical shock count as overload: stop.
HARDWARE = {0x01: 0x01, 0x04: 0x04, 0x08: 0x20, 0x10: 0x20, 0x20: 0x20}
HEADER = b"\xff\xff\xfd"


def crc16(data):
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = (crc << 1 ^ 0x8005 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def packet(sid, inst, params=b""):
    body = (bytes([inst]) + bytes(params)).replace(HEADER, HEADER + b"\xfd")        # a header inside the data is marked
    head = HEADER + bytes([0, sid]) + (len(body) + 2).to_bytes(2, "little")
    return head + body + crc16(head + body).to_bytes(2, "little")


def signed16(value):
    return value - 0x10000 if value >= 0x8000 else value

LOCK_FILE = Path(__file__).with_name(".motors.lock")
_lock = None


class DxlBus2(DxlBus):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._mode = {}         # {id: operating mode}
        self._pairs = {}        # {(id, name): {old-unit value: new-unit value}}, so reading back gives what was written

    # --- packets ---
    def _send(self, sid, inst, params=()):
        pkt = packet(sid, inst, bytes(params))
        self.ser.reset_input_buffer()
        dxl_bus.lgpio.gpio_write(self.h, self.dir_pin, 1)
        try:
            self.ser.write(pkt)
            end = time.perf_counter() + len(pkt) * 10 / self.baud + 100e-6
            while time.perf_counter() < end:
                pass
        finally:
            dxl_bus.lgpio.gpio_write(self.h, self.dir_pin, 0)

    def _status(self, sid):
        """(data, True if the motor reports a hardware error)"""
        head = self.ser.read(7)
        if len(head) < 7 or head[:5] != HEADER + bytes([0, sid]):
            raise IOError(f"ID {sid}: no/short status ({head.hex(' ') or 'nothing'})")
        rest = self.ser.read(min(64, head[5] | head[6] << 8))
        if len(rest) < 4 or crc16(head + rest[:-2]) != rest[-2] | rest[-1] << 8:
            raise IOError(f"ID {sid}: bad reply {(head + rest).hex(' ')}")
        body = rest[:-2].replace(HEADER + b"\xfd", HEADER)
        if body[0] != 0x55 or body[1] & 0x7F:
            raise IOError(f"ID {sid}: error {body[1] & 0x7F}")
        return body[2:], bool(body[1] & 0x80)

    def _read_raw(self, sid, name, tries=3):
        addr, size = REG2[name]
        for attempt in range(tries):
            try:
                self._send(sid, 0x02, (addr, 0, size, 0))
                data, alert = self._status(sid)
                if len(data) != size:
                    raise IOError(f"ID {sid}: {len(data)} bytes instead of {size}")
                break
            except IOError:
                if attempt == tries - 1:
                    raise
        if name == "hardware_error":
            return data[0]
        if alert:
            self._note_alarms(sid, self._alarm_bits(sid))
        else:
            self.alarms[sid] = 0
        return int.from_bytes(data, "little")

    def _alarm_bits(self, sid):
        try:
            error = self._read_raw(sid, "hardware_error")
        except IOError:
            return 0x20                     # it says something is wrong and won't say what: stop
        bits = 0
        for there, here in HARDWARE.items():
            bits |= here if error & there else 0
        return bits or 0x20

    def _write_raw(self, sid, name, raw):
        addr, size = REG2[name]
        self._send(sid, 0x03, (addr, 0, *(raw & (1 << 8 * size) - 1).to_bytes(size, "little")))
        self.ser.read(11)                   # these motors answer writes too: wait for it, so nothing collides

    # --- the same names and units as DxlBus ---
    def _operating_mode(self, sid, tries=3):
        if sid not in self._mode:
            self._mode[sid] = self._read_raw(sid, "mode", tries)
        return self._mode[sid]

    def read(self, sid, name, tries=3):
        if name in ("cw_limit", "ccw_limit"):
            mode = self._operating_mode(sid, tries)
            if mode == MANY_TURNS:
                return 4095                 # how the older motors say multi-turn
            if mode != SINGLE_TURN:
                raise IOError(f"ID {sid}: operating mode {mode} isn't a position mode")
            return self._read_raw(sid, name, tries)
        raw = self._read_raw(sid, name, tries)
        if name == "present_position":
            # Switched off, a single-turn motor keeps counting past 4095; switched on, it starts again at 0..4095.
            return raw % 4096 if self._operating_mode(sid, tries) == SINGLE_TURN else raw & 0xFFFF
        if name == "goal_position":
            return self._read_goal(sid, raw)
        if name in SCALE:
            pairs = self._pairs.setdefault((sid, name), {})
            for value, new in pairs.items():
                if new == raw:
                    return value
            value = round(raw / SCALE[name])
            pairs[value] = raw
            return value
        return raw

    def _read_goal(self, sid, raw):
        """While a motor is off, some versions show its position as its goal instead of the goal we wrote. Both are
        safe to switch on (we only ever write the position it is at), so count that as written."""
        asked = self._pairs.get((sid, "goal_position"))
        if asked is not None and raw & 0xFFFF != asked and not self._read_raw(sid, "torque_enable"):
            here = self._read_raw(sid, "present_position")
            if all(abs((x - here + 2048) % 4096 - 2048) <= 12 for x in (raw, asked)):
                return asked
        return raw & 0xFFFF

    def write(self, sid, name, value):
        raw = value
        if name in ("cw_limit", "ccw_limit"):
            if name == "cw_limit":          # written first; 4095 there means multi-turn
                self._mode[sid] = MANY_TURNS if value == 4095 else SINGLE_TURN
                self._write_raw(sid, "mode", self._mode[sid])
            if self._mode.get(sid) == MANY_TURNS:
                return
        elif name == "goal_position":
            raw = signed16(value)
            self._pairs[sid, name] = value & 0xFFFF
        elif name in SCALE:
            pairs = self._pairs.setdefault((sid, name), {})
            raw = pairs.get(value, max(1, round(value * SCALE[name])) if value else 0)      # 0 = no limit, on both kinds
            self._pairs[sid, name] = {value: raw, **{v: r for v, r in pairs.items() if r != raw}}
        self._write_raw(sid, name, raw)

    def sync_write(self, name, rows):
        """Goals for several motors, and optionally speeds, in one packet: the same rows as DxlBus.sync_write."""
        if name != "goal_position":
            raise ValueError(f"sync_write only sends goals here, not {name}")
        speeds = len(next(iter(rows.values()))) == 4
        addr, size = (112, 8) if speeds else (116, 4)           # here the speed sits just before the goal
        params = bytearray([addr, 0, size, 0])
        for sid, data in rows.items():
            params.append(sid)
            if speeds:
                params += max(1, round((data[2] | data[3] << 8) * SCALE["moving_speed"])).to_bytes(4, "little")
            params += signed16(data[0] | data[1] << 8).to_bytes(4, "little", signed=True)
        self._send(0xFE, 0x83, params)


def answers(bus, sid):
    """The motor's model number, or None if it's silent."""
    try:
        return bus.read(sid, "model", tries=2)
    except IOError:
        return None


def only_user():
    """Make sure no other program on this robot is using the motors. The lock goes when this program ends."""
    global _lock
    if _lock is None:
        _lock = open(LOCK_FILE, "a")
    try:
        fcntl.flock(_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit("Another program is using this KIP's motors. Stop it first.") from None


def open_bus():
    """The bus this robot's motors speak, open and ready. If nobody answers it's the older kind."""
    only_user()
    with DxlBus() as bus:
        old = [answers(bus, i) for i in IDS]
    bus = DxlBus2()
    try:
        new = [answers(bus, i) for i in IDS]
        if any(new) and not any(old):
            for i in IDS:
                if new[IDS.index(i)] and bus._read_raw(i, "drive_mode") & 4:
                    raise SystemExit(f"Motor {i} is set to time-based moves, which this code doesn't handle. Tell Claude.")
            return bus
    except BaseException:
        bus.close()
        raise
    bus.close()
    if any(new) and any(old):
        raise SystemExit("One motor speaks protocol 1 and the other protocol 2, so they can't move together. Tell Claude.")
    return DxlBus()
