#!/usr/bin/env python3
"""Why don't the motors answer? Looks at the Pi's settings and calls out to any motor.   python3 diagnose.py

It only asks "who is there?" (a ping): nothing moves and no setting changes.
"""
import subprocess
import time
from pathlib import Path

PORT, DIR_PIN = "/dev/ttyAMA0", 18                                  # as on the lab's other KIPs
BAUDS = (57_600, 1_000_000, 115_200, 9_600, 2_000_000, 3_000_000, 4_000_000)
EVERYONE = 0xFE


def ping1(sid):
    """Protocol 1.0 ping."""
    body = [sid, 2, 1]
    return bytes([0xFF, 0xFF, *body, ~sum(body) & 0xFF])


def crc16(data):
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = (crc << 1 ^ 0x8005 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def ping2(sid):
    """Protocol 2.0 ping."""
    pkt = bytes([0xFF, 0xFF, 0xFD, 0, sid, 3, 0, 1])
    return pkt + crc16(pkt).to_bytes(2, "little")


def show(title, command):
    try:
        done = subprocess.run(command, shell=True, capture_output=True, text=True, timeout=10)
        text = (done.stdout + done.stderr).replace("\0", "").strip()
    except subprocess.TimeoutExpired:
        text = "(took too long)"
    print(f"[{title}]\n{text or '(nothing)'}")


def ask(ser, lgpio, chip, packet, baud, wait):
    """Send one packet and return every byte that comes back."""
    ser.reset_input_buffer()
    lgpio.gpio_write(chip, DIR_PIN, 1)
    try:
        ser.write(packet)
        end = time.perf_counter() + len(packet) * 10 / baud + 100e-6
        while time.perf_counter() < end:
            pass
    finally:
        lgpio.gpio_write(chip, DIR_PIN, 0)
    time.sleep(wait)
    return ser.read(ser.in_waiting or 1)


def call_motors():
    import lgpio
    import serial
    heard = False
    chip = lgpio.gpiochip_open(0)
    try:
        lgpio.gpio_claim_output(chip, DIR_PIN, 0)
        for baud in BAUDS:
            with serial.Serial(PORT, baud, timeout=0.02) as ser:
                for name, ping in (("protocol 1", ping1), ("protocol 2", ping2)):
                    for sid in (EVERYONE, 1, 2):
                        reply = b""
                        for _ in range(3):
                            reply = reply or ask(ser, lgpio, chip, ping(sid), baud, 0.8 if sid == EVERYONE else 0.03)
                        if reply:
                            heard = True
                            who = "everyone" if sid == EVERYONE else f"ID {sid}"
                            print(f"  {baud} baud, {name}, {who}: {reply[:60].hex(' ')}")
        lgpio.gpio_free(chip, DIR_PIN)
    finally:
        lgpio.gpiochip_close(chip)
    if not heard:
        print("  complete silence at every speed, in both protocols")


def main():
    show("model", "cat /proc/device-tree/model")
    show("board on top", "cat /proc/device-tree/hat/vendor /proc/device-tree/hat/product")
    show("running since", "uptime")
    show("power (0x0 = fine)", "vcgencmd get_throttled")
    show("setup.sh was here", "ls -l /boot/firmware/config.txt*")
    show("config.txt", "grep -vE '^[[:space:]]*(#|$)' /boot/firmware/config.txt")
    show("console", "grep -o 'console=[^ ]*' /boot/firmware/cmdline.txt")
    show("serial ports", "ls -l /dev/serial* /dev/ttyAMA* /dev/ttyS0")
    show("login console on the port", "systemctl is-active serial-getty@ttyAMA0 serial-getty@ttyS0")
    show("pins (14, 15 = data, 18 = direction)", "pinctrl get 14,15,18")
    print("[calling motors, about a minute]", flush=True)
    try:
        call_motors()
    except Exception as err:                                        # whatever it is, we want to read it
        print(f"  failed: {type(err).__name__}: {err}")
    show("pins afterwards", "pinctrl get 14,15,18")
    print("\nEND. Send all of this to Claude.")


if __name__ == "__main__":
    main()
