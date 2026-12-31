#!/usr/bin/env python3
"""Is the Pi switching from sending to listening at the right moment?   python3 timing_test.py

It pings the motors with many different switching moments and measures when sending really ends.
A ping only asks "who is there?": nothing moves and no setting changes.
"""
import array
import fcntl
import time

import lgpio
import serial

from diagnose import DIR_PIN, EVERYONE, PORT, ping1, ping2

BAUDS = (57_600, 1_000_000, 115_200)
AFTER_US = (0, 20, 50, 100, 200, 400, 800, 1500, 3000)      # switch this long after the last bit has left
TRIES = 5
LISTEN_S = 0.05                                             # a motor normally answers within about 0.002 s
TIOCSERGETLSR, EMPTY = 0x5459, 1                            # asks the serial port: has everything really been sent?


def all_sent(fd):
    answer = array.array("i", [0])
    fcntl.ioctl(fd, TIOCSERGETLSR, answer, True)
    return bool(answer[0] & EMPTY)


def ping(ser, chip, packet, baud, after_us):
    """Returns (bytes heard, microseconds from write to really sent)."""
    ser.reset_input_buffer()
    lgpio.gpio_write(chip, DIR_PIN, 1)
    try:
        start = time.perf_counter()
        ser.write(packet)
        shortest = start + len(packet) * 10 / baud          # it can't be finished sooner than this
        while (now := time.perf_counter()) < shortest or (not all_sent(ser.fileno()) and now < start + 0.1):
            pass
        sent = time.perf_counter()
        while time.perf_counter() < sent + after_us / 1e6:
            pass
    finally:
        lgpio.gpio_write(chip, DIR_PIN, 0)
    time.sleep(LISTEN_S)
    return ser.read(ser.in_waiting) if ser.in_waiting else b"", (sent - start) * 1e6


def main():
    heard = 0
    chip = lgpio.gpiochip_open(0)
    try:
        lgpio.gpio_claim_output(chip, DIR_PIN, 0)
        for baud in BAUDS:
            took = []
            with serial.Serial(PORT, baud, timeout=0.02) as ser:
                for after in AFTER_US:
                    for name, make in (("protocol 1", ping1), ("protocol 2", ping2)):
                        for sid in (1, 2, EVERYONE):
                            replies = []
                            for _ in range(TRIES):
                                reply, us = ping(ser, chip, make(sid), baud, after)
                                if name == "protocol 1":
                                    took.append(us)
                                if reply:
                                    replies.append(reply)
                            if replies:
                                heard += 1
                                who = "everyone" if sid == EVERYONE else f"ID {sid}"
                                print(f"  HEARD at {baud} baud, {name}, {who}, switching {after} us after sending: "
                                      f"{len(replies)}/{TRIES}, {replies[0][:40].hex(' ')}", flush=True)
            took.sort()
            print(f"{baud} baud: sending should take {6 * 10 / baud * 1e6:.0f} us; measured {took[0]:.0f} to "
                  f"{took[-1]:.0f}, usually {took[len(took) // 2]:.0f}. The normal code switches at "
                  f"{6 * 10 / baud * 1e6 + 100:.0f} us.", flush=True)
        lgpio.gpio_free(chip, DIR_PIN)
    finally:
        lgpio.gpiochip_close(chip)
    print("\nEND:", "some replies were heard." if heard else "no reply at any switching moment.", "Send this to Claude.")


if __name__ == "__main__":
    main()
