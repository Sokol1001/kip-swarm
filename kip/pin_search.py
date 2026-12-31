#!/usr/bin/env python3
"""Does this board use another pin to switch between sending and listening?   python3 pin_search.py

It pings the motors once per candidate pin, both ways round. Nothing moves and no setting changes; each pin goes back
to being an input. It is the same search the lab used on its first KIP, with the exact timing.
"""
import time

import lgpio
import serial

from diagnose import EVERYONE, PORT, ping1, ping2
from timing_test import all_sent

PINS = (18, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 16, 17, 19, 20, 21, 22, 23, 24, 25, 26, 27)   # not I2C, ID or the port
BAUDS = (57_600, 1_000_000)
AFTER_S, LISTEN_S, TRIES = 100e-6, 0.03, 2


def ping(ser, chip, pin, send_level, packet, baud):
    ser.reset_input_buffer()
    lgpio.gpio_write(chip, pin, send_level)
    try:
        start = time.perf_counter()
        ser.write(packet)
        while (now := time.perf_counter()) < start + len(packet) * 10 / baud \
                or (not all_sent(ser.fileno()) and now < start + 0.1):
            pass
        end = time.perf_counter() + AFTER_S
        while time.perf_counter() < end:
            pass
    finally:
        lgpio.gpio_write(chip, pin, 1 - send_level)
    time.sleep(LISTEN_S)
    return ser.read(ser.in_waiting) if ser.in_waiting else b""


def kind(heard, packet):
    """A reply, our own packet coming straight back (an echo), or an echo followed by a reply."""
    if heard == packet:
        return "echo of our own ping"
    return "echo, then a REPLY" if heard.startswith(packet) else "REPLY or noise"


def main():
    seen = 0
    chip = lgpio.gpiochip_open(0)
    try:
        for baud in BAUDS:
            with serial.Serial(PORT, baud, timeout=0.02) as ser:
                for pin in PINS:
                    for send_level in (1, 0):
                        try:
                            lgpio.gpio_claim_output(chip, pin, 1 - send_level)
                        except lgpio.error as err:
                            print(f"  pin {pin}: in use, skipped ({err})")
                            break
                        try:
                            for name, make in (("protocol 1", ping1), ("protocol 2", ping2)):
                                for sid in (1, 2, EVERYONE):
                                    packet = make(sid)
                                    for _ in range(TRIES):
                                        heard = ping(ser, chip, pin, send_level, packet, baud)
                                        if heard:
                                            seen += 1
                                            print(f"  pin {pin}, send = {'high' if send_level else 'low'}, {baud} baud, "
                                                  f"{name}, ID {sid}: {kind(heard, packet)}: {heard[:40].hex(' ')}",
                                                  flush=True)
                                            break
                        finally:
                            lgpio.gpio_free(chip, pin)
                            lgpio.gpio_claim_input(chip, pin)
                            lgpio.gpio_free(chip, pin)
            print(f"{baud} baud: all pins tried", flush=True)
    finally:
        lgpio.gpiochip_close(chip)
    print(f"\nEND: {'something was heard' if seen else 'silence on every pin'}. Send this to Claude.")


if __name__ == "__main__":
    main()
