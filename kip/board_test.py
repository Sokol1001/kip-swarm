#!/usr/bin/env python3
"""Does the Butter board react to the Pi's direction pin?   python3 board_test.py

It weakly pulls the Pi's receive pin down, then up, and looks whether something on the board holds it. In listen mode
the board should hold it high; in send mode it should let go. Nothing is sent to the motors and nothing moves.
"""
import subprocess
import time

RX, DIRECTION = 15, 18
RESTORE = (f"set {RX} a0 pu", f"set {DIRECTION} ip pd")


def pinctrl(command):
    done = subprocess.run(["pinctrl", *command.split()], capture_output=True, text=True)
    if done.returncode or done.stderr:
        raise SystemExit(f"pinctrl {command}: {done.stderr.strip() or 'failed'}")
    return done.stdout


def level(pin):
    return "hi" if "| hi" in pinctrl(f"get {pin}") else "lo"


def receive_pin(direction):
    """The receive pin's level with a weak pull down and a weak pull up, e.g. ('lo', 'hi')."""
    pinctrl(f"set {DIRECTION} op {'dh' if direction else 'dl'}")
    seen = []
    for pull in ("pd", "pu"):
        pinctrl(f"set {RX} a0 {pull}")
        time.sleep(0.05)
        seen.append(level(RX))
    return tuple(seen)


MEANING = {("hi", "hi"): "held high", ("lo", "lo"): "held low", ("lo", "hi"): "let go", ("hi", "lo"): "unclear"}


def verdict(listen, send):
    if listen == "held high" and send == "let go":
        return "GOOD: the board obeys pin 18, and the motor line rests high as it should."
    if listen == "held low" and send == "let go":
        return "The board obeys pin 18, but the motor line is stuck low: a short circuit, or a motor or cable fault."
    if listen == send == "let go":
        return "The board never drives the receive pin: it isn't connected or powered, or uses another direction pin."
    if listen == "let go" and send.startswith("held"):
        return "The board works the other way round: high = listen."
    return "Unusual result."


def main():
    try:
        listen, send = (MEANING[receive_pin(d)] for d in (0, 1))
    finally:
        for command in RESTORE:
            subprocess.run(["pinctrl", *command.split()])
    print(f"Listening (pin 18 low):  receive pin is {listen}")
    print(f"Sending   (pin 18 high): receive pin is {send}")
    print(verdict(listen, send))
    print("\nEND. Send this to Claude.")


if __name__ == "__main__":
    main()
