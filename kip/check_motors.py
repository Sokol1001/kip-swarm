#!/usr/bin/env python3
"""Do both motors answer? Only reads: nothing moves and no setting changes.   python3 check_motors.py"""
from pathlib import Path

from dxl_bus import DxlBus, dump
from dxl_bus2 import NEW, OLD, DxlBus2, answers, open_bus
from motors import BOW, HOT_C, IDS, TURN

KINDS = {OLD: "protocol 1", NEW: "protocol 2"}  # the model numbers of the two kinds of MX-28
BAUD = 57_600
OTHER_BAUDS = (1_000_000, 115_200, 9_600)
VOLTS = (10.5, 14.8)


def problems(info):
    """What is wrong with one motor's reading, as a list of sentences."""
    found = []
    if info["model"] not in KINDS:
        found.append(f"model number is {info['model']}, not {OLD} or {NEW}: this is not an MX-28")
    if not VOLTS[0] <= info["voltage"] <= VOLTS[1]:
        found.append(f"voltage is {info['voltage']} V, expected about 12 V: check the power supply")
    if info["temperature"] >= HOT_C:
        found.append(f"it is hot ({info['temperature']} C): let it cool down")
    if info["torque_enable"]:
        found.append("its torque is on: something else may be using the motors")
    return found


def search():
    """Look for motors with another ID or speed. Takes up to a minute."""
    found = []
    for kind in (DxlBus, DxlBus2):
        for baud in (BAUD, *OTHER_BAUDS):
            with kind(baud=baud) as bus:
                for sid in range(0, 253 if baud == BAUD else 21):
                    model = answers(bus, sid)
                    if model is not None:
                        found.append((sid, baud, model))
    return found


def main():
    model = Path("/proc/device-tree/model")
    if model.exists():
        print("This Pi:", model.read_text().strip("\0\n"))
    with open_bus() as bus:
        silent, wrong = [i for i in IDS if answers(bus, i) is None], []
        for i in IDS:
            if i in silent:
                continue
            info = dump(bus, i)
            print(f"Motor {i} ({'turn' if i == TURN else 'bow'}, {KINDS.get(info['model'], 'unknown kind')}):", info)
            wrong += [f"Motor {i}: {p}" for p in problems(info)]
    if not silent and not wrong:
        print("\nALL GOOD: both motors answer.")
        return 0
    for line in wrong:
        print(line)
    if silent:
        print(f"\nNo answer from motor {' and '.join(map(str, silent))}. Searching for other IDs and speeds...")
        found = search()
        for sid, baud, number in found:
            print(f"  found: ID {sid} at {baud} baud, model {number}")
        if not found:
            print("  found nothing. Check that the 12 V supply is on, the motor cable is in, and setup.sh was run.")
        elif {sid for sid, *_ in found} == {TURN}:
            print("  Only ID 1 answers. Either motor 2 is unplugged, or both motors still have the factory ID 1.")
    print("\nNOT READY: send all of this text to Claude.")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
