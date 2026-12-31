"""The operator screen with three pretend robots, all as separate programs. On a laptop:  python3 tests/test_live.py"""
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PORT = 8097


def build():
    """The folder as the operator gets it."""
    out = Path(tempfile.mkdtemp())
    shutil.copytree(ROOT / "kip", out / "kip")
    shutil.copytree(ROOT / "demo", out / "demo")
    shutil.copy(ROOT / "tests" / "fake_motors.py", out / "demo")
    for f in ("operator_screen.py", "page.html"):
        shutil.copy(ROOT / f, out)
    return out


def call(path, body=None, **headers):
    data = json.dumps(body).encode() if body else None
    request = urllib.request.Request(f"http://127.0.0.1:{PORT}{path}", data, {"Content-Type": "application/json", **headers})
    try:
        return json.loads(urllib.request.build_opener(urllib.request.ProxyHandler({})).open(request).read())
    except urllib.error.HTTPError as err:
        return err.code


def states():
    return [r["state"] for r in call("/state")["robots"].values()]


def wait_for(state, seconds):
    end = time.monotonic() + seconds
    while states() != [state] * 3:
        assert time.monotonic() < end, (state, states())
        time.sleep(0.05)


def programs():
    return subprocess.run(["pgrep", "-f", "pretend_robot.py kip"], capture_output=True, text=True).stdout.split()


def main():
    p = subprocess.Popen([sys.executable, "operator_screen.py", "--pretend", "--no-browser", "--port", str(PORT)],
                         cwd=build(), stdin=subprocess.PIPE, text=True)
    try:
        time.sleep(2)
        wait_for("off", 10)
        assert call("/command", {"do": "start"}, Origin="http://elsewhere.example") == 403
        assert call("/command", {"do": "set", "size": 500}) == 400 == call("/command", {"do": "set", "size": float("nan")})
        assert states() == ["off"] * 3
        call("/command", {"do": "set", "behaviour": "scanning"})
        call("/command", {"do": "start"})
        wait_for("moving", 8)
        time.sleep(2)
        yaws = [r["yaw"] for r in call("/state")["robots"].values()]
        assert max(yaws) - min(yaws) < 12, yaws             # reported up to 0.2 s apart while turning
        call("/command", {"do": "stop"})
        wait_for("off", 1.5)
        call("/command", {"do": "start"})
        wait_for("moving", 8)
        os.kill(p.pid, signal.SIGSTOP)                      # the laptop goes quiet
        time.sleep(4)
        os.kill(p.pid, signal.SIGCONT)
        wait_for("problem", 3)                              # they stopped, and say why
        time.sleep(1)
        assert states() == ["problem"] * 3 and not any(r["run"] for r in call("/state")["robots"].values())
        call("/command", {"do": "start"})
        wait_for("moving", 8)
        p.stdin.write("\n")                                 # Enter in the terminal
        p.stdin.flush()
        wait_for("off", 1.5)
        call("/command", {"do": "start"})
        wait_for("moving", 8)
    finally:
        p.send_signal(signal.SIGINT)
        p.wait(20)
    assert not programs()
    print("OK")


main()
