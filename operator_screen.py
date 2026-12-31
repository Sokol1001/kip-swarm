#!/usr/bin/env python3
"""The operator screen: runs all the KIPs live from one page in your browser.   python3 operator_screen.py

Works on Windows, Mac and Linux. It asks for each robot's password, brings the robot its code, and opens the page.
In this window: Enter = STOP ALL.  r + Enter = connect lost robots again.  Ctrl-C = stop all and quit.
  --only kip3o kip2o   connect only these
  --address kip1o=192.168.1.20   use this address if the name kip1o.local isn't found
  --pretend            no robots: try the page with pretend ones
"""
import argparse
import csv
import json
import io
import os
import shutil
import signal
import subprocess
import sys
import tarfile
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
KIP = HERE / "kip"                                      # the code that goes to every robot
sys.path.insert(0, str(KIP))
from behaviours import BEHAVIOURS, COORDINATION, Settings       # noqa: E402

LOGINS = {"kip1o": "kip1o@kip1o.local", "kip2o": "kip1o@kip2o.local", "kip3o": "kip3o@kip3o.local"}
ROOM_FILE = HERE / "room.json"
PORT = 8088
TELL_S = 0.1                # tell every robot what to do this often, and at once when something changes
STALE_S = 2.0               # a robot not heard for this long is shown as lost
LOST_S = 5                  # and for this long, r + Enter makes a new connection
LIMITS = {"size": (20, 160), "speed": (0.5, 2), "interval": (3, 20), "delay": (0.1, 2)}


class Log:
    """Every command and every change of a robot, with the time."""
    def __init__(self, folder):
        folder.mkdir(exist_ok=True)
        self.path = folder / time.strftime("%Y-%m-%d_%H%M%S.csv")
        self.file = self.path.open("w", newline="", encoding="utf-8-sig")       # so that Excel reads Hebrew too
        self.rows, self.lock, self.recent = csv.writer(self.file), threading.Lock(), []
        self.rows.writerow(["time", "seconds", "robot", "event", "details"])
        self.start = time.perf_counter()

    def add(self, event, robot="", **details):
        stamp = time.strftime("%H:%M:%S") + f".{int(time.time() * 1000) % 1000:03d}"
        text = json.dumps(details, ensure_ascii=False) if details else ""
        with self.lock:
            self.rows.writerow([stamp, f"{time.perf_counter() - self.start:.3f}", robot, event, text])
            self.file.flush()
            self.recent = ([{"time": stamp[:8], "robot": robot, "event": event,
                             "details": ", ".join(f"{k} {v}" for k, v in details.items())}] + self.recent)[:60]


class Show:
    """What the robots should be doing. The page changes it; every robot hears all of it ten times a second."""
    def __init__(self, room, log):
        self.room, self.log = room, log
        self.changed, self.lock = threading.Condition(), threading.Lock()
        self.settings = Settings()
        self.settings.person = (room["person"]["x"], room["person"]["y"])
        self.settings.began = self.settings.since = time.perf_counter()
        self.go = {name: 0 for name in room["robots"]}
        self.run = {name: False for name in room["robots"]}

    def message(self, name):
        with self.lock:
            return json.dumps({"t": time.perf_counter(), "go": self.go[name], "run": self.run[name],
                               "settings": vars(self.settings), "room": self.room}) + "\n"

    def tell(self):
        with self.changed:
            self.changed.notify_all()

    def start(self, names):
        with self.lock:
            for n in names:
                self.go[n] += 1
                self.run[n] = True
        self.tell()
        for n in names:
            self.log.add("start", n)

    def stop(self, names, why="stop"):
        with self.lock:
            for n in names:
                self.run[n] = False
        self.tell()
        for n in names:
            self.log.add(why, n)

    def set(self, **new):
        with self.lock:
            now, s = time.perf_counter(), Settings(**vars(self.settings))
            if "speed" in new:                      # carry on from here at the new speed, without a jump
                s.phase, s.since = s.phase + s.speed * (now - s.since), now
            if new.get("behaviour", s.behaviour) != s.behaviour or new.get("coordination", s.coordination) != s.coordination:
                s.phase, s.since, s.began = 0, now, now
            for k, v in new.items():
                setattr(s, k, v)
            self.settings = s.checked()
        self.tell()
        self.log.add("set", **new)


def package(name):
    """The code for one robot, and its corrected limits if there are any, as one compressed file."""
    def plain(info):
        info.uid = info.gid = 0
        info.mode = 0o755 if info.isdir() else 0o644
        return None if "__pycache__" in info.name else info

    out = io.BytesIO()
    with tarfile.open(fileobj=out, mode="w:gz") as tar:
        for path in sorted(KIP.iterdir()):
            tar.add(path, path.name, filter=plain)
        corrected = HERE / "calibrations" / f"{name}.json"
        if corrected.exists():
            tar.add(corrected, "calibration.new.json", filter=plain)
    return out.getvalue()


# Runs on the robot first: reads the package from the connection, unpacks it into ~/kip and becomes agent.py.
UNPACK = """
import io, os, sys, tarfile
def get(n):
    data = b""
    while len(data) < n:
        more = os.read(0, n - len(data))
        if not more:
            sys.exit()
        data += more
    return data
code = get(int(get(10)))
os.makedirs(os.path.expanduser("~/kip"), exist_ok=True)
os.chdir(os.path.expanduser("~/kip"))
safe = {"filter": "data"} if hasattr(tarfile, "data_filter") else {}
tarfile.open(fileobj=io.BytesIO(code)).extractall(".", **safe)
os.execvp("python3", ["python3", "agent.py"])
"""


class Robot:
    """One robot's connection: a single ssh that logs in, brings the code and carries everything said both ways.

    Its program ends, with the motors off, whenever this connection does."""
    def __init__(self, name, show, log, pretend, login):
        self.name, self.show, self.log, self.pretend, self.login = name, show, log, pretend, login
        self.said, self.heard, self.process, self.calibration, self.last_state = {}, 0, None, None, None
        self.answered = threading.Event()       # logged in, and its program is talking
        self.quitting = False

    def command(self):
        if self.pretend:
            return [sys.executable, str(HERE / "demo" / "pretend_robot.py"), self.name]
        # No double quotes: Windows and the robot's shell would each read them their own way.
        return ["ssh", "-T", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=4",
                self.login, f"python3 -c 'import sys;exec(bytes.fromhex(sys.argv[1]))' {UNPACK.encode().hex()}"]

    def connected(self):
        return self.process is not None and self.process.poll() is None

    def connect(self):
        """Log in. ssh itself asks for the password in this window, so only one robot connects at a time."""
        if self.connected():
            if time.perf_counter() - self.heard < LOST_S:
                return
            self.end()
        print(f"\nConnecting to {self.name} ({self.login or 'pretend'}) ...", flush=True)
        self.answered.clear()
        # Ctrl-C in this window must reach only this program, which then stops the robots properly.
        old = signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            self.process = p = subprocess.Popen(self.command(), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                                creationflags=getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0))
        finally:
            signal.signal(signal.SIGINT, old)
        threading.Thread(target=self.listen, args=(p,), daemon=True).start()
        threading.Thread(target=self.talk, args=(p,), daemon=True).start()
        while not self.answered.wait(0.2):
            if p.poll() is not None:
                print(f"{self.name}: not connected. Is it on, on this Wi-Fi, and was the password right?", flush=True)
                return
        print(f"{self.name}: connected.", flush=True)

    def talk(self, p):
        """Bring the code, then keep telling the robot what to do until the connection ends."""
        try:
            if not self.pretend:
                code = package(self.name)
                p.stdin.write(b"%010d" % len(code) + code)
                p.stdin.flush()
            while not self.answered.wait(0.2):
                if p.poll() is not None:
                    return
            while p.poll() is None and not self.quitting:
                p.stdin.write(self.show.message(self.name).encode())
                p.stdin.flush()
                with self.show.changed:
                    self.show.changed.wait(TELL_S)
        except (OSError, ValueError):           # ValueError: closed by end()
            pass
        if self.quitting:
            return
        self.heard = 0
        if self.show.run[self.name]:
            self.show.stop([self.name], "connection lost, stopped")
        if self.answered.is_set() and p is self.process:
            print(f"\n{self.name}: connection lost. Type r and Enter to connect it again.", flush=True)

    def end(self):
        """Close the connection. The robot's program then stops the motors and ends."""
        p = self.process
        if p is None:
            return
        try:
            p.stdin.close()
        except OSError:
            pass
        try:
            p.wait(4)
        except subprocess.TimeoutExpired:
            p.kill()

    def listen(self, p):
        for line in p.stdout:
            try:
                said = json.loads(line)
            except ValueError:
                continue
            self.answered.set()
            if "hello" in said:
                self.calibration = said["calibration"]
                self.log.add("connected", self.name, limits={k: self.calibration[k] for k in ("turn", "bow")})
                continue
            self.said, self.heard = said, time.perf_counter()
            state = said.get("state"), said.get("why", "")
            if state != self.last_state:
                self.last_state = state
                self.log.add(state[0], self.name, **({"why": state[1]} if state[1] else {}))
            if state[0] == "problem" and self.show.run[self.name] and said.get("go", 0) == self.show.go[self.name]:
                self.show.stop([self.name], "stopped by the robot")

    def view(self):
        fresh = time.perf_counter() - self.heard < STALE_S
        said = self.said
        state = said.get("state", "off") if fresh else "lost"
        v = {"state": state, "why": said.get("why", "") if fresh else "", "yaw": said.get("yaw"), "pitch": said.get("pitch"),
             "temp": said.get("temp"), "run": self.show.run[self.name]}
        if self.calibration:
            v["limits"] = [self.calibration["turn"]["low_deg"], self.calibration["turn"]["high_deg"]]
        return v


def number(value, low, high):
    value = float(value)
    if not low <= value <= high:                    # also refuses "not a number"
        raise ValueError(f"{value} isn't between {low} and {high}")
    return value


def command(show, log, robots, said):
    """One command from the page. Raises ValueError or KeyError if it makes no sense."""
    do = said["do"]
    if do in ("start", "stop"):
        names = said.get("robots") or list(robots)
        if any(n not in robots for n in names):
            raise ValueError("unknown robot")
        if do == "stop":
            show.stop(names)
        else:
            show.start([n for n in names if robots[n].view()["state"] in ("off", "problem")])
    elif do == "set":
        new = {k: number(said[k], *LIMITS[k]) for k in LIMITS if k in said}
        for key, options in (("behaviour", BEHAVIOURS), ("coordination", COORDINATION)):
            if key in said:
                if said[key] not in options:
                    raise ValueError(f"unknown {key}")
                new[key] = said[key]
        show.set(**new)
    elif do == "person":
        show.set(person=(round(number(said["x"], -20, 20), 2), round(number(said["y"], -20, 20), 2)))
    elif do == "place":
        spot = {k: round(number(said[k], -360 if k == "facing" else -20, 360 if k == "facing" else 20), 2)
                for k in ("x", "y", "facing")}
        with show.lock:
            show.room = {**show.room, "robots": {**show.room["robots"]}}
            if said["robot"] not in show.room["robots"]:
                raise ValueError("unknown robot")
            show.room["robots"][said["robot"]] = spot
            ROOM_FILE.write_text(json.dumps(show.room, indent=2) + "\n")
        log.add("placed", said["robot"], **spot)
    elif do == "note":
        log.add("note", text=str(said["text"])[:500])
    else:
        raise ValueError(f"unknown command {do}")


def make_server(show, log, robots, port, pretend):
    page = (HERE / "page.html").read_bytes()
    ours = {f"{host}:{port}" for host in ("127.0.0.1", "localhost")}

    class Handler(BaseHTTPRequestHandler):
        def allowed(self):
            """Only this page may give commands, not another website open in the same browser."""
            origin = self.headers.get("Origin")
            return self.headers.get("Host") in ours and (origin is None or origin.removeprefix("http://") in ours)

        def reply(self, code, body, kind="application/json"):
            body = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if not self.allowed():
                self.reply(403, {"error": "not allowed"})
            elif self.path == "/":
                self.reply(200, page, "text/html; charset=utf-8")
            elif self.path == "/state":
                with show.lock:
                    settings, room = dict(vars(show.settings)), show.room
                self.reply(200, {"settings": settings, "room": room, "robots": {n: r.view() for n, r in robots.items()},
                                 "log": log.recent[:30], "file": log.path.name, "pretend": pretend})
            else:
                self.reply(404, {"error": "not found"})

        def do_POST(self):
            size = int(self.headers.get("Content-Length") or 0)
            if not self.allowed() or self.headers.get("Content-Type") != "application/json" or size > 10_000:
                return self.reply(403, {"error": "not allowed"})
            try:
                command(show, log, robots, json.loads(self.rfile.read(size)))
                self.reply(200, {"ok": True})
            except (ValueError, KeyError, TypeError, AttributeError) as err:
                self.reply(400, {"error": str(err)})

        def log_message(self, *_):
            pass

    class Server(ThreadingHTTPServer):
        allow_reuse_address = os.name != "nt"           # on Windows this would let two screens share one port

    server = Server(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    return server


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--only", nargs="+", choices=list(LOGINS), metavar="KIP")
    p.add_argument("--address", nargs="+", default=[], metavar="KIP=ADDRESS")
    p.add_argument("--pretend", action="store_true")
    p.add_argument("--port", type=int, default=PORT)
    p.add_argument("--no-browser", action="store_true")
    args = p.parse_args()
    if not ROOM_FILE.exists():
        shutil.copy(Path(sys.path[0]) / "room.json", ROOM_FILE)
    room = json.loads(ROOM_FILE.read_text())
    log = Log(HERE / "logs")
    show = Show(room, log)
    logins = dict(LOGINS)
    for given in args.address:
        name, _, address = given.partition("=")
        if name not in logins or not address:
            raise SystemExit(f"--address needs a robot and its address, such as kip1o=192.168.1.20, not {given}")
        logins[name] = f"{logins[name].split('@')[0]}@{address}"
    if not args.pretend and not shutil.which("ssh"):
        raise SystemExit("This computer has no ssh. On Windows: Settings > System > Optional features > add OpenSSH Client.")
    robots = {n: Robot(n, show, log, args.pretend, None if args.pretend else logins[n])
              for n in room["robots"] if not args.only or n in args.only}
    try:
        server = make_server(show, log, robots, args.port, args.pretend)
    except OSError:
        raise SystemExit(f"Port {args.port} is in use. Is the operator screen already running in another window?") from None
    try:
        for r in robots.values():
            r.connect()
        threading.Thread(target=server.serve_forever, daemon=True).start()
        address = f"http://127.0.0.1:{args.port}/"
        print(f"\nOperator screen: {address}\nNothing moves until you press Start there.\n"
              "In this window: Enter = STOP ALL.  r + Enter = connect lost robots again.  Ctrl-C = stop all and quit.",
              flush=True)
        if not args.no_browser:
            webbrowser.open(address)
        while True:
            line = sys.stdin.readline()
            if not line:                                # no keyboard here: just keep going
                while True:
                    time.sleep(0.5)                     # Windows also comes here on Ctrl-C, just before it interrupts
            if line.strip().lower() == "r":
                for r in robots.values():
                    r.connect()
            else:
                show.stop(list(robots))
                print("STOP ALL sent.", flush=True)
    except KeyboardInterrupt:
        print("\nStopping all robots...", flush=True)
    finally:
        show.stop(list(robots), "quit")
        time.sleep(1)                                   # let them hear it, and say that their motors are off
        for r in robots.values():
            r.quitting = True
        show.tell()
        for r in robots.values():
            r.end()
        print(f"Everything is logged in {log.path}")


if __name__ == "__main__":
    main()
