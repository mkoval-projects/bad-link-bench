"""Live view: fly one scenario and watch it in the browser while it happens.

    .venv/bin/python -m badlink.live

The page only listens on this computer (127.0.0.1)."""
import argparse
import json
import math
import re
import signal
import threading
import time
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from . import report, rules, scenario
from .drone import HOME, MODES, M, ROOT
from .link import UP

PAGE = Path(__file__).with_name("live.html")
INSTANCE = 20       # pytest uses 10-13, so both can run at the same time


def check_limits():
    """The smarter check's own numbers, read from the script the drone runs."""
    lua = (ROOT / "onboard/link_check.lua").read_text()
    number = lambda name: int(re.search(rf"^local {name} = (\d+)", lua, re.M)[1])
    return {"window": number("WINDOW_MS") / 1000, "min": number("MIN_HEARD"),
            "spacing": number("SPACING_MS") / 1000}


def metres(m):
    north = (m.lat / 1e7 - HOME[0]) * 111_320
    east = (m.lon / 1e7 - HOME[1]) * 111_320 * math.cos(math.radians(HOME[0]))
    return round(north, 1), round(east, 1)


class Flight(scenario.Watcher):
    """One flight, turned into a growing list of small events for the page.
    It only reads what the flight records. The one addition to the flight is
    that the operator also asks for the drone's position, to show their view."""

    def __init__(self, sc, link_check, folder, instance=INSTANCE):
        self.scenario, self.link_check, self.folder, self.instance = sc, link_check, Path(folder), instance
        self.events = []
        self.parts = {}
        self.spoiled_at = None
        self.stopped = self.done = False
        self.seen = {"observer": 0, "station": 0, "link": 0}
        self.waiting = []           # messages the link still holds: (event id, log entry)
        self.last_mode = None
        self.add("run", key=sc.key, link_check=link_check)

    def add(self, kind, t=None, **data):
        self.events.append({"kind": kind, "t": time.monotonic() if t is None else t, **data})

    # --- called by the scenario ---
    def phase(self, text):
        self.add("phase", text=text)

    def started(self, **parts):
        self.parts = parts
        parts["station"].stream(M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 2)

    def spoiled(self, start):
        self.spoiled_at = start
        self.add("spoiled", start)

    # --- the flight itself ---
    def fly(self):
        collector = threading.Thread(target=self._collect, daemon=True)
        collector.start()
        result = scenario.run(self.scenario, self.folder, self.instance, dict(rules.DRONE_PARAMS),
                              link_check=self.link_check, watcher=self)
        self.done = True
        collector.join()
        if self.stopped:
            self.add("result", status="STOPPED", why="You stopped this flight.", checks=[])
        elif result.error:
            self.add("result", status="ERROR", why=result.error.strip().splitlines()[-1], checks=[])
        else:
            report.write([result], self.folder / "report.html", datetime.now())
            self.add("result", status=result.status, why=report.why(result), report=True,
                     checks=[[c.name, c.limit, c.measured, c.ok] for c in result.checks])

    def stop(self):
        self.stopped = True

    def _collect(self):
        while not self.done:
            self.collect()
            time.sleep(0.05)
        self.collect()

    def _new(self, name, items):
        first, self.seen[name] = self.seen[name], len(items)
        return items[first:self.seen[name]]

    def collect(self):
        if not self.parts:
            return
        for t, m in self._new("observer", self.parts["observer"].inbox):
            kind = m.get_type()
            if kind == "GLOBAL_POSITION_INT" and m.lat:     # 0 until the drone knows where it is
                north, east = metres(m)
                self.add("drone", t, n=north, e=east, alt=round(m.relative_alt / 1000, 1),
                         clock=m.time_boot_ms / 1000)
            elif kind == "HEARTBEAT":
                mode = [MODES.get(m.custom_mode, str(m.custom_mode)),
                        bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)]
                if mode != self.last_mode:
                    self.last_mode = mode
                    self.add("mode", t, mode=mode[0], armed=mode[1])
            elif kind == "STATUSTEXT" and self.spoiled_at and t >= self.spoiled_at:
                self.add("text", t, text=m.text)
        for t, m in self._new("station", self.parts["station"].inbox):
            if m.get_type() == "GLOBAL_POSITION_INT" and m.lat:
                north, east = metres(m)
                self.add("screen", t, n=north, e=east, clock=m.time_boot_ms / 1000)
        for entry in self._new("link", self.parts["link"].log):
            what = {"HEARTBEAT": "beat", "COMMAND_LONG": "order"}.get(entry["type"]) if entry["dir"] == UP \
                else {"GLOBAL_POSITION_INT": "position", "COMMAND_ACK": "answer"}.get(entry["type"])
            if what is None or (what in ("order", "answer") and not (self.spoiled_at and entry["t"] >= self.spoiled_at)):
                continue
            number = len(self.events)
            self.add("sent", entry["t"], id=number, what=what, lost=entry["fate"] == "lost")
            if entry["fate"] != "lost":
                self.waiting.append((number, what, entry))
        still = []
        for number, what, entry in self.waiting:
            if entry["sent_at"] is None:
                still.append((number, what, entry))
            else:
                self.add("arrived", entry["sent_at"], id=number, what=what)
        self.waiting = still


class Bench:
    """Runs one flight at a time."""

    def __init__(self):
        self.flight = self.thread = None
        self.lock = threading.Lock()

    def start(self, key, link_check):
        sc = next((s for s in rules.SCENARIOS if s.key == key), None)
        with self.lock:
            if sc is None or (self.thread and self.thread.is_alive()):
                return False
            name = datetime.now().strftime("live_%Y-%m-%d_%H-%M-%S")
            self.flight = Flight(sc, link_check, ROOT / "runs" / name / key)
            self.thread = threading.Thread(target=self.flight.fly)
            self.thread.start()
            return True

    def stop(self):
        if self.flight:
            self.flight.stop()

    def close(self):
        self.stop()
        if self.thread:
            self.thread.join()


def page(**extra):
    """The web page, live or (with recordings=[...]) as a replay."""
    return PAGE.read_text(encoding="utf-8").replace("/*SETUP*/null", json.dumps(setup() | extra))


def setup():
    return {
        "scenarios": [{"key": s.key, "title": s.title, "rule": s.rule, "cut": s.profile.cut, "loss": s.profile.loss,
                       "delay": s.profile.delay, "down": s.profile.down_s, "up": s.profile.up_s,
                       "watch": s.watch_s} for s in rules.SCENARIOS],
        "route": scenario.MISSION, "spoil_at": scenario.SPOIL_AT_M,
        "timeout": rules.DRONE_PARAMS["FS_GCS_TIMEOUT"], "check": check_limits()}


def handler(bench):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def allowed(self):
            """Only this page may talk to us, not another website open in the browser."""
            port = self.server.server_address[1]
            hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}
            origin = self.headers.get("Origin")
            if self.headers.get("Host") in hosts and (origin is None or origin.removeprefix("http://") in hosts):
                return True
            self.answer(403, "text/plain", b"not allowed")
            return False

        def answer(self, code, kind, body):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if not self.allowed():
                return
            if self.path == "/":
                self.answer(200, "text/html; charset=utf-8", page().encode())
            elif self.path == "/events":
                self.stream()
            elif self.path == "/report" and bench.flight and (bench.flight.folder / "report.html").exists():
                self.answer(200, "text/html; charset=utf-8", (bench.flight.folder / "report.html").read_bytes())
            else:
                self.answer(404, "text/plain", b"nothing here")

        def do_POST(self):
            if not self.allowed():
                return
            size = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(min(size, 10_000)) or b"{}")
                if self.path == "/start":
                    ok = bench.start(body.get("scenario"), bool(body.get("link_check", True)))
                    return self.answer(200 if ok else 409, "application/json", json.dumps({"ok": ok}).encode())
            except (ValueError, AttributeError):
                return self.answer(400, "text/plain", b"bad request")
            if self.path == "/stop":
                bench.stop()
                return self.answer(200, "application/json", b'{"ok": true}')
            self.answer(404, "text/plain", b"nothing here")

        def stream(self):
            """Send the whole flight so far, then every new event, until the page closes."""
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            flight, position, first = None, 0, True
            try:
                while True:
                    reset = first or bench.flight is not flight
                    if reset:
                        flight, position, first = bench.flight, 0, False
                    new = flight.events[position:] if flight else []
                    position += len(new)
                    data = {"reset": reset, "now": time.monotonic(), "events": new}
                    self.wfile.write(f"data: {json.dumps(data)}\n\n".encode())
                    self.wfile.flush()
                    time.sleep(0.1)
            except OSError:         # the page was closed
                pass

    return Handler


def main():
    parser = argparse.ArgumentParser(description="Watch a bad-link flight live in the browser.")
    parser.add_argument("--port", type=int, default=8770)
    parser.add_argument("--no-open", action="store_true", help="do not open the browser")
    args = parser.parse_args()
    if not (ROOT / "sim/arducopter").exists():
        parser.exit(1, "sim/arducopter is missing, see README.md\n")
    bench = Bench()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler(bench))
    server.daemon_threads = True

    def quit_(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, quit_)
    signal.signal(signal.SIGHUP, quit_)
    address = f"http://127.0.0.1:{args.port}"
    print(f"Live view: {address}  (Ctrl-C to quit)", flush=True)
    if not args.no_open:
        webbrowser.open(address)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bench.close()               # never leave a simulator running


if __name__ == "__main__":
    main()
