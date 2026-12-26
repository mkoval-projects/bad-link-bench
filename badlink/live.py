"""Live view: set up a test, fly it and watch it in the browser while it happens.

    .venv/bin/python -m badlink.live

The page only listens on this computer (127.0.0.1). Closing the page does not
stop a flight; closing this program does."""
import argparse
import json
import math
import signal
import threading
import time
import webbrowser
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from . import clock, mini_gcs, plan, report, rules, scenario
from .drone import M, ROOT, metres, mode_of
from .link import STICKS, UP, Decider, Timeline
from .stream import Buckets, Curve, Stream, beat_buckets

PAGE = Path(__file__).with_name("live.html")
INSTANCE = 20       # pytest uses 10-13 and badlink.run 40-47, so they can run at the same time
FIXED = {"operator", "run", "phase", "spoiled", "manual", "result"}     # few, always kept
NOTES = {"route", "mode", "text", "step", "order"}                            # the newest 500 are kept


class Flight(scenario.Watcher):
    """One flight, turned into small events for the page. A page that opens on
    day 5 gets a summary of the past and every detail of the last minute.
    The one addition to the flight is that the operator also asks for the
    drone's position, to show their view."""

    def __init__(self, test, folder, instance=INSTANCE, keep_tape=False):
        self.test, self.folder, self.instance = test, Path(folder), instance
        self.tape = [] if keep_tape else None       # every event; only for short recordings
        self.fixed, self.notes, self.fast = [], deque(maxlen=500), Stream()
        self.path, self.beats = Curve(1000), beat_buckets()
        bands = lambda: Buckets(1000, lambda a, b: (a[0], *(x + y for x, y in zip(a[1:], b[1:]))))
        self.bands, self.stick_bands = bands(), bands()
        self.link = self.stick = self.signal = None     # newest event of each kind
        self.lock = threading.Lock()
        self.parts = {}
        self.spoiled_at = None
        self.stopped = self.by_hand = self.done = False
        self.seen = {"observer": 0, "station": 0, "link": 0, "routes": 0, "sticks": 0}
        self.shown = set()          # messages the page was told about and that are still in the link
        self.last_mode = None
        self.add("run", key=test.key, test=test.data, rule=test.rule_text)

    def add(self, kind, t=None, **data):
        now = clock.now()
        e = {"kind": kind, "t": now if t is None else t, **data}
        with self.lock:
            self.fast.append((now, e))
            if self.tape is not None:
                self.tape.append(e)
            if kind in FIXED:
                self.fixed.append(e)
            elif kind in NOTES:
                self.notes.append(e)
            elif kind == "drone":
                self.path.sample(e["t"], math.hypot(e["n"], e["e"]), e["n"], e["e"], e["alt"], e["clock"])
            elif kind in ("link", "stick"):
                bands, last = (self.bands, self.link) if kind == "link" else (self.stick_bands, self.stick)
                if last and e["t"] > last["t"]:
                    long = e["t"] - last["t"]
                    bands.add((last["t"], long, long * last["up"], long * last["up"] * (1 - last["loss"])))
                setattr(self, kind, e)
            elif kind == "signal":
                self.signal = e
            elif kind == "sent" and e["what"] == "beat":
                self.beats.add((e["t"], 1, int(e["lost"])))

    def snapshot(self):
        """(the flight so far in at most a few thousand events, position to go on from)"""
        with self.lock:
            since = clock.now() - max(60, self.test.drone["window"] + 5)
            recent, position = self.fast.newer(since, lambda item: item[0])
            recent = [e for _, e in recent]
            old = [e for e in [*self.fixed, *self.notes] if not any(e is r for r in recent)]
            old += [{"kind": "drone", "t": t, "n": n, "e": e, "alt": alt, "clock": c}
                    for t, _, n, e, alt, c in self.path.points() if t < since]
            old += [{"kind": "beats", "t": t, "sent": sent, "lost": lost} for t, sent, lost in self.beats.items if t < since]
            old += [{"kind": "band", "t": t, "long": long, "up": up, "good": good} for t, long, up, good in self.bands.items]
            old += [{"kind": "stickband", "t": t, "long": long, "up": up, "good": good}
                    for t, long, up, good in self.stick_bands.items]
            recent = [e for e in recent if e["kind"] not in ("link", "stick", "signal")]
            old += [e for e in (self.link, self.stick, self.signal) if e]
            return sorted(old, key=lambda e: e["t"]) + recent, position

    # --- called by the scenario ---
    def phase(self, text):
        self.add("phase", text=text)

    def started(self, **parts):
        parts["station"].stream(M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 2)
        self.parts = parts

    def operator_ready(self, url):
        self.add("operator", url=url)

    def spoiled(self, start):
        self.spoiled_at = start
        self.add("spoiled", start)

    def step(self, number, t):
        self.add("step", t, number=number)

    def order(self, order):
        self.add("order", what=order.what, target=order.target)

    # --- called by the page ---
    def stop(self):
        self.stopped = True

    def change_link(self, data):
        """Replace the rest of the plan for the data link, or for the sticks if `data` names them."""
        step = plan.read_step(data, "Link", seconds=plan.LONGEST)
        what = "sticks" if STICKS in data else "link"
        if self.spoiled_at is None or self.done or self.stopped or not self.parts.get(what):
            return False
        self.by_hand = True
        self.add("manual", self.parts[what].set_timeline(Timeline([plan.make_step(step)])), step=step, link=what)
        return True

    # --- the flight itself ---
    def fly(self):
        collector = threading.Thread(target=self._collect, daemon=True)
        collector.start()
        result = scenario.run(self.test, self.folder, self.instance, watcher=self)
        self.done = True
        collector.join()
        if self.stopped and result.error:
            self.add("result", status="STOPPED", why="You stopped this flight before the test began.", checks=[])
        elif result.error:
            self.add("result", status="ERROR", why=result.error.strip().splitlines()[-1], checks=[])
        else:
            report.write([result], self.folder / "report.html", datetime.now())
            self.add("result", status=result.status, why=report.why(result), report=True,
                     checks=[[c.name, c.limit, c.measured, c.ok] for c in result.checks])

    def _collect(self):
        try:
            while not self.done:
                self.collect()
                time.sleep(0.05)
            self.collect()
        except Exception as e:      # say so, or the page would just look empty
            self.add("phase", text=f"This page stopped updating ({type(e).__name__}: {e}). The flight itself goes on")
            raise

    def _new(self, name, stream):
        items, _, self.seen[name] = stream.since(self.seen[name])
        return items

    def collect(self):
        if not self.parts:
            return
        for t, m in self._new("observer", self.parts["observer"].inbox):
            kind = m.get_type()
            if kind == "GLOBAL_POSITION_INT" and m.lat:     # 0 until the drone knows where it is
                north, east = (round(v, 1) for v in metres(m.lat, m.lon))
                self.add("drone", t, n=north, e=east, alt=round(m.relative_alt / 1000, 1),
                         clock=m.time_boot_ms / 1000)
            elif kind == "HEARTBEAT":
                mode = mode_of(m)
                if mode != self.last_mode:
                    self.last_mode = mode
                    self.add("mode", t, mode=mode[0], armed=mode[1])
            elif kind == "STATUSTEXT" and self.spoiled_at and t >= self.spoiled_at:
                self.add("text", t, text=m.text)
        for t, m in self._new("station", self.parts["station"].inbox):
            if m.get_type() == "GLOBAL_POSITION_INT" and m.lat:
                north, east = (round(v, 1) for v in metres(m.lat, m.lon))
                self.add("screen", t, n=north, e=east, clock=m.time_boot_ms / 1000)
        if hasattr(self.parts["station"], "routes"):
            for t, points in self._new("routes", self.parts["station"].routes):
                self.add("route", t, points=[[round(v) for v in p] for p in points])
        if self.parts.get("sticks"):
            for e in self._new("sticks", self.parts["sticks"].events):
                self.add(e["kind"], e["t"], **{k: v for k, v in e.items() if k not in ("kind", "t")})
        for e in self._new("link", self.parts["link"].events):
            if e["kind"] == "link":
                self.add("link", e["t"], up=e["up"], loss=e["loss"], delay=e["delay"])
                continue
            what = {"HEARTBEAT": "beat", "COMMAND_LONG": "order", "COMMAND_INT": "order",
                    "MISSION_COUNT": "order", "MISSION_ITEM_INT": "order"}.get(e["type"]) if e["dir"] == UP \
                else {"GLOBAL_POSITION_INT": "position", "COMMAND_ACK": "answer", "MISSION_ACK": "answer"}.get(e["type"])
            if e["kind"] == "arrived":
                if e["id"] in self.shown:
                    self.shown.discard(e["id"])
                    self.add("arrived", e["t"], id=e["id"], what=what)
            elif what and (what not in ("order", "answer") or (self.spoiled_at and e["t"] >= self.spoiled_at)):
                if not e["lost"]:
                    self.shown.add(e["id"])
                self.add("sent", e["t"], id=e["id"], what=what, lost=e["lost"])


class Bench:
    """Runs one flight at a time."""

    def __init__(self):
        self.flight = self.thread = None
        self.lock = threading.Lock()

    def start(self, data):
        """Raises ValueError if the test makes no sense."""
        test = plan.settle(plan.read(data))
        test.key = plan.slug(test.title)
        with self.lock:
            if self.thread and self.thread.is_alive():
                return False
            name = datetime.now().strftime("live_%Y-%m-%d_%H-%M-%S")
            self.flight = Flight(test, ROOT / "runs" / name / test.key)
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


def preview(data):
    """How the link to the drone will behave: {"columns": [share up, 0..1], "quality": ..., ...}"""
    test = plan.settle(plan.read(data))
    out = look_ahead(test, UP) | {"seed": test.seed, "total": plan.length(test.total), "rule": test.rule_text}
    if test.pilot:
        out["sticks"] = look_ahead(test, STICKS)
    return out


def look_ahead(test, way):
    decider = Decider(test.timeline, way, test.seed)
    n = int(min(max(test.total * 2, 400), 40_000)) if way != STICKS else int(min(max(test.total * 20, 400), 40_000))
    good, longest, run, columns = 0.0, 0, 0, [[0, 0] for _ in range(400)]
    for i in range(n):
        up, loss, _ = decider.state((i + 0.5) * test.total / n)
        good += up * (1 - loss)
        run = 0 if up else run + 1
        longest = max(longest, run)
        column = columns[i * 400 // n]
        column[0], column[1] = column[0] + up, column[1] + 1
    return {"columns": [round(up / c, 2) for up, c in columns], "quality": good / n,
            "name": plan.quality_name(good / n), "longest": plan.length(round(longest * test.total / n, 1 if way == STICKS else None))}


def page(**extra):
    """The web page, live or (with recordings=[...]) as a replay."""
    text = json.dumps(setup() | extra).replace("<", "\\u003c")      # a test's name cannot end the script
    return PAGE.read_text(encoding="utf-8").replace("/*SETUP*/null", text)


def setup():
    mine, broken = plan.saved()
    listed = lambda tests, own: [{"key": t.key, "own": own, "test": t.data} for t in tests]
    return {"tests": listed(rules.TESTS, False) + listed(mine, True), "broken": broken,
            "qualities": plan.QUALITIES, "route": scenario.MISSION, "mini_gcs": mini_gcs.installed(), "spoil_at": scenario.SPOIL_AT_M, "spacing": 0.5}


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
            action = {"/start": bench.start, "/stop": lambda _: bench.stop() is None,
                      "/preview": preview, "/save": lambda data: plan.save(data),
                      "/link": lambda data: bool(bench.flight) and bench.flight.change_link(data)}.get(self.path)
            if action is None:
                return self.answer(404, "text/plain", b"nothing here")
            try:
                size = int(self.headers.get("Content-Length") or 0)
                if not 0 <= size <= 200_000:
                    raise ValueError("the test is too long")
                done = action(json.loads(self.rfile.read(size) or b"{}"))
            except ValueError as e:
                return self.answer(400, "application/json", json.dumps({"error": str(e)}).encode())
            self.answer(200 if done else 409, "application/json", json.dumps(done if isinstance(done, dict) else {"ok": done}).encode())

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
                    new, first = [], False
                    if not reset and flight:
                        new, dropped, position = flight.fast.since(position)
                        new, reset = [e for _, e in new], dropped > 0
                    if reset:
                        flight = bench.flight
                        new, position = flight.snapshot() if flight else ([], 0)
                    data = {"reset": reset, "now": clock.now(), "events": new}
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
