"""The bad link: sits between the control station and the drone and spoils
whole MAVLink messages (never single bytes) in both directions."""
import heapq
import json
import os
import random
import select
import socket
import threading
import time
from array import array
from bisect import bisect_right
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

from . import clock
from .stream import Stream

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import ardupilotmega as mavlink  # noqa: E402

UP = "to_drone"
DOWN = "to_operator"
STICKS = "sticks"          # the pilot's remote control, a radio of its own; see sticks.py


@dataclass(frozen=True)
class Way:
    """How the link treats one direction. The default is perfect.

    With `quality` the link comes and goes at random; loss and delay are then
    the worst values, and each spell of conditions draws its own up to them."""
    cut: bool = False       # nothing gets through
    loss: float = 0.0       # chance (0..1) that a message is lost
    delay: float = 0.0      # seconds added to every message
    down: float = 0.0       # flapping: seconds down, then...
    up: float = 0.0         # ...seconds up, repeated
    quality: float | None = None    # random link: share of the time (0..1) it is up
    swing: float = 300.0    # random link: seconds the conditions stay alike, on average

    def state(self, t, seconds=0.0, seed=""):
        """(is the link up, loss, delay), t seconds after a step of this length began."""
        if self.cut:
            return False, 0.0, 0.0
        if self.quality is not None:
            up, loss, delay = weather(self.quality, self.swing, seconds, seed).at(t)
            return up, loss * self.loss, delay * self.delay
        if self.down and t % (self.down + self.up) < self.down:
            return False, 0.0, 0.0
        return True, self.loss, self.delay


class Weather:
    """A random link. Conditions last `swing` seconds on average. Each spell of
    conditions has its own quality, anywhere from almost dead to almost perfect,
    and inside it the link comes and goes in short random pieces."""

    def __init__(self, quality, swing, seconds, seed):
        rnd = random.Random(seed)
        self.spells, self.spell_data = array("d"), []
        self.changes, self.first_up = array("d"), None      # times at which up and down swap
        cycle = min(max(swing / 15, 4.0), 60.0)             # typical connection + silence
        t, up, self.up_seconds = 0.0, None, 0.0
        while t < seconds:
            local = min(max(rnd.betavariate(quality * 1.5, (1 - quality) * 1.5), 1e-4), 1 - 1e-4)
            self.spells.append(t)
            self.spell_data.append((rnd.random(), rnd.random()))
            spell_end = min(t + max(rnd.expovariate(1 / swing), 1.0), seconds)
            up_mean = max(local * cycle, 1.0)
            down_mean = up_mean * (1 - local) / local
            if down_mean < 1.0:
                up_mean, down_mean = local / (1 - local), 1.0
            now_up = rnd.random() < local
            while t < spell_end:
                if up is None:
                    self.first_up = now_up
                elif now_up != up:
                    self.changes.append(t)
                up = now_up
                piece = min(rnd.expovariate(1 / (up_mean if up else down_mean)), spell_end - t)
                self.up_seconds += piece * up
                t = spell_end if piece == spell_end - t else t + piece
                now_up = not up
        self.share = self.up_seconds / seconds

    def at(self, t):
        up = self.first_up ^ (bisect_right(self.changes, t) % 2 == 1)
        return up, *self.spell_data[max(bisect_right(self.spells, t) - 1, 0)]


@lru_cache(maxsize=8)
def weather(quality, swing, seconds, seed):
    """The first random link for this seed whose average is within 3 points of the
    wanted quality. Without this, a short test could by chance be far off."""
    if quality in (0, 1):
        fixed = Weather(0.5, seconds + 1, 1, seed)
        fixed.changes, fixed.first_up, fixed.share = array("d"), quality == 1, float(quality)
        return fixed
    best, work, number = None, 0, 0
    while work < 1_000_000 and number < 2000:
        w = Weather(quality, swing, seconds, f"{seed}/{number}")
        if best is None or abs(w.share - quality) < abs(best.share - quality):
            best = w
        if abs(best.share - quality) <= 0.03:
            break
        work += len(w.changes) + 1
        number += 1
    return best


@dataclass(frozen=True)
class Step:
    seconds: float = float("inf")
    to_drone: Way = field(default_factory=Way)
    to_operator: Way = field(default_factory=Way)
    sticks: Way = field(default_factory=Way)


class Timeline:
    """Steps one after another. If `total` is longer than the steps, they repeat."""

    def __init__(self, steps, total=None):
        self.steps = list(steps)
        self.starts, end = [], 0.0
        for step in self.steps:
            self.starts.append(end)
            end += step.seconds
        self.cycle = end
        self.total = total or end

    def at(self, t):
        """(step number from 0, seconds into that step, the step, how often the steps have repeated)"""
        t = min(max(t, 0.0), self.total - 1e-6)
        local = t % self.cycle
        i = bisect_right(self.starts, local) - 1
        return i, local - self.starts[i], self.steps[i], int(t // self.cycle)


CLEAN = Timeline([Step()])


class Decider:
    """Decides the fate of each message in one direction.
    A fixed seed gives the same sequence of losses every time."""

    def __init__(self, timeline, direction, seed):
        self.timeline, self.direction = timeline, direction
        self.random = random.Random(seed + {UP: 0, DOWN: 1000, STICKS: 2000}[direction])
        self.seed = f"{seed}/sticks" if direction == STICKS else seed

    def state(self, t):
        """(is the link up, loss, delay) at time t. Both directions of the
        data link share the seed, so with the same settings they come and go together, as one radio."""
        i, local, step, cycle = self.timeline.at(t)
        return getattr(step, self.direction).state(local, step.seconds, f"{self.seed}/{i}/{cycle}")

    def deliver_after(self, t):
        """Seconds to hold a message that arrives at time t, or None if it is lost."""
        up, loss, delay = self.state(t)
        if not up or (loss and self.random.random() < loss):
            return None
        return delay


class MessageSplitter:
    """Turns a stream of bytes into whole MAVLink messages."""

    def __init__(self):
        self.parser = mavlink.MAVLink(None)
        self.parser.robust_parsing = True

    def feed(self, data):
        return [(m.get_type(), bytes(m.get_msgbuf()))
                for m in self.parser.parse_buffer(data) or []
                if m.get_type() != "BAD_DATA"]


class MessageLog:
    """Every message, one line each. Keeps the first file and the newest ones,
    so the log never takes more than max_bytes * (newest + 1) on disk."""

    def __init__(self, path, max_bytes=50_000_000, newest=3):
        self.path, self.max_bytes, self.newest = Path(path), max_bytes, newest
        self.number, self.size = 1, 0
        self.file = open(self.path, "w")

    def name(self, number):
        return self.path if number == 1 else self.path.with_suffix(f".{number}{self.path.suffix}")

    def write(self, entry):
        line = json.dumps(entry) + "\n"
        if self.size + len(line) > self.max_bytes:
            self.file.close()
            self.number, self.size = self.number + 1, 0
            self.file = open(self.name(self.number), "w")
            if self.number - self.newest > 1:
                self.name(self.number - self.newest).unlink(missing_ok=True)
        self.file.write(line)
        self.size += len(line)

    def close(self):
        self.file.close()


class BadLink:
    """Proxy: UDP towards the control station, TCP towards the drone.

    `events` is a Stream of dicts: a "sent" one when a message enters the link
    and an "arrived" one when it leaves. A lost message has only the first.
    A "link" one says how the way to the drone is from now on."""

    def __init__(self, drone_port, log_path, seed=1, station_port=None, delivered=None):
        """station_port: where a station waits that does not speak first.
        delivered(way, raw): called with every message that got through."""
        self.seed = seed
        self.events = Stream()
        self.log = MessageLog(log_path)
        self.lock = threading.Lock()
        self.station_addr = ("127.0.0.1", station_port) if station_port else None
        self.delivered = delivered
        self.error = None
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.udp.bind(("127.0.0.1", 0))
        self.port = self.udp.getsockname()[1]
        self.tcp = connect_with_retry(drone_port)
        self.held = []          # heap: (when to deliver, number, bytes, entry)
        self.number = 0
        self.set_timeline(CLEAN)
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def set_timeline(self, timeline):
        """Start this timeline now. Messages already on their way still arrive."""
        deciders = {way: Decider(timeline, way, self.seed) for way in (UP, DOWN)}
        for d in deciders.values():
            d.state(0)          # a random link takes a moment to make, do it before the clock starts
        with self.lock:
            self.start, self.deciders = clock.now(), deciders
            self.state = None
            self._watch_state(self.start)
            return self.start

    def _watch_state(self, now):
        state = self.deciders[UP].state(now - self.start)
        if state != self.state:
            self.state = state
            self.events.append({"kind": "link", "t": now, "up": state[0], "loss": state[1], "delay": state[2]})

    def _accept(self, direction, messages, now):
        for kind, raw in messages:
            hold = self.deciders[direction].deliver_after(now - self.start)
            self.number += 1
            entry = {"t": now, "dir": direction, "type": kind, "fate": "lost", "sent_at": None}
            self.events.append({"kind": "sent", "id": self.number, "t": now, "dir": direction,
                                "type": kind, "lost": hold is None})
            if hold is None:
                self.log.write(entry)
            else:
                entry["fate"] = "still held"
                heapq.heappush(self.held, (now + hold, self.number, raw, entry))

    def _flush(self, now):
        while self.held and self.held[0][0] <= now:
            _, number, raw, entry = heapq.heappop(self.held)
            if entry["dir"] == UP:
                self.tcp.sendall(raw)
            elif self.station_addr:
                self.udp.sendto(raw, self.station_addr)
            else:
                continue        # the station has not said anything yet
            entry["fate"], entry["sent_at"] = "delivered", now
            if self.delivered:
                self.delivered(entry["dir"], raw)
            self.log.write(entry)
            self.events.append({"kind": "arrived", "id": number, "t": now, "dir": entry["dir"],
                                "type": entry["type"]})

    def _run(self):
        from_drone, from_station = MessageSplitter(), MessageSplitter()
        try:
            while self.running:
                ready, _, _ = select.select([self.udp, self.tcp], [], [], 0.01 / clock.speed)
                now = clock.now()
                with self.lock:
                    self._watch_state(now)
                    if self.udp in ready:
                        data, self.station_addr = self.udp.recvfrom(65535)
                        self._accept(UP, from_station.feed(data), now)
                    if self.tcp in ready:
                        data = self.tcp.recv(65535)
                        if not data:
                            raise ConnectionError("the simulator closed the connection")
                        self._accept(DOWN, from_drone.feed(data), now)
                    self._flush(now)
        except Exception as e:  # reported by the scenario, never swallowed
            if self.running:
                self.error = e

    def close(self):
        self.running = False
        self.thread.join(timeout=2)
        self.udp.close()
        self.tcp.close()
        for *_, entry in sorted(self.held):
            self.log.write(entry)
        self.log.close()


def connect_with_retry(port, timeout=20):
    # Real seconds: the simulator has to start first.
    end = time.monotonic() + timeout
    while True:
        try:
            s = socket.create_connection(("127.0.0.1", port), timeout=2)
            s.settimeout(None)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return s
        except OSError:
            if time.monotonic() > end:
                raise
            time.sleep(0.2)
