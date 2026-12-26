"""The bad link: sits between the control station and the drone and spoils
whole MAVLink messages (never single bytes) in both directions."""
import json
import os
import random
import select
import socket
import threading
import time
from collections import deque
from dataclasses import dataclass

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import ardupilotmega as mavlink  # noqa: E402

UP = "to_drone"
DOWN = "to_station"


@dataclass(frozen=True)
class Profile:
    """How the link misbehaves. The default is a perfect link."""
    name: str = "clean"
    cut: bool = False       # nothing gets through
    loss: float = 0.0       # chance (0..1) that a message is lost
    delay: float = 0.0      # seconds added to every message
    down_s: float = 0.0     # flapping: seconds down, then...
    up_s: float = 0.0       # ...seconds up, repeated

    def is_up(self, t):
        """Is the link up, t seconds after this profile was switched on?"""
        if self.cut:
            return False
        if self.down_s:
            return t % (self.down_s + self.up_s) >= self.down_s
        return True


class Decider:
    """Decides the fate of each message in one direction.
    A fixed seed gives the same sequence of losses every time."""

    def __init__(self, profile, seed):
        self.profile = profile
        self.random = random.Random(seed)

    def deliver_after(self, t):
        """Seconds to hold a message that arrives at time t, or None if it is lost."""
        if not self.profile.is_up(t):
            return None
        if self.profile.loss and self.random.random() < self.profile.loss:
            return None
        return self.profile.delay


class MessageSplitter:
    """Turns a stream of bytes into whole MAVLink messages."""

    def __init__(self):
        self.parser = mavlink.MAVLink(None)
        self.parser.robust_parsing = True

    def feed(self, data):
        return [(m.get_type(), bytes(m.get_msgbuf()))
                for m in self.parser.parse_buffer(data) or []
                if m.get_type() != "BAD_DATA"]


class BadLink:
    """Proxy: UDP towards the control station, TCP towards the drone."""

    def __init__(self, drone_port, log_path, seed=1):
        self.seed = seed
        self.log = []           # dicts: t, dir, type, fate, sent_at
        self.log_path = log_path
        self.lock = threading.Lock()
        self.station_addr = None
        self.error = None
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.udp.bind(("127.0.0.1", 0))
        self.port = self.udp.getsockname()[1]
        self.tcp = connect_with_retry(drone_port)
        self.queues = {UP: deque(), DOWN: deque()}
        self.set_profile(Profile())
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def set_profile(self, profile):
        with self.lock:
            self.profile = profile
            self.since = time.monotonic()
            self.deciders = {UP: Decider(profile, self.seed),
                             DOWN: Decider(profile, self.seed + 1000)}
            return self.since

    def _accept(self, direction, messages, now):
        for kind, raw in messages:
            hold = self.deciders[direction].deliver_after(now - self.since)
            entry = {"t": now, "dir": direction, "type": kind,
                     "fate": "lost" if hold is None else "queued", "sent_at": None}
            self.log.append(entry)
            if hold is not None:
                self.queues[direction].append((now + hold, raw, entry))

    def _flush(self, now):
        for direction, queue in self.queues.items():
            while queue and queue[0][0] <= now:
                _, raw, entry = queue.popleft()
                if direction == UP:
                    self.tcp.sendall(raw)
                elif self.station_addr:
                    self.udp.sendto(raw, self.station_addr)
                else:
                    entry["fate"] = "no station"
                    continue
                entry["fate"], entry["sent_at"] = "delivered", now

    def _run(self):
        from_drone, from_station = MessageSplitter(), MessageSplitter()
        try:
            while self.running:
                ready, _, _ = select.select([self.udp, self.tcp], [], [], 0.01)
                now = time.monotonic()
                with self.lock:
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
        with open(self.log_path, "w") as f:
            for entry in self.log:
                f.write(json.dumps(entry) + "\n")


def connect_with_retry(port, timeout=20):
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
