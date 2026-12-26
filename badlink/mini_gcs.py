"""Mini GCS as the operator: a person flies the drone from its page, through the
bad link. https://github.com/Nikita-Beliaiev/mini-gcs is a separate program; it is
looked for next to this project, or in the folder named by MINI_GCS.

    Mini GCS page  <->  its bridge  <->  bad link  <->  drone"""
import functools
import os
import socket
import subprocess
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from . import clock
from .drone import M, ROOT, metres
from .link import DOWN, UP
from .stream import Stream

FOLDER = Path(os.environ.get("MINI_GCS") or ROOT.parent / "mini-gcs")
BRIDGE = FOLDER / "bridge/.venv/bin/gcs-bridge"
PAGE = FOLDER / "dist"
VEHICLE, STATION, WEB = 14550, 8788, 4173       # the bridge only accepts pages from a few addresses, 4173 is one
URL = f"http://127.0.0.1:{WEB}/?server=ws://127.0.0.1:{STATION}"


def installed():
    return BRIDGE.exists() and (PAGE / "index.html").exists()


class Quiet(SimpleHTTPRequestHandler):
    def log_message(self, *_):
        pass


class MiniGcs:
    """The bridge and the page, for one flight."""

    def __init__(self, folder):
        if not installed():
            raise RuntimeError(f"Mini GCS is not set up in {FOLDER.name}, see README.md")
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            try:
                s.bind(("127.0.0.1", VEHICLE))
            except OSError:
                raise RuntimeError(f"another control station already uses port {VEHICLE}") from None
        self.web = ThreadingHTTPServer(("127.0.0.1", WEB), functools.partial(Quiet, directory=str(PAGE)))
        self.web.daemon_threads = True
        threading.Thread(target=self.web.serve_forever, daemon=True).start()
        self.out = open(Path(folder) / "mini_gcs.log", "w")
        self.process = subprocess.Popen(
            [str(BRIDGE), "--vehicle-port", str(VEHICLE), "--port", str(STATION),
             "--tlog", str(Path(folder).resolve() / "mini_gcs.tlog")],
            stdout=self.out, stderr=subprocess.STDOUT)

    def check_alive(self):
        if self.process.poll() is not None:
            raise RuntimeError("the Mini GCS bridge stopped, see mini_gcs.log")

    def close(self):
        self.process.terminate()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.out.close()
        self.web.shutdown()
        self.web.server_close()


class Listener:
    """Stands where our own control station would: hears what the link delivers
    to Mini GCS and which routes reach the drone, but never says anything."""

    def __init__(self):
        self.inbox, self.routes = Stream(), Stream()    # (time, message), (time, [(north, east), ...])
        self.parsers = {way: M.MAVLink(None) for way in (UP, DOWN)}
        for p in self.parsers.values():
            p.robust_parsing = True
        self.items, self.expected = {}, 0

    def delivered(self, way, raw):
        for m in self.parsers[way].parse_buffer(raw) or []:
            kind = m.get_type()
            if way == DOWN and kind != "BAD_DATA":
                self.inbox.append((clock.now(), m))
            elif kind == "MISSION_COUNT" and m.mission_type == M.MAV_MISSION_TYPE_MISSION:
                self.items, self.expected = {}, m.count
            elif kind == "MISSION_ITEM_INT" and m.mission_type == M.MAV_MISSION_TYPE_MISSION:
                new = m.seq not in self.items
                self.items[m.seq] = m
                if new and len(self.items) == self.expected:
                    points = [self.items[i] for i in sorted(self.items) if i > 0]       # number 0 is home
                    self.routes.append((clock.now(), [metres(p.x, p.y) for p in points
                                                      if p.command == M.MAV_CMD_NAV_WAYPOINT]))

    def stream(self, *_):
        """The bridge asks for the messages it needs itself."""

    def close(self):
        pass
