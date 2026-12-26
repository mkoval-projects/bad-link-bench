"""The simulated drone (ArduPilot SITL) and the two programs that talk to it:
the control station (through the bad link) and an observer (clean link)."""
import math
import os
import shutil
import subprocess
import threading
import time
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
ROOT = Path(__file__).resolve().parent.parent
HOME = (-35.363261, 149.165230)
MODES = {0: "STABILIZE", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND"}
AUTO = 3


class Simulator:
    """One ArduPilot process in its own folder."""

    def __init__(self, folder, instance, params, link_check=False):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        if link_check:
            (self.folder / "scripts").mkdir()
            shutil.copy(ROOT / "onboard/link_check.lua", self.folder / "scripts")
        extra = self.folder / "extra.parm"
        extra.write_text("".join(f"{k} {v}\n" for k, v in params.items()))
        self.station_port = 5760 + 10 * instance
        self.observer_port = 5762 + 10 * instance
        self.out = open(self.folder / "simulator.log", "w")
        self.process = subprocess.Popen(
            [str(ROOT / "sim/arducopter"), "--model", "quad", "--speedup", "1",
             "--home", f"{HOME[0]},{HOME[1]},584,0", f"-I{instance}", "-w",
             "--defaults", f"{ROOT / 'sim/copter.parm'},{extra}"],
            cwd=self.folder, stdout=self.out, stderr=subprocess.STDOUT)

    def check_alive(self):
        if self.process.poll() is not None:
            raise RuntimeError(f"simulator stopped, see {self.folder / 'simulator.log'}")

    def close(self):
        self.process.terminate()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.out.close()


class Client:
    """A MAVLink program that remembers every message it receives."""

    def __init__(self, address, sysid):
        self.conn = mavutil.mavlink_connection(address, source_system=sysid, source_component=190)
        self.inbox = []         # (time, message)
        self.changed = threading.Condition()
        self.send_lock = threading.Lock()
        self.running = True
        self.threads = [threading.Thread(target=self._read, daemon=True)]
        self.threads[0].start()

    def _read(self):
        while self.running:
            m = self.conn.recv_match(blocking=True, timeout=0.2)
            if m is None or m.get_type() == "BAD_DATA":
                continue
            if m.get_srcSystem() != 1:      # only the drone's own messages
                continue
            with self.changed:
                self.inbox.append((time.monotonic(), m))
                self.changed.notify_all()

    def send(self, name, *args):
        with self.send_lock:
            getattr(self.conn.mav, name + "_send")(*args)

    def command(self, cmd, *params):
        params = list(params) + [0] * (7 - len(params))
        self.send("command_long", 1, 1, cmd, 0, *params)

    def stream(self, msg_id, hz):
        """Ask the drone to send this message hz times a second."""
        t = time.monotonic()
        self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
        ack = self.wait({"COMMAND_ACK"}, t, 5, lambda m: m.command == M.MAV_CMD_SET_MESSAGE_INTERVAL)
        if ack is None or ack[1].result != M.MAV_RESULT_ACCEPTED:
            raise RuntimeError("setup failed: cannot set message rate")

    def wait(self, kinds, since, timeout, test=lambda m: True):
        """First (time, message) of these kinds received after `since`, or None."""
        end = time.monotonic() + timeout
        i = 0
        with self.changed:
            while True:
                while i < len(self.inbox):
                    t, m = self.inbox[i]
                    i += 1
                    if t >= since and m.get_type() in kinds and test(m):
                        return t, m
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.changed.wait(left)

    def close(self):
        self.running = False
        for t in self.threads:
            t.join(timeout=2)
        self.conn.close()


class Station(Client):
    """The operator's control station. Sends a heartbeat every second."""

    def __init__(self, port):
        super().__init__(f"udpout:127.0.0.1:{port}", sysid=255)
        self.last_beat = 0.0
        t = threading.Thread(target=self._beat, daemon=True)
        self.threads.append(t)
        t.start()

    def _beat(self):
        due = time.monotonic()
        while self.running:
            self.last_beat = time.monotonic()
            self.send("heartbeat", M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            due += 1.0
            time.sleep(max(0, due - time.monotonic()))

    def must(self, result, what):
        if result is None:
            raise RuntimeError(f"setup failed: {what}")
        return result

    def read_param(self, name):
        for _ in range(5):
            t = time.monotonic()
            self.send("param_request_read", 1, 1, name.encode(), -1)
            got = self.wait({"PARAM_VALUE"}, t, 2, lambda m: m.param_id == name)
            if got:
                return got[1].param_value
        raise RuntimeError(f"setup failed: cannot read {name}")

    def upload_mission(self, points, altitude):
        """Take off, then visit points given as (metres north, metres east)."""
        rel = M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        items = [(rel, M.MAV_CMD_NAV_WAYPOINT, HOME, 0),    # slot 0 is home
                 (rel, M.MAV_CMD_NAV_TAKEOFF, HOME, altitude)]
        items += [(rel, M.MAV_CMD_NAV_WAYPOINT, offset(*p), altitude) for p in points]
        give_up = time.monotonic() + 30
        t = time.monotonic()
        self.send("mission_count", 1, 1, len(items))
        while True:
            t, m = self.must(self.wait({"MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"}, t, 5),
                             "mission upload got no answer")
            if m.get_type() == "MISSION_ACK":
                if m.type == M.MAV_MISSION_ACCEPTED:
                    return
                # Just after start the drone has not opened its mission storage yet.
                if m.type != M.MAV_MISSION_NO_SPACE or time.monotonic() > give_up:
                    raise RuntimeError(f"setup failed: mission refused, code {m.type}")
                time.sleep(0.5)
                t = time.monotonic()
                self.send("mission_count", 1, 1, len(items))
                continue
            frame, cmd, (lat, lon), alt = items[m.seq]
            self.send("mission_item_int", 1, 1, m.seq, frame, cmd, 0, 1, 0, 0, 0, 0,
                      round(lat * 1e7), round(lon * 1e7), alt)
            t = time.monotonic()

    def set_auto_and_arm(self, healthy=lambda: None):
        end = time.monotonic() + 90     # the drone needs time to get a position fix
        while time.monotonic() < end:
            healthy()
            # While starting up, the simulated remote control can switch the mode
            # back, so check it on a fresh heartbeat before every attempt.
            t = time.monotonic()
            beat = self.wait({"HEARTBEAT"}, t, 3)
            if beat is None or beat[1].custom_mode != AUTO:
                self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, AUTO)
                continue
            t = time.monotonic()
            self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            ack = self.wait({"COMMAND_ACK"}, t, 2,
                            lambda m: m.command == M.MAV_CMD_COMPONENT_ARM_DISARM)
            if ack and ack[1].result == M.MAV_RESULT_ACCEPTED:
                return
            time.sleep(1)
        raise RuntimeError("setup failed: the drone refused to arm")


class Observer(Client):
    """Watches the drone on a separate clean link. It never sends heartbeats,
    so the drone does not mistake it for the operator."""

    def __init__(self, port):
        super().__init__(f"tcp:127.0.0.1:{port}", sysid=254)

    def start_streams(self):
        self.stream(M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5)
        self.stream(M.MAVLINK_MSG_ID_HEARTBEAT, 5)

    def positions(self, since=0):
        """[(time, drone clock in s, metres from home, altitude in m)]"""
        with self.changed:
            box = [(t, m) for t, m in self.inbox if t >= since and m.get_type() == "GLOBAL_POSITION_INT"]
        return [(t, m.time_boot_ms / 1000, distance_from_home(m.lat / 1e7, m.lon / 1e7),
                 m.relative_alt / 1000) for t, m in box]

    def modes(self, since=0):
        """[(time, mode name, motors armed)]"""
        with self.changed:
            box = [(t, m) for t, m in self.inbox if t >= since and m.get_type() == "HEARTBEAT"]
        return [(t, MODES.get(m.custom_mode, str(m.custom_mode)),
                 bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)) for t, m in box]

    def texts(self, since=0):
        with self.changed:
            return [(t, m.text) for t, m in self.inbox if t >= since and m.get_type() == "STATUSTEXT"]


def offset(north, east):
    lat, lon = HOME
    return lat + north / 111_320, lon + east / (111_320 * math.cos(math.radians(lat)))


def distance_from_home(lat, lon):
    north = (lat - HOME[0]) * 111_320
    east = (lon - HOME[1]) * 111_320 * math.cos(math.radians(HOME[0]))
    return math.hypot(north, east)
