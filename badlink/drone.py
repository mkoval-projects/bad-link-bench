"""The simulated drone (ArduPilot SITL) and the two programs that talk to it:
the control station (through the bad link) and an observer (clean link)."""
import math
import os
import re
import subprocess
import threading
from pathlib import Path

from . import clock
from .stream import Stream

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
ROOT = Path(__file__).resolve().parent.parent
HOME = (43.095, 11.645)      # the demo field of Mini GCS, so that its map and terrain fit
MODES = {0: "STABILIZE", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND"}
AUTO = 3
PREARM_OK = M.MAV_SYS_STATUS_PREARM_CHECK


def link_check_script(window, min_heard):
    """onboard/link_check.lua with this test's numbers in it."""
    lua = (ROOT / "onboard/link_check.lua").read_text()
    for name, value in (("WINDOW_MS", window * 1000), ("MIN_HEARD", min_heard)):
        lua, found = re.subn(rf"^local {name} = \d+", f"local {name} = {value}", lua, flags=re.M)
        assert found == 1, f"{name} not found in link_check.lua"
    return lua


class Simulator:
    """One ArduPilot process in its own folder."""

    def __init__(self, folder, instance, params, script=None):
        self.folder = Path(folder).resolve()
        self.folder.mkdir(parents=True, exist_ok=True)
        if script:
            (self.folder / "scripts").mkdir()
            (self.folder / "scripts/link_check.lua").write_text(script)
        extra = self.folder / "extra.parm"
        extra.write_text("".join(f"{k} {v}\n" for k, v in params.items()))
        self.station_port = 5760 + 10 * instance
        self.observer_port = 5762 + 10 * instance
        self.out = open(self.folder / "simulator.log", "w")
        self.process = subprocess.Popen(
            [str(ROOT / "sim/arducopter"), "--model", "quad", "--speedup", "1",
             "--home", f"{HOME[0]},{HOME[1]},302,0", f"-I{instance}", "-w",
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
    """A MAVLink program that remembers the newest messages it received."""

    def __init__(self, address, sysid):
        self.conn = mavutil.mavlink_connection(address, source_system=sysid, source_component=190)
        self.inbox = Stream()   # (time, message)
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
                self.inbox.append((clock.now(), m))
                self.changed.notify_all()

    def send(self, name, *args):
        with self.send_lock:
            getattr(self.conn.mav, name + "_send")(*args)

    def command(self, cmd, *params):
        params = list(params) + [0] * (7 - len(params))
        self.send("command_long", 1, 1, cmd, 0, *params)

    def stream(self, msg_id, hz):
        """Ask the drone to send this message hz times a second."""
        t = clock.now()
        self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
        ack = self.wait({"COMMAND_ACK"}, t, 5, lambda m: m.command == M.MAV_CMD_SET_MESSAGE_INTERVAL)
        if ack is None or ack[1].result != M.MAV_RESULT_ACCEPTED:
            raise RuntimeError("setup failed: cannot set message rate")

    def wait(self, kinds, since, timeout, test=lambda m: True):
        """First (time, message) of these kinds received after `since`, or None."""
        end = clock.now() + timeout
        with self.changed:
            box, position = self.inbox.newer(since, lambda item: item[0])
            while True:
                for t, m in box:
                    if t >= since and m.get_type() in kinds and test(m):
                        return t, m
                left = end - clock.now()
                if left <= 0:
                    return None
                self.changed.wait(left / clock.speed)
                box, _, position = self.inbox.since(position)

    def must(self, result, what):
        if result is None:
            raise RuntimeError(f"setup failed: {what}")
        return result

    def read_param(self, name):
        for _ in range(5):
            t = clock.now()
            self.send("param_request_read", 1, 1, name.encode(), -1)
            got = self.wait({"PARAM_VALUE"}, t, 2, lambda m: m.param_id == name)
            if got:
                return got[1].param_value
        raise RuntimeError(f"setup failed: cannot read {name}")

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
        due = clock.now()
        while self.running:
            self.last_beat = clock.now()
            self.send("heartbeat", M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            due += 1.0
            if clock.now() - due > 3:       # after a long stall, do not send a burst
                due = clock.now()
            clock.sleep(max(0, due - clock.now()))

    def upload_mission(self, points, altitude):
        """Take off, then keep visiting points given as (metres north, metres east)."""
        rel = M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        items = [(rel, M.MAV_CMD_NAV_WAYPOINT, HOME, 0, 0, 0),    # slot 0 is home
                 (rel, M.MAV_CMD_NAV_TAKEOFF, HOME, altitude, 0, 0)]
        items += [(rel, M.MAV_CMD_NAV_WAYPOINT, offset(*p), altitude, 0, 0) for p in points]
        items.append((rel, M.MAV_CMD_DO_JUMP, (0, 0), 0, 2, -1))    # then again from the first point, forever
        give_up = clock.now() + 30
        t = clock.now()
        self.send("mission_count", 1, 1, len(items))
        while True:
            t, m = self.must(self.wait({"MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"}, t, 5),
                             "mission upload got no answer")
            if m.get_type() == "MISSION_ACK":
                if m.type == M.MAV_MISSION_ACCEPTED:
                    return
                # Just after start the drone has not opened its mission storage yet.
                if m.type != M.MAV_MISSION_NO_SPACE or clock.now() > give_up:
                    raise RuntimeError(f"setup failed: mission refused, code {m.type}")
                clock.sleep(0.5)
                t = clock.now()
                self.send("mission_count", 1, 1, len(items))
                continue
            frame, cmd, (lat, lon), alt, p1, p2 = items[m.seq]
            self.send("mission_item_int", 1, 1, m.seq, frame, cmd, 0, 1, p1, p2, 0, 0,
                      round(lat * 1e7), round(lon * 1e7), alt)
            t = clock.now()

    def order(self, what, target=None):
        """What the operator can order. Each message can get lost on its own."""
        if what == "goto":
            lat, lon = offset(*target)
            self.send("command_int", 1, 1, M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, M.MAV_CMD_DO_REPOSITION, 0, 0,
                      -1, M.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, math.nan, round(lat * 1e7), round(lon * 1e7), 20)
        elif what == "home":
            self.command(M.MAV_CMD_NAV_RETURN_TO_LAUNCH)
        else:
            self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, AUTO)
            self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def get_ready_on_the_ground(self, healthy=lambda: None):
        """Everything but starting the motors: route loaded, position known, checks passed."""
        self.stream(M.MAVLINK_MSG_ID_SYS_STATUS, 2)
        end = clock.now() + 120
        while clock.now() < end:
            healthy()
            t = clock.now()
            beat = self.wait({"HEARTBEAT"}, t, 3)
            if beat is None or beat[1].custom_mode != AUTO:
                self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, AUTO)
                continue
            status = self.wait({"SYS_STATUS"}, t, 3)
            if status and status[1].onboard_control_sensors_health & PREARM_OK:
                return
            clock.sleep(1)
        raise RuntimeError("setup failed: the drone did not get ready to start")

    def set_auto_and_arm(self, healthy=lambda: None):
        end = clock.now() + 90     # the drone needs time to get a position fix
        while clock.now() < end:
            healthy()
            # While starting up, the simulated remote control can switch the mode
            # back, so check it on a fresh heartbeat before every attempt.
            t = clock.now()
            beat = self.wait({"HEARTBEAT"}, t, 3)
            if beat is None or beat[1].custom_mode != AUTO:
                self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, AUTO)
                continue
            t = clock.now()
            self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            ack = self.wait({"COMMAND_ACK"}, t, 2,
                            lambda m: m.command == M.MAV_CMD_COMPONENT_ARM_DISARM)
            if ack and ack[1].result == M.MAV_RESULT_ACCEPTED:
                return
            clock.sleep(1)
        raise RuntimeError("setup failed: the drone refused to arm")


class Observer(Client):
    """Watches the drone on a separate clean link. It never sends heartbeats,
    so the drone does not mistake it for the operator."""

    def __init__(self, port):
        super().__init__(f"tcp:127.0.0.1:{port}", sysid=254)

    def start_streams(self):
        self.stream(M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5)
        self.stream(M.MAVLINK_MSG_ID_HEARTBEAT, 5)

    def set_speed(self, speed):
        """Run the simulation this many times faster than real time."""
        t = clock.now()
        self.send("param_set", 1, 1, b"SIM_SPEEDUP", speed, M.MAV_PARAM_TYPE_REAL32)
        if not self.wait({"PARAM_VALUE"}, t, 5, lambda m: m.param_id == "SIM_SPEEDUP" and m.param_value == speed):
            raise RuntimeError("setup failed: cannot change the simulator's speed")

    def distance(self):
        """Metres from home now, or None if there is no fresh position."""
        box, _ = self.inbox.newer(clock.now() - 2, lambda item: item[0])
        return next((distance_from_home(m.lat / 1e7, m.lon / 1e7) for _, m in reversed(box)
                     if m.get_type() == "GLOBAL_POSITION_INT"), None)

    def mode(self):
        """(mode name, motors on)"""
        box, _ = self.inbox.newer(clock.now() - 5, lambda item: item[0])
        return next((mode_of(m) for _, m in reversed(box) if m.get_type() == "HEARTBEAT"), (None, False))


def mode_of(heartbeat):
    return (MODES.get(heartbeat.custom_mode, str(heartbeat.custom_mode)),
            bool(heartbeat.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED))


def offset(north, east):
    lat, lon = HOME
    return lat + north / 111_320, lon + east / (111_320 * math.cos(math.radians(lat)))


def metres(lat, lon):
    """MAVLink's whole-number coordinates as metres north and east of home."""
    return ((lat / 1e7 - HOME[0]) * 111_320,
            (lon / 1e7 - HOME[1]) * 111_320 * math.cos(math.radians(HOME[0])))


def distance_from_home(lat, lon):
    return math.hypot(*metres(lat * 1e7, lon * 1e7))
