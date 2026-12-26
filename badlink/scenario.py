"""Runs one test: get the drone ready, follow the link's timeline, watch, judge."""
import json
import os
import subprocess
import sys
import traceback
from dataclasses import asdict, dataclass, field
from pathlib import Path

from . import clock, mini_gcs, plan, rules
from .drone import M, PREARM_OK, Observer, Simulator, Station, link_check_script
from .link import BadLink, Timeline
from .recorder import Recorder
from .sticks import StickLink

SPOIL_AT_M = 100        # tests in the air begin this far from home
MISSION = [(400, 0), (400, 400), (0, 400), (0, 800), (400, 800)]
ALTITUDE_M = 20


@dataclass
class Result:
    test: plan.Test
    params: dict
    checks: list = field(default_factory=list)
    facts: dict = field(default_factory=dict)
    timeline: dict = field(default_factory=dict)
    by_hand: bool = False       # somebody changed the link during the flight
    stopped: bool = False       # somebody ended it early
    error: str | None = None

    @property
    def status(self):
        if self.error:
            return "ERROR"
        if self.by_hand or self.stopped or self.test.observed:
            return "OBSERVED"
        return "PASS" if self.checks and all(c.ok for c in self.checks) else "FAIL"


class Watcher:
    """Follows a flight while it happens. This one does nothing; see live.py."""
    stopped = False         # set to True to end the flight early
    by_hand = False         # set to True when somebody changes the link

    def phase(self, text):
        """What the flight is doing now, in plain words."""

    def started(self, **parts):
        """The drone answers. parts: link, station, observer, sticks (or None)."""

    def operator_ready(self, url):
        """A person flies this one: here is their control station."""

    def spoiled(self, start):
        """The link's timeline began at this time."""

    def step(self, number, t):
        """The link moved on to this step."""

    def order(self, order):
        """The operator gives this order for the first time."""


class StayAwake:
    """Asks the Mac not to fall asleep. Closing the lid still does it."""

    def __init__(self):
        self.process = subprocess.Popen(["caffeinate", "-i", "-w", str(os.getpid())]) \
            if sys.platform == "darwin" else None

    def close(self):
        if self.process:
            self.process.terminate()
            self.process.wait()


def run(test, folder, instance, extra_params=None, watcher=None, speed=1):
    """Fly one test. extra_params: more ArduPilot settings, on top of the test's own.
    speed: how many times faster than real time; the drone always starts in real time."""
    test = plan.settle(test)
    result = Result(test, test.params | (extra_params or {}))
    folder = Path(folder)
    parts, watcher = [], watcher or Watcher()
    try:
        _fly(result, folder, instance, parts, watcher, speed)
    except Exception:
        result.error = traceback.format_exc()
    finally:
        for part in reversed(parts):
            try:
                part.close()
            except Exception:
                result.error = (result.error or "") + traceback.format_exc()
        clock.set_speed(1)
        result.by_hand = watcher.by_hand
    if folder.exists():
        (folder / "result.json").write_text(json.dumps(
            {"status": result.status, "test": test.data, "params": result.params, "error": result.error,
             "checks": [asdict(c) for c in result.checks], "facts": result.facts}, indent=1))
    return result


def _fly(result, folder, instance, parts, watcher, speed):
    test = result.test
    parts.append(StayAwake())
    watcher.phase("Starting the simulated drone")
    if test.pilot and speed != 1:
        raise ValueError("the pilot's sticks only work at real speed")
    d = test.drone
    script = link_check_script(d["window"], d["min_heard"]) if d["link_check"] else None
    sim = Simulator(folder, instance, result.params, script)
    parts.append(sim)
    person = test.operator == "mini_gcs"        # a person gives the orders, not this program
    if person:
        gcs = mini_gcs.MiniGcs(folder)
        parts.append(gcs)
        station = mini_gcs.Listener()
        link = BadLink(sim.station_port, folder / "messages.jsonl", test.seed, mini_gcs.VEHICLE, station.delivered)
        parts.append(link)
    else:
        link = BadLink(sim.station_port, folder / "messages.jsonl", test.seed)
        parts.append(link)
        station = Station(link.port)
        parts.append(station)
    observer = Observer(sim.observer_port)
    parts.append(observer)
    sticks = StickLink(instance, observer, test.seed, test.pilot["receiver"]) if test.pilot else None
    if sticks:
        parts.append(sticks)

    def healthy():
        if watcher.stopped:
            raise RuntimeError("stopped by the user")
        sim.check_alive()
        if link.error:
            raise RuntimeError(f"link failed: {link.error}")
        if sticks and sticks.error:
            raise RuntimeError(f"stick link failed: {sticks.error}")
        if person:
            gcs.check_alive()
        for client in (observer,) if person else (station, observer):
            if not client.threads[0].is_alive():
                raise RuntimeError("a connection to the drone failed")

    # --- clean link: prepare ---
    asker = observer if person else station
    asker.must(asker.wait({"HEARTBEAT"}, 0, 30), "no heartbeat from the drone")
    observer.start_streams()
    if any(o.what == "goto" for o in test.orders):
        observer.stream(M.MAVLINK_MSG_ID_POSITION_TARGET_GLOBAL_INT, 2)
    watcher.started(link=link, station=station, observer=observer, sticks=sticks)
    for name, value in result.params.items():
        actual = asker.read_param(name)
        if abs(actual - value) > 1e-4 * max(1, abs(value)):
            raise RuntimeError(f"setup failed: {name} is {actual}, expected {value}")
    if script:
        observer.must(observer.wait({"STATUSTEXT"}, 0, 30, lambda m: m.text == "Link check: running"),
                     "the onboard link check did not start")
    healthy()
    if person:
        _wait_for_person(test, observer, watcher, healthy)
    else:
        _prepare(test, station, observer, watcher, healthy, speed, sticks)
    start = link.set_timeline(test.timeline)
    if sticks:
        sticks.set_timeline(test.timeline, start)
    recorder = Recorder(link, station, observer, folder, sim.process.pid, start, test.orders, sticks)
    parts.append(recorder)
    watcher.spoiled(start)

    # --- the test itself: watch, and give the orders ---
    step = None
    while (now := clock.now()) < start + test.total:
        if watcher.stopped:
            result.stopped = True
            break
        healthy()
        recorder.update()
        number = test.timeline.at(now - start)[0]
        if number != step and not watcher.by_hand:
            step = number
            watcher.step(number, now)
        due = [o for o in recorder.orders if now >= start + o.order.at]
        for o in due:       # a newer order replaces an older one that is still being repeated
            if o.due(now, start) and (o.first is None or o is due[-1]):
                if o.first is None:
                    watcher.order(o.order)
                station.order(o.order.what, o.order.target)
                recorder.order_sent(o, now)
        if test.stop_when_landed and recorder.landed is not None:
            clock.sleep(1)
            break
        clock.sleep(0.05)
    stop = clock.now()
    recorder.update()

    result.facts = recorder.facts(stop)
    result.checks = rules.judge(test, result.facts)
    result.timeline = recorder.timeline()


def _wait_for_person(test, observer, watcher, healthy):
    """The test begins when the drone is ready on the ground, or flies the person's route."""
    observer.stream(M.MAVLINK_MSG_ID_SYS_STATUS, 2)
    watcher.phase("Waiting until the drone knows its position")
    while True:
        healthy()
        t = clock.now()
        status = observer.wait({"SYS_STATUS"}, t, 3)
        if status and status[1].onboard_control_sensors_health & PREARM_OK and observer.distance() is not None:
            break
        clock.sleep(0.5)
    watcher.operator_ready(mini_gcs.URL)
    if test.start == "ground":
        return
    watcher.phase("Your turn: open Mini GCS, draw a route and upload it")
    while observer.mode() != ("AUTO", True):
        healthy()
        clock.sleep(0.1)


def _prepare(test, station, observer, watcher, healthy, speed, sticks=None):
    """Our own station uploads the route and starts the drone."""
    watcher.phase("Sending the route to the drone")
    station.upload_mission(MISSION, ALTITUDE_M)
    watcher.phase("Waiting until the drone knows its position")
    if test.start == "ground":
        station.get_ready_on_the_ground(healthy)
        ready = ("AUTO", False)
        watcher.phase("The drone is ready and waits on the ground")
    else:
        station.set_auto_and_arm(healthy)
        ready = ("AUTO", True)
        watcher.phase("Taking off and starting the route. The link is still perfect")
        end = clock.now() + 90
        while (observer.distance() or 0) < SPOIL_AT_M:
            healthy()
            if clock.now() > end:
                raise RuntimeError(f"setup failed: the drone did not get {SPOIL_AT_M} m away")
            clock.sleep(0.1)
        if test.by_hand:
            ready = ("LOITER", True)
            watcher.phase("The pilot takes over and flies a square by hand")
            sticks.take_over()
            end = clock.now() + 10
            while observer.mode() != ready:
                healthy()
                if clock.now() > end:
                    raise RuntimeError("setup failed: the pilot could not take over")
                clock.sleep(0.1)

    if speed != 1:
        observer.set_speed(speed)
        clock.set_speed(speed)

    # Always begin half a second after a heartbeat, so runs are comparable.
    beat = station.last_beat
    while station.last_beat == beat:
        healthy()
        clock.sleep(0.005)
    clock.sleep(station.last_beat + 0.5 - clock.now())
    if observer.mode() != ready:
        raise RuntimeError(f"setup failed: the drone was not ready, it was in {observer.mode()}")
