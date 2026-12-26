"""Runs one scenario: take off, start the mission, spoil the link, watch, judge."""
import time
import traceback
from dataclasses import dataclass, field
from pathlib import Path

from . import rules
from .drone import M, Observer, Simulator, Station
from .link import DOWN, UP, BadLink

SPOIL_AT_M = 100        # spoil the link this far from home
MISSION = [(400, 0), (400, 400), (0, 400), (0, 800), (400, 800)]
ALTITUDE_M = 20


@dataclass
class Result:
    scenario: rules.Scenario
    params: dict
    link_check: bool = True
    checks: list = field(default_factory=list)
    facts: dict = field(default_factory=dict)
    timeline: dict = field(default_factory=dict)
    error: str | None = None

    @property
    def status(self):
        if self.error:
            return "ERROR"
        return "PASS" if self.checks and all(c.ok for c in self.checks) else "FAIL"


class Watcher:
    """Follows a flight while it happens. This one does nothing; see live.py."""
    stopped = False         # set to True to end the flight early

    def phase(self, text):
        """What the flight is doing now, in plain words."""

    def started(self, **parts):
        """The drone answers. parts: link, station, observer."""

    def spoiled(self, start):
        """The link went bad at this time."""


def run(scenario, folder, instance, params, seed=1, link_check=True, watcher=None):
    """Fly one scenario. link_check: also run onboard/link_check.lua on the drone."""
    result = Result(scenario, params | {"SCR_ENABLE": int(link_check)}, link_check)
    folder = Path(folder)
    parts = []
    try:
        _fly(result, folder, instance, seed, parts, watcher or Watcher())
    except Exception:
        result.error = traceback.format_exc()
    finally:
        for part in reversed(parts):
            try:
                part.close()
            except Exception:
                result.error = (result.error or "") + traceback.format_exc()
    return result


def _fly(result, folder, instance, seed, parts, watcher):
    sc = result.scenario
    watcher.phase("Starting the simulated drone")
    sim = Simulator(folder, instance, result.params, result.link_check)
    parts.append(sim)
    link = BadLink(sim.station_port, folder / "messages.jsonl", seed)
    parts.append(link)
    station = Station(link.port)
    parts.append(station)
    observer = Observer(sim.observer_port)
    parts.append(observer)

    def healthy():
        if watcher.stopped:
            raise RuntimeError("stopped by the user")
        sim.check_alive()
        if link.error:
            raise RuntimeError(f"link failed: {link.error}")

    # --- clean link: prepare and take off ---
    station.must(station.wait({"HEARTBEAT"}, 0, 30), "no heartbeat from the drone")
    observer.start_streams()
    watcher.started(link=link, station=station, observer=observer)
    for name, value in result.params.items():
        actual = station.read_param(name)
        if abs(actual - value) > 1e-4:
            raise RuntimeError(f"setup failed: {name} is {actual}, expected {value}")
    if result.link_check:
        station.must(observer.wait({"STATUSTEXT"}, 0, 30, lambda m: m.text == "Link check: running"),
                     "the onboard link check did not start")
    healthy()
    watcher.phase("Sending the route to the drone")
    station.upload_mission(MISSION, ALTITUDE_M)
    watcher.phase("Waiting until the drone knows its position")
    station.set_auto_and_arm(healthy)
    watcher.phase("Taking off and starting the route. The link is still perfect")
    end = time.monotonic() + 90
    while True:
        healthy()
        position = observer.positions(time.monotonic() - 2)
        if position and position[-1][2] >= SPOIL_AT_M:
            break
        if time.monotonic() > end:
            raise RuntimeError(f"setup failed: the drone did not get {SPOIL_AT_M} m away")
        time.sleep(0.1)

    # Always spoil the link half a second after a heartbeat, so runs are comparable.
    beat = station.last_beat
    while station.last_beat == beat:
        healthy()
        time.sleep(0.005)
    time.sleep(max(0, station.last_beat + 0.5 - time.monotonic()))
    if observer.modes()[-1][1:] != ("AUTO", True):
        raise RuntimeError("setup failed: the drone was not flying its mission")
    start = link.set_profile(sc.profile)
    watcher.spoiled(start)

    # --- bad link: watch, and give the order if the scenario has one ---
    first_order = last_order = confirmed = None
    while time.monotonic() < start + sc.watch_s:
        healthy()
        now = time.monotonic()
        if sc.command_at is not None and now >= start + sc.command_at:
            if first_order and confirmed is None:
                ack = station.wait({"COMMAND_ACK"}, first_order, 0,
                                   lambda m: m.command == M.MAV_CMD_NAV_RETURN_TO_LAUNCH
                                   and m.result == M.MAV_RESULT_ACCEPTED)
                confirmed = ack[0] if ack else None
            if first_order is None or (sc.retry and confirmed is None and now - last_order >= 1):
                station.command(M.MAV_CMD_NAV_RETURN_TO_LAUNCH)
                last_order = now
                first_order = first_order or now
        if sc.until_landed and not observer.modes()[-1][2]:
            time.sleep(1)
            break
        time.sleep(0.05)
    stop = time.monotonic()

    # --- facts ---
    modes = observer.modes(start)
    positions = observer.positions(start)
    if len(positions) < 10 or stop - positions[-1][0] > 2:
        raise RuntimeError("the observer lost the drone, results would be meaningless")
    rtl = next((t for t, mode, _ in modes if mode == "RTL"), None)
    disarmed = next((t for t, _, armed in modes if not armed), None)
    texts = [(t - start, s) for t, s in observer.texts(start)]
    trigger = next((s for t, s in texts if s.startswith(("GCS Failsafe", "Link check:"))), None)
    beats = [e for e in list(link.log) if e["dir"] == UP and e["type"] == "HEARTBEAT" and e["t"] >= start - 2]
    arrived = [e["sent_at"] for e in beats if e["fate"] == "delivered" and e["sent_at"] <= stop]
    longest_gap = lambda until: max(b - a for a, b in zip(
        [t for t in arrived if t <= until], [t for t in arrived if t <= until][1:] + [until]))
    during = [e for e in list(link.log) if e["t"] >= start]
    result.facts = f = {
        "watched_s": stop - start,
        "clock_ratio": (positions[-1][1] - positions[0][1]) / (positions[-1][0] - positions[0][0]),
        "modes": list(dict.fromkeys(mode for _, mode, _ in modes)),
        "rtl_s": rtl and rtl - start,
        "trigger": trigger,
        "rtl_before_command": bool(rtl and (first_order is None or rtl < first_order)),
        "command_s": rtl - first_order if rtl and first_order and rtl >= first_order else None,
        "confirm_s": confirmed and confirmed - first_order,
        "order_at_s": first_order and first_order - start,
        "disarmed_s": disarmed and disarmed - start,
        "final_distance_m": positions[-1][2],
        "max_distance_m": max(p[2] for p in positions),
        "longest_heartbeat_gap_s": longest_gap(stop),
        "gap_before_return_s": longest_gap(rtl or stop),
        "messages": {d: {"sent": sum(e["dir"] == d for e in during),
                         "lost": sum(e["dir"] == d and e["fate"] == "lost" for e in during)}
                     for d in (UP, DOWN)},
        "texts": texts,
    }
    result.checks = rules.judge(sc.key, f)
    result.timeline = {
        "positions": [(t - start, d, a) for t, _, d, a in positions],
        "modes": [(t - start, mode if armed else "MOTORS OFF") for t, mode, armed in modes],
        "heartbeats": [(e["t"] - start, e["fate"] != "lost") for e in beats if e["t"] >= start],
    }
