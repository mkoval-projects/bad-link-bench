"""Turns the endless flow of messages into facts while a test runs. It keeps
summaries, not messages, so 7 days need no more memory than an hour."""
import csv
import math
import os
import shutil
import subprocess
import time
from collections import deque

from . import clock
from .drone import M, distance_from_home, metres, mode_of
from .link import DOWN, UP
from .stream import Buckets, Curve, beat_buckets

RETRY_S = 1
SILENT_S = 10                       # the observer must hear the drone at least this often
OLD_STICKS_S = 0.2                  # older stick positions than this count as old
MIN_FREE_BYTES = 2_000_000_000      # stop before the disk is full
ORDER_ACK = {"home": M.MAV_CMD_NAV_RETURN_TO_LAUNCH, "start": M.MAV_CMD_COMPONENT_ARM_DISARM,
             "goto": M.MAV_CMD_DO_REPOSITION}


class FirstAndLast:
    """The first and the newest items of a list that may grow for days."""

    def __init__(self, first=200, last=200):
        self.first, self.last, self.room, self.total = [], deque(maxlen=last), first, 0

    def append(self, item):
        self.total += 1
        (self.first if len(self.first) < self.room else self.last).append(item)

    def __iter__(self):
        return iter([*self.first, *self.last])


class OrderState:
    def __init__(self, order):
        self.order = order
        self.first = self.last = self.works = self.confirmed = None
        self.replaced = None            # a newer order was given before this one worked
        self.already = False
        self.sent = 0
        self.up_at_first = self.up_needed = None    # seconds of working link: before it, and until it worked

    def due(self, now, start):
        if now < start + self.order.at:
            return False
        return self.first is None or (self.order.repeat and self.confirmed is None and now - self.last >= RETRY_S)

    def done_by(self, mode, armed, target=None):
        """Does the drone do what this order says? target: where it is flying to, for "goto"."""
        if self.order.what == "goto":
            return mode == "GUIDED" and target is not None and math.dist(target, self.order.target) < 2
        return mode == "RTL" if self.order.what == "home" else mode == "AUTO" and armed


class Tally:
    """How one link has been so far: connected time, silences, reconnections."""

    def __init__(self, start):
        self.start = self.since = start
        self.up, self.loss = True, 0.0
        self.up_s = self.good_s = 0.0               # connected time, and the same without the lost share
        self.silence = self.longest_silence = 0.0
        self.connections = 0
        self.bands = Buckets(1000, lambda a, b: (a[0], a[1] + b[1], a[2] + b[2]))   # (time, seconds, seconds up)

    def until(self, t):
        """Add up the time the link has spent in its present state."""
        dt = max(t - self.since, 0)
        if not dt:
            return
        self.bands.add((self.since - self.start, dt, dt * self.up))
        self.up_s += dt * self.up
        self.good_s += dt * self.up * (1 - self.loss)
        self.silence = 0.0 if self.up else self.silence + dt
        self.longest_silence = max(self.longest_silence, self.silence)
        self.since = t

    def change(self, t, up, loss):
        self.until(t)
        self.connections += up and not self.up
        self.up, self.loss = up, loss

    def connected(self, t):
        """Seconds of working link from the start until t."""
        return self.up_s + max(t - self.since, 0) * self.up

    def facts(self, seconds):
        return {"connected": self.up_s / seconds, "quality": self.good_s / seconds,
                "longest_silence_s": self.longest_silence, "connections": self.connections}


class Recorder:
    def __init__(self, link, station, observer, folder, simulator_pid, start, orders, sticks=None):
        self.link, self.station, self.observer = link, station, observer
        self.folder, self.start = folder, start
        self.pids = [os.getpid(), simulator_pid]
        self.orders = [OrderState(o) for o in orders]
        time_of = lambda item: item[0]
        self.at = {"observer": observer.inbox.newer(start, time_of)[1] - len(observer.inbox.newer(start, time_of)[0]),
                   "station": station.inbox.newer(start, time_of)[1] - len(station.inbox.newer(start, time_of)[0])}
        recent, position = link.events.newer(start - 2, lambda e: e["t"])
        self.at["link"] = position - len(recent)
        self.sticks, self.stick_tally = sticks, Tally(start) if sticks else None
        if sticks:
            recent, position = sticks.events.newer(start, lambda e: e["t"])
            self.at["sticks"] = position - len(recent)
        self.by_hand_s = self.old_sticks_s = self.oldest_sticks = 0.0
        self.last_update = start

        self.first_fix = self.last_fix = None       # (our time, drone clock in s)
        self.last_heard = start
        self.distance = self.max_distance = 0.0
        self.curve = Curve()
        self.mode, self.armed = None, None
        self.modes_seen, self.modes = [], FirstAndLast()
        self.home_alone = FirstAndLast(50, 50)      # times the drone went home without an order
        self.landed = None
        self.texts, self.triggers = FirstAndLast(), FirstAndLast(50, 50)
        self.beats = beat_buckets()
        self.last_beat, self.gap, self.gap_before_home = None, 0.0, None
        self.count = {d: {"sent": 0, "lost": 0} for d in (UP, DOWN)}
        self.command_arrived = None
        self.target = None                          # of the newest "goto" the drone accepted
        self.tally = Tally(start)
        self.memory = []
        self.peak_memory = 0
        self.slept = 0.0
        self.wall_minus_clock = time.time() - time.monotonic()
        self.next_minute = start
        self.minutes_file = open(folder / "minutes.csv", "w", newline="")
        self.minutes = csv.writer(self.minutes_file)
        self.minutes.writerow(["seconds", "messages_sent", "messages_lost", "metres_from_home", "mode", "motors",
                               "bench_mb", "simulator_mb"])

    def _new(self, name, stream):
        items, dropped, self.at[name] = stream.since(self.at[name])
        if dropped:
            raise RuntimeError(f"the computer was too slow: {dropped} {name} messages were missed")
        return items

    def update(self):
        """Read everything that arrived since the last call."""
        for e in self._new("link", self.link.events):
            self._link_event(e)
        for t, m in self._new("station", self.station.inbox):
            if m.get_type() == "COMMAND_ACK" and m.result == M.MAV_RESULT_ACCEPTED:
                given = [o for o in self.orders if o.first is not None and ORDER_ACK[o.order.what] == m.command]
                if given and given[-1].confirmed is None:
                    given[-1].confirmed = t
        for t, m in self._new("observer", self.observer.inbox):
            self._drone_message(t, m)
        now = clock.now()
        if self.sticks:
            self._stick_age(now)
        if now - self.last_heard > SILENT_S * max(1, clock.speed / 10):
            raise RuntimeError(f"the observer has not heard the drone for {now - self.last_heard:.0f} s")
        if now >= self.next_minute:
            self.next_minute += 60 * (1 + (now - self.next_minute) // 60)
            self._minute(now)

    def _stick_age(self, now):
        for e in self._new("sticks", self.sticks.events):
            if e["kind"] == "stick":
                self.stick_tally.change(e["t"], e["up"], e["loss"])
        if self.mode == "LOITER" and self.armed:
            age, dt = self.sticks.age(now), now - self.last_update
            self.by_hand_s += dt
            self.old_sticks_s += dt * (age > OLD_STICKS_S)
            self.oldest_sticks = max(self.oldest_sticks, age)
        self.last_update = now

    def _link_event(self, e):
        t = e["t"] - self.start
        if e["kind"] == "link":
            if t >= 0:
                self.tally.change(e["t"], e["up"], e["loss"])
            return
        if e["kind"] == "arrived" and e["dir"] == UP and e["type"] in ("COMMAND_LONG", "COMMAND_INT") and t >= 0:
            self.command_arrived = e["t"]
        beat = e["dir"] == UP and e["type"] == "HEARTBEAT"
        if e["kind"] == "arrived":
            if beat:
                if self.last_beat is not None:
                    self.gap = max(self.gap, e["t"] - self.last_beat)
                self.last_beat = e["t"]
            return
        if t < 0:
            return
        self.count[e["dir"]]["sent"] += 1
        self.count[e["dir"]]["lost"] += e["lost"]
        if beat:
            self.beats.add((t, 1, int(e["lost"])))

    def _drone_message(self, t, m):
        kind, at = m.get_type(), t - self.start
        self.last_heard = t
        if kind == "GLOBAL_POSITION_INT":
            fix = (t, m.time_boot_ms / 1000)
            self.first_fix, self.last_fix = self.first_fix or fix, fix
            self.distance = distance_from_home(m.lat / 1e7, m.lon / 1e7)
            self.max_distance = max(self.max_distance, self.distance)
            self.curve.sample(at, self.distance, m.relative_alt / 1000)
        elif kind == "POSITION_TARGET_GLOBAL_INT":
            self.target = metres(m.lat_int, m.lon_int)
            self._orders_done(t)
        elif kind == "STATUSTEXT":
            self.texts.append((at, m.text))
            if m.text.startswith(("GCS Failsafe", "Link check:", "Radio Failsafe")) and "Cleared" not in m.text:
                self.triggers.append((at, m.text))
        elif kind == "HEARTBEAT":
            mode, armed = mode_of(m)
            if (mode, armed) != (self.mode, self.armed):
                self.modes.append((at, mode if armed else "MOTORS OFF"))
                if armed and mode not in self.modes_seen:
                    self.modes_seen.append(mode)
            if armed and mode == "RTL" and self.mode is not None and self.mode != "RTL":
                ordered = self.command_arrived is not None and t - self.command_arrived < 2 and any(
                    o.order.what == "home" and o.first is not None and o.works is None for o in self.orders)
                if self.gap_before_home is None:
                    self.gap_before_home = self._gap_until(t)
                if not ordered:
                    self.home_alone.append(at)
            if armed:
                self.landed = None
            elif self.armed:
                self.landed = at
            self.mode, self.armed = mode, armed
            self._orders_done(t)

    def _orders_done(self, t):
        for o in self.orders:
            if o.first is not None and o.works is None and self.command_arrived is not None \
                    and t >= self.command_arrived >= o.first and o.done_by(self.mode, self.armed, self.target):
                o.works = t
                if o.up_needed is None:
                    o.up_needed = self.tally.connected(t) - o.up_at_first

    def _gap_until(self, t):
        return max(self.gap, t - (self.last_beat if self.last_beat is not None else self.start))

    def order_sent(self, state, now):
        state.sent += 1
        state.last = now
        if state.first is None:
            state.first = now
            state.up_at_first = self.tally.connected(now)
            for o in self.orders:
                if o is not state and o.first is not None and o.works is None and o.replaced is None:
                    o.replaced, o.up_needed = now, self.tally.connected(now) - o.up_at_first
            if state.done_by(self.mode, self.armed):
                state.already, state.works, state.up_needed = True, now, 0.0

    def _minute(self, now):
        shift = time.time() - time.monotonic()
        if abs(shift - self.wall_minus_clock) > 2:      # this clock stands still while a Mac sleeps
            self.slept += abs(shift - self.wall_minus_clock)
        self.wall_minus_clock = shift
        out = subprocess.run(["ps", "-o", "pid=,rss=", "-p", ",".join(map(str, self.pids))],
                             capture_output=True, text=True).stdout.split()
        rss = dict(zip(map(int, out[::2]), (int(kb) / 1024 for kb in out[1::2])))
        memory = [round(rss.get(pid, 0), 1) for pid in self.pids]
        if len(self.memory) < 2:
            self.memory.append(memory)
        else:
            self.memory[1] = memory
        self.peak_memory = max(self.peak_memory, sum(memory))
        self.minutes.writerow([round(now - self.start), sum(c["sent"] for c in self.count.values()),
                               sum(c["lost"] for c in self.count.values()), round(self.distance),
                               self.mode, "on" if self.armed else "off", *memory])
        self.minutes_file.flush()
        if shutil.disk_usage(self.folder).free < MIN_FREE_BYTES:
            raise RuntimeError("stopped, because the disk is almost full")

    def facts(self, stop):
        if self.first_fix is None or self.last_fix[0] - self.first_fix[0] < 1:
            raise RuntimeError("the observer lost the drone, results would be meaningless")
        self.tally.until(stop)
        if self.sticks:
            self.stick_tally.until(stop)
        alone = next(iter(self.home_alone), None)
        seconds = stop - self.start
        near = [s for t, s in self.triggers if alone is not None and abs(t - alone) < 2]
        return {
            "watched_s": seconds,
            "link": self.tally.facts(seconds),
            "sticks": self.stick_tally.facts(seconds) | {
                "by_hand_s": self.by_hand_s, "old_s": self.old_sticks_s, "oldest_s": self.oldest_sticks} if self.sticks else None,
            "clock_ratio": (self.last_fix[1] - self.first_fix[1]) / (self.last_fix[0] - self.first_fix[0]),
            "slept_s": self.slept,
            "modes": self.modes_seen,
            "home_alone_s": alone,
            "home_alone_count": self.home_alone.total,
            "trigger": near[0] if near else None,
            "orders": [{"what": o.order.what, "at_s": o.first and o.first - self.start, "sent": o.sent,
                        "already": o.already, "works_s": o.works and o.works - o.first,
                        "target": o.order.target, "replaced": o.replaced is not None,
                        "up_s": self.tally.up_s - o.up_at_first if o.up_needed is None and o.first else o.up_needed,
                        "confirm_s": o.confirmed and o.confirmed - o.first} for o in self.orders],
            "landed_s": self.landed,
            "final_distance_m": self.distance,
            "max_distance_m": self.max_distance,
            "longest_heartbeat_gap_s": self._gap_until(stop),
            "gap_before_return_s": self._gap_until(stop) if self.gap_before_home is None else self.gap_before_home,
            "messages": self.count,
            "texts": list(self.texts),
            "memory_mb": {"start": self.memory[0], "end": self.memory[-1], "peak": round(self.peak_memory, 1)},
        }

    def timeline(self):
        return {"positions": self.curve.points(), "modes": list(self.modes), "heartbeats": self.beats.items,
                "link": self.tally.bands.items, "sticks": self.stick_tally.bands.items if self.sticks else None}

    def close(self):
        self.minutes_file.close()
