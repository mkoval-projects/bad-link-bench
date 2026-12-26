"""The pilot's sticks: a second radio link, separate from the operator's data.

A real remote control sends stick positions about 50 times a second to a
receiver on the drone. Here they go straight to the simulator, through the same
kind of timeline as the data link. The simulator alone would repeat the last
sticks forever, so when the receiver goes silent we tell it so (SIM_RC_FAIL)."""
import heapq
import socket
import struct
import threading

from . import clock
from .drone import M
from .link import CLEAN, STICKS, Decider
from .stream import Stream

EVERY_S = 0.02
LOST_S = 0.1            # five positions in a row are missing: there is no signal now
LEG_S = 10              # the pilot flies a square: this long in each direction
PUSH = 200              # how far the pilot pushes a stick, of 500
MIDDLE = 1500
LEGS = ((MIDDLE, MIDDLE - PUSH), (MIDDLE + PUSH, MIDDLE), (MIDDLE, MIDDLE + PUSH), (MIDDLE - PUSH, MIDDLE))
SWITCH_START, SWITCH_LOITER = 1800, 1500    # the mode switch; FLTMODE4 is Loiter in these tests


class StickLink:
    """`events` is a Stream: "stick" says how the link is from now on, "signal"
    whether the receiver on the drone gets anything."""

    def __init__(self, instance, observer, seed, receiver):
        self.address = ("127.0.0.1", 5501 + 10 * instance)
        self.observer, self.seed, self.receiver = observer, seed, receiver
        self.events, self.error = Stream(), None
        self.lock = threading.Lock()
        self.held, self.number = [], 0          # heap: (when to deliver, number, sent at, packet)
        self.newest = self.last = clock.now()   # when the newest sticks on the drone were sent, and when they arrived
        self.signal = True
        self.taken_over = None
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.set_timeline(CLEAN)
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def set_timeline(self, timeline, start=None):
        decider = Decider(timeline, STICKS, self.seed)
        decider.state(0)
        with self.lock:
            self.start, self.decider, self.state = clock.now() if start is None else start, decider, None
            self._watch_state(clock.now())
            return self.start

    def take_over(self):
        """The pilot switches to Loiter and flies by hand from now on."""
        self.taken_over = clock.now()

    def age(self, now):
        """How old the stick positions are that the drone follows now."""
        return max(0.0, now - self.newest)

    def _watch_state(self, now):
        state = self.decider.state(now - self.start)
        if state != self.state:
            self.state = state
            self.events.append({"kind": "stick", "t": now, "up": state[0], "loss": state[1], "delay": state[2]})

    def _positions(self, now):
        roll, pitch, throttle, switch = MIDDLE, MIDDLE, 1000, SWITCH_START
        if self.taken_over is not None:
            throttle, switch = MIDDLE, SWITCH_LOITER
            if self.observer.mode()[0] == "LOITER":     # otherwise the pilot lets go of the sticks
                roll, pitch = LEGS[int((now - self.taken_over) // LEG_S) % len(LEGS)]
        return struct.pack("<8H", roll, pitch, throttle, MIDDLE, switch, 1000, 1000, 1800)

    def _set_signal(self, ok, t):
        self.signal = ok
        self.events.append({"kind": "signal", "t": t, "ok": ok})
        if self.receiver == "silent":
            self.observer.send("param_set", 1, 1, b"SIM_RC_FAIL", 0 if ok else 1, M.MAV_PARAM_TYPE_INT8)

    def _tick(self, now):
        self._watch_state(now)
        hold = self.decider.deliver_after(now - self.start)
        if hold is not None:
            self.number += 1
            heapq.heappush(self.held, (now + hold, self.number, now, self._positions(now)))
        while self.held and self.held[0][0] <= now:
            _, _, sent_at, packet = heapq.heappop(self.held)
            self.last = now
            if sent_at >= self.newest:
                self.newest = sent_at
                self.socket.sendto(packet, self.address)
        ok = now - self.last <= LOST_S
        if ok != self.signal:
            self._set_signal(ok, now if ok else self.last)

    def _run(self):
        due = clock.now()
        try:
            while self.running:
                with self.lock:
                    self._tick(clock.now())
                due = max(due + EVERY_S, clock.now() - EVERY_S)     # after a stall, do not send a burst
                clock.sleep(due - clock.now())
        except Exception as e:      # reported by the scenario, never swallowed
            if self.running:
                self.error = e

    def close(self):
        self.running = False
        self.thread.join(timeout=2)
        self.socket.close()
