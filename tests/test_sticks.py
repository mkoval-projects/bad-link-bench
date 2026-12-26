"""The pilot's stick link, with a fake clock and no simulator."""
import struct
from types import SimpleNamespace

import pytest

from badlink import clock
from badlink.link import DOWN, STICKS, UP, Decider, Step, Timeline, Way
from badlink.sticks import StickLink


class Bench:
    """Ticks the link 50 times a second and keeps what reaches the drone."""

    def __init__(self, monkeypatch, way, receiver="silent"):
        self.now = 100.0
        monkeypatch.setattr(clock, "now", lambda: self.now)
        monkeypatch.setattr(StickLink, "_run", lambda link: None)
        self.failures, self.packets = [], []
        observer = SimpleNamespace(mode=lambda: ("LOITER", True),
                                   send=lambda *a: self.failures.append((round(self.now - 100, 2), a[3], a[4])))
        self.link = StickLink(0, observer, 1, receiver)
        self.link.socket.close()
        self.link.socket = SimpleNamespace(close=lambda: None, sendto=lambda data, _: self.packets.append(
            (round(self.now - 100, 2), struct.unpack("<8H", data))))
        self.link.take_over()
        self.link.set_timeline(Timeline([Step(60, sticks=way)]))

    def run(self, seconds):
        for _ in range(round(seconds / 0.02)):
            self.link._tick(self.now)
            self.now += 0.02


def test_good_sticks_arrive_and_the_pilot_moves_them(monkeypatch):
    b = Bench(monkeypatch, Way())
    b.run(40)
    assert len(b.packets) == 2000 and not b.failures
    assert len({p[:2] for _, p in b.packets}) == 4 and b.link.age(b.now) < 0.05


def test_a_silent_receiver_is_reported_once_and_recovers(monkeypatch):
    b = Bench(monkeypatch, Way(down=3, up=1))
    b.run(3.5)
    assert [(name, value) for _, name, value in b.failures] == [(b"SIM_RC_FAIL", 1), (b"SIM_RC_FAIL", 0)]
    assert b.failures[0][0] < 0.2 and abs(b.failures[1][0] - 3) < 0.05


def test_a_receiver_that_repeats_the_last_sticks_hides_the_loss(monkeypatch):
    b = Bench(monkeypatch, Way(cut=True), "holds")
    b.run(5)
    assert not b.failures and not b.packets and b.link.age(b.now) == pytest.approx(5, abs=0.1)


def test_late_sticks_are_old_but_not_lost(monkeypatch):
    b = Bench(monkeypatch, Way(delay=0.08))
    b.run(2)
    assert not b.failures and b.link.age(b.now) == pytest.approx(0.1, abs=0.03)


def test_the_two_radios_come_and_go_independently():
    way = Way(quality=0.5, swing=10)
    t = Timeline([Step(600, way, way, way)])
    up, down, sticks = ([Decider(t, d, 1).state(s)[0] for s in range(600)] for d in (UP, DOWN, STICKS))
    assert up == down and up != sticks
