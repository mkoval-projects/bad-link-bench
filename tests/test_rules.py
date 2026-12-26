"""Checks that the safety rules can fail as well as pass."""
import pytest

from badlink.rules import TESTS, judge

BY_KEY = {t.key: t for t in TESTS}


def order(what, **changes):
    return {"what": what, "at_s": 10, "already": False, "works_s": 3.1, "confirm_s": 6.2, "up_s": 1.0} | changes


def facts(key, **changes):
    f = {"clock_ratio": 1.0, "slept_s": 0, "modes": ["AUTO", "RTL"], "home_alone_s": None,
         "landed_s": 60.0, "final_distance_m": 0.3, "orders": []}
    f |= {"full_loss": {"home_alone_s": 5.5}, "flapping": {"home_alone_s": 17.6},
          "loss_50": {"orders": [order("home")]}, "delay_3s": {"orders": [order("home")]},
          "new_route": {"modes": ["AUTO", "GUIDED"], "orders": [order("goto")]},
          "random_bad": {"modes": ["AUTO", "GUIDED"], "orders": [order("goto"), order("goto")]},
          "sticks_lost": {"modes": ["LOITER", "RTL"], "home_alone_s": 1.1, "sticks": {"oldest_s": 1.1}},
          "sticks_drops": {"modes": ["LOITER"], "sticks": {"oldest_s": 0.5}}}[key]
    return f | changes


def ok(key, **changes):
    return all(c.ok for c in judge(BY_KEY[key], facts(key, **changes)))


@pytest.mark.parametrize("key", BY_KEY)
def test_safe_behaviour_passes(key):
    assert ok(key)


@pytest.mark.parametrize("key, changes", [
    ("full_loss", {"home_alone_s": None}),
    ("full_loss", {"home_alone_s": 7.1}),
    ("full_loss", {"landed_s": None}),
    ("full_loss", {"final_distance_m": 5.1}),
    ("full_loss", {"clock_ratio": 0.8}),
    ("full_loss", {"slept_s": 30}),
    ("loss_50", {"modes": ["AUTO", "LAND"]}),
    ("loss_50", {"modes": ["AUTO", "GUIDED"]}),
    ("loss_50", {"orders": [order("home", works_s=None)]}),
    ("loss_50", {"orders": [order("home", works_s=10.1)]}),
    ("delay_3s", {"home_alone_s": 4.0}),
    ("delay_3s", {"orders": [order("home", works_s=5.1)]}),
    ("delay_3s", {"orders": [order("home", confirm_s=None)]}),
    ("flapping", {"home_alone_s": None}),
    ("flapping", {"home_alone_s": 30.1}),
    ("new_route", {"home_alone_s": 20}),
    ("new_route", {"orders": [order("goto", up_s=5.1)]}),
    ("new_route", {"orders": [order("goto", works_s=None, up_s=5.1)]}),
    ("sticks_lost", {"home_alone_s": None}),
    ("sticks_lost", {"home_alone_s": 3.1}),
    ("sticks_lost", {"modes": ["LOITER", "AUTO", "RTL"]}),
    ("sticks_drops", {"home_alone_s": 5.0}),
    ("sticks_drops", {"sticks": {"oldest_s": 1.1}}),
    ("random_bad", {"orders": [order("goto", works_s=None, up_s=2)]}),      # nothing worked at all
])
def test_unsafe_behaviour_fails(key, changes):
    assert not ok(key, **changes)


def test_an_order_without_enough_connection_is_not_blamed_on_the_drone():
    assert ok("random_bad", orders=[order("goto"), order("goto", works_s=None, up_s=2)])
