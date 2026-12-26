"""Checks that a test's settings are read correctly and mistakes are explained."""
import pytest

from badlink import plan

STEP = {"seconds": 60}
WEEK = 7 * 86400


def test_a_short_file_is_enough():
    t = plan.read({"steps": [STEP]})
    assert t.total == 60 and t.observed and t.params["FS_GCS_TIMEOUT"] == 5


def test_a_week_is_allowed_but_not_more():
    t = plan.read({"steps": [STEP], "total": WEEK})
    assert t.total == WEEK and t.params["LOG_BACKEND_TYPE"] == 0
    with pytest.raises(ValueError):
        plan.read({"steps": [STEP], "total": WEEK + 1})


@pytest.mark.parametrize("data, words", [
    ({"steps": []}, "at least one"),
    ({"steps": [{}]}, "seconds is missing"),
    ({"steps": [{"seconds": True}]}, "must be a number"),
    ({"steps": [{"seconds": float("nan")}]}, "must be a number"),
    ({"steps": [STEP | {"to_drone": {"loss": 50}}]}, "from 0 to 1"),
    ({"steps": [STEP | {"to_drone": {"down": 3}}]}, "both seconds"),
    ({"steps": [STEP | {"to_drone": {"quality": 0.3, "cut": True}}]}, "choose either"),
    ({"steps": [STEP], "total": 30}, "shorter"),
    ({"steps": [STEP], "typo": 1}, "unknown setting typo"),
    ({"steps": [STEP], "orders": [{"at": 60}]}, "after the end"),
    ({"steps": [STEP], "orders": [{"what": "goto", "north": 5}]}, "both north and east"),
    ({"steps": [STEP], "total": WEEK, "orders": [{"every": 5}]}, "more than 2000"),
    ({"steps": [STEP], "rule": {"home": "within"}}, "how many seconds"),
    ({"steps": [STEP], "rule": {"order_s": 5}}, "gives none"),
    ({"steps": [STEP | {"sticks": {"cut": True}}]}, "not part of the test"),
    ({"steps": [STEP], "pilot": {}, "start": "ground"}, "flying by hand"),
    ({"steps": [STEP], "pilot": {"flies": "route"}, "rule": {"old_sticks_s": 1}}, "does not fly by hand"),
    ({"steps": [STEP], "drone": {"min_heard": 30}}, "more than one heartbeat"),
])
def test_mistakes_are_explained(data, words):
    with pytest.raises(ValueError, match=words):
        plan.read(data)


def test_repeated_orders_and_random_targets():
    data = {"steps": [STEP], "orders": [{"what": "goto", "at": 10, "every": 20}]}
    orders = plan.read(data).orders
    assert [o.at for o in orders] == [10, 30, 50] and len({o.target for o in orders}) == 3
    assert orders == plan.read(data).orders


def test_different_every_time_is_fixed_at_the_start():
    t = plan.settle(plan.read({"steps": [STEP], "seed": "new"}))
    assert isinstance(t.seed, int) and plan.settle(t) is t


@pytest.mark.parametrize("share, name", [(0.0, "Very bad"), (0.05, "Very bad"), (0.28, "Bad"), (0.6, "Good"),
                                         (0.92, "Very good"), (0.98, "Very good"), (1.0, "Ideal")])
def test_quality_names(share, name):
    assert plan.quality_name(share) == name


def test_the_default_settings_are_those_of_the_onboard_check():
    lua = (plan.ROOT / "onboard/link_check.lua").read_text()
    d = plan.read({"steps": [STEP]}).drone
    assert f"WINDOW_MS = {d['window']}000" in lua and f"MIN_HEARD = {d['min_heard']} " in lua


@pytest.mark.parametrize("s, text", [(None, "never"), (5, "5 s"), (17.62, "17.6 s"), (3600, "1:00:00"), (WEEK, "7 d 0:00:00")])
def test_length_is_readable(s, text):
    assert plan.length(s) == text


def test_drone_settings_for_the_sticks():
    assert "FS_THR_ENABLE" not in plan.read({"steps": [STEP]}).params       # not part of the test: nothing changes
    p = plan.read({"steps": [STEP], "pilot": {"flies": "route", "reaction": "none", "route_goes_on": True}}).params
    assert (p["FS_THR_ENABLE"], p["RC_FS_TIMEOUT"], p["FS_OPTIONS"]) == (0, 1, 17)
