"""Checks that the safety rules can fail as well as pass."""
import pytest

from badlink.rules import SCENARIOS, judge

GOOD = {"clock_ratio": 1.0, "modes": ["AUTO", "RTL"], "rtl_s": 5.5, "rtl_before_command": False,
        "command_s": 3.1, "confirm_s": 6.2, "disarmed_s": 60.0, "final_distance_m": 0.3}


def ok(key, **changes):
    return all(c.ok for c in judge(key, GOOD | changes))


@pytest.mark.parametrize("key", [s.key for s in SCENARIOS])
def test_safe_behaviour_passes(key):
    assert ok(key)


@pytest.mark.parametrize("key, changes", [
    ("full_loss", {"rtl_s": None}),
    ("full_loss", {"rtl_s": 7.1}),
    ("full_loss", {"disarmed_s": None}),
    ("full_loss", {"final_distance_m": 5.1}),
    ("full_loss", {"clock_ratio": 0.8}),
    ("loss_50", {"modes": ["AUTO", "LAND"]}),
    ("loss_50", {"command_s": None}),
    ("loss_50", {"command_s": 10.1}),
    ("delay_3s", {"rtl_before_command": True}),
    ("delay_3s", {"command_s": 5.1}),
    ("delay_3s", {"confirm_s": None}),
    ("flapping", {"rtl_s": None}),
    ("flapping", {"rtl_s": 30.1}),
])
def test_unsafe_behaviour_fails(key, changes):
    assert not ok(key, **changes)
