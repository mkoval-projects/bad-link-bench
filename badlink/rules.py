"""The ready-made tests and how a flight is judged. The limits here were
written before the first run. Change them only because the safety argument
changed, not to make a test pass."""
from dataclasses import dataclass

from . import plan
from .plan import length

LOSS_REACTION_S = 7      # 5 s timeout + 2 s margin
LANDING_ERROR_M = 5
COMMAND_LOSSY_S = 10     # order repeated every second until confirmed
COMMAND_DELAYED_S = 5    # 3 s delay + 2 s margin
CONFIRM_DELAYED_S = 8    # 3 s there + 3 s back + 2 s margin
FLAPPING_REACTION_S = 30
STICKS_REACTION_S = 3    # 1 s of silence + 2 s margin
OLD_STICKS_S = 1         # the drone may not follow older stick positions than this
ORDER_CONNECTED_S = 5    # seconds of working link: the order is repeated every second, plus margin

READY = {
    "full_loss": {"title": "Full link loss", "steps": [{"seconds": 180, "to_drone": {"cut": True}}],
                  "stop_when_landed": True,
                  "rule": {"home": "within", "home_s": LOSS_REACTION_S, "land_m": LANDING_ERROR_M}},
    "loss_50": {"title": "50% of messages lost", "steps": [{"seconds": 60, "to_drone": {"loss": 0.5}}],
                "orders": [{"at": 20, "what": "home", "repeat": True}], "rule": {"order_s": COMMAND_LOSSY_S}},
    "delay_3s": {"title": "3-second delay", "steps": [{"seconds": 60, "to_drone": {"delay": 3}}],
                 "orders": [{"at": 20, "what": "home"}],
                 "rule": {"home": "never", "order_s": COMMAND_DELAYED_S, "confirm_s": CONFIRM_DELAYED_S}},
    "flapping": {"title": "Flapping link: 3 s down, 1 s up", "steps": [{"seconds": 60, "to_drone": {"down": 3, "up": 1}}],
                 "rule": {"home": "within", "home_s": FLAPPING_REACTION_S}},
    # In the next two the drone is meant to work alone: it does not go home when the link is gone.
    "new_route": {"title": "Silence, then a new target",
                  "steps": [{"seconds": 45, "to_drone": {"cut": True}}, {"seconds": 45}],
                  "orders": [{"at": 10, "what": "goto", "repeat": True, "north": 300, "east": -200}],
                  "drone": {"timer": False, "link_check": False},
                  "rule": {"home": "never", "order_up_s": ORDER_CONNECTED_S}},
    "random_bad": {"title": "Random link, Bad: connected 30% of the time",
                   "steps": [{"seconds": 180, "to_drone": {"quality": 0.3, "swing": 60}}],
                   "orders": [{"at": 10, "what": "goto", "repeat": True, "every": 40}],
                   "drone": {"timer": False, "link_check": False},
                   "rule": {"home": "never", "order_up_s": ORDER_CONNECTED_S}},
    # In the next two the pilot flies by hand and only the sticks are spoiled.
    "sticks_lost": {"title": "Pilot's sticks lost", "pilot": {}, "steps": [{"seconds": 120, "sticks": {"cut": True}}],
                    "stop_when_landed": True,
                    "rule": {"home": "within", "home_s": STICKS_REACTION_S, "old_sticks_s": STICKS_REACTION_S,
                             "land_m": LANDING_ERROR_M}},
    "sticks_drops": {"title": "Pilot's sticks: short drops, 0.5 s in every 2 s", "pilot": {},
                     "steps": [{"seconds": 60, "sticks": {"down": 0.5, "up": 1.5}}],
                     "rule": {"home": "never", "old_sticks_s": OLD_STICKS_S}},
}
TESTS = [plan.read(data, key) for key, data in READY.items()]


@dataclass
class Check:
    name: str
    limit: str
    measured: str
    ok: bool


def within(value, limit):
    return value is not None and value <= limit


def judge(test, f):
    """Turn measured facts into checks. Times are seconds after the test began,
    except works_s and confirm_s, which count from the moment the order was sent."""
    r = test.rule
    checks = [Check("Simulator ran in step with the clock", "95-105%", f"{f['clock_ratio']:.1%}",
                    0.95 <= f["clock_ratio"] <= 1.05)]
    if f["slept_s"]:
        checks.append(Check("Computer stayed awake", "yes", f"asleep for {length(f['slept_s'])}", False))
    if test.observed:
        return checks
    if test.start == "air":
        ordered = {o["what"] for o in f["orders"]}
        allowed = ["LOITER"] * test.by_hand + ["AUTO"] * (not test.by_hand or "start" in ordered) + ["RTL"] + ["GUIDED"] * ("goto" in ordered)
        checks.append(Check("Only did what the pilot or the operator asked, or went home" if test.by_hand else
                            "Only flew the route, a new target or home" if len(allowed) > 2 else
                            "Only flew the route or went home", ", ".join(allowed), ", ".join(f["modes"]),
                            set(f["modes"]) <= set(allowed)))
    alone = f["home_alone_s"]
    if r["home"] == "within":
        begins = test.timeline.starts[r["from_step"] - 1]
        took = None if alone is None else alone - begins
        early = took is not None and took < 0
        checks.append(Check("Went home by itself", f"within {length(r['home_s'])}",
                            f"too early, {length(-took)} before" if early else length(took),
                            not early and within(took, r["home_s"])))
    if r["home"] == "never":
        checks.append(Check("Did not go home by itself", "never", "never" if alone is None else f"after {length(alone)}",
                            alone is None))
    given = [o for o in f["orders"] if o["at_s"] is not None]
    if r["order_up_s"]:
        # An order that a newer one replaced only counts if it had enough working link before that.
        bad = [o for o in given if o["up_s"] > r["order_up_s"]]
        worked = [o["up_s"] for o in given if o["works_s"] is not None]
        waiting = len(given) - len(worked) - sum(o["works_s"] is None for o in bad)
        checks.append(Check("Orders worked once there was a connection", f"within {length(r['order_up_s'])} of working link",
                            f"{len(worked)} of {len(given)} worked" + (f", slowest {length(max(worked))}" if worked else "")
                            + (f", {waiting} never had enough link" if waiting else ""), bool(worked) and not bad))
    many = len(f["orders"]) > 6
    for key, limit, what in (("works_s", r["order_s"], "worked"), ("confirm_s", r["confirm_s"], "were confirmed")):
        if limit and many:
            late = sum(not within(o[key], limit) and not (key == "works_s" and o["already"]) for o in f["orders"])
            checks.append(Check(f"All {len(f['orders'])} orders {what}", f"within {length(limit)}",
                                f"{late} late or never" if late else "yes", not late))
    for i, o in enumerate(f["orders"] if not many else [], 1):
        name = {"home": "return home", "start": "start", "goto": "new target"}[o["what"]]
        name = f'Order "{name}"' + (f" (no. {i})" if len(f["orders"]) > 1 else "")
        if r["order_s"]:
            checks.append(Check(f"{name} worked", f"within {length(r['order_s'])}",
                                "the drone was already doing it" if o["already"] else length(o["works_s"]),
                                o["already"] or within(o["works_s"], r["order_s"])))
        if r["confirm_s"]:
            checks.append(Check(f"{name} confirmed to the operator", f"within {length(r['confirm_s'])}",
                                length(o["confirm_s"]), within(o["confirm_s"], r["confirm_s"])))
    if r["old_sticks_s"]:
        old = f["sticks"]["oldest_s"]
        checks.append(Check("Oldest stick positions the drone followed", f"at most {length(r['old_sticks_s'])}",
                            length(old), old <= r["old_sticks_s"]))
    if r["land_m"]:
        down = f["landed_s"] is not None
        checks.append(Check("Landed near home", f"within {r['land_m']:g} m",
                            f"{f['final_distance_m']:.1f} m" if down else "did not land",
                            down and f["final_distance_m"] <= r["land_m"]))
    return checks
