"""A test: how the link behaves over time, what the operator orders, how the
drone is set up and what counts as safe. Tests are plain JSON; see my_tests/."""
import json
import math
import random
import re
from dataclasses import dataclass
from pathlib import Path

from .link import DOWN, STICKS, UP, Step, Timeline, Way

ROOT = Path(__file__).resolve().parent.parent
MY_TESTS = ROOT / "my_tests"
LONGEST = 7 * 86400         # seconds
MOST_ORDERS = 2000
FAR_M = 2000                # a new target may be this far from home, north or east
QUALITIES = {"Very bad": 0.05, "Bad": 0.30, "Good": 0.60, "Very good": 0.90, "Ideal": 1.0}   # share of time connected
LONG = 1800                 # from here on the drone writes no flight log of its own


@dataclass
class Order:
    at: float
    what: str               # "home" (return home), "start" (start or go on with the route) or "goto" (fly to a new target)
    repeat: bool            # every second until the drone confirms it
    target: tuple | None = None     # for "goto": metres north and east of home


@dataclass
class Test:
    __test__ = False        # this is not a pytest class
    key: str
    data: dict              # the checked JSON
    timeline: Timeline
    orders: list

    def __getattr__(self, name):        # title, start, total, drone, rule, stop_when_landed, seed
        try:
            return self.__dict__["data"][name]
        except KeyError:
            raise AttributeError(name) from None

    @property
    def by_hand(self):
        """The pilot flies with the sticks, not the autopilot along its route."""
        return bool(self.pilot) and self.pilot["flies"] == "sticks"

    @property
    def observed(self):
        """No pass rule: the run only shows what happens."""
        return not any(self.rule[k] for k in ("home", "order_s", "order_up_s", "confirm_s", "land_m", "old_sticks_s"))

    @property
    def params(self):
        """ArduPilot settings. It ships with FS_GCS_ENABLE = 0: no reaction at all."""
        d = self.drone
        params = {"FS_GCS_ENABLE": int(d["timer"]), "FS_GCS_TIMEOUT": d["timeout"], "AUTO_OPTIONS": 3,
                  "SCR_ENABLE": int(d["link_check"])}
        if self.pilot:
            p = self.pilot
            params |= {"FS_THR_ENABLE": int(p["reaction"] == "home"), "RC_FS_TIMEOUT": p["timeout"],
                       "FS_OPTIONS": 16 + int(p["route_goes_on"]), "FLTMODE4": 5}      # 16 is the default, 5 is Loiter
        if self.total > LONG:
            params["LOG_BACKEND_TYPE"] = 0      # that log would reach tens of GB in 7 days
        return params

    @property
    def rule_text(self):
        r, out = self.rule, []
        if r["home"] == "within":
            step = f" after step {r['from_step']} begins" if len(self.timeline.steps) > 1 else ""
            out.append(f"goes home by itself within {length(r['home_s'])}{step}")
        if r["home"] == "never":
            out.append("never goes home by itself")
        if r["order_s"]:
            out.append(f"obeys every order within {length(r['order_s'])}")
        if r["order_up_s"]:
            out.append(f"obeys every order within {length(r['order_up_s'])} of working connection")
        if r["confirm_s"]:
            out.append(f"confirms every order within {length(r['confirm_s'])}")
        if r["old_sticks_s"]:
            out.append(f"never flies on stick positions older than {length(r['old_sticks_s'])}")
        if r["land_m"]:
            out.append(f"lands within {r['land_m']:g} m of home")
        return f"The drone {', '.join(out)}." if out else "No rule: this test only shows what happens."


def quality_name(share):
    """The level whose usual share of connected time is nearest."""
    if share >= 0.995:
        return "Ideal"
    return min(list(QUALITIES)[:-1], key=lambda name: abs(QUALITIES[name] - share))


def length(s):
    """Seconds in words that stay readable for a week."""
    if s is None:
        return "never"
    if s < 120:
        return f"{s:.1f}".removesuffix(".0") + " s"
    s = round(s)
    days, clock = s // 86400, f"{s % 86400 // 3600}:{s % 3600 // 60:02}:{s % 60:02}"
    return f"{days} d {clock}" if days else clock


class Reader:
    """Reads one JSON object and explains mistakes in plain words."""

    def __init__(self, data, where):
        if not isinstance(data, dict):
            raise ValueError(f"{where} must be an object")
        self.data, self.where, self.known = data, where, set()

    def get(self, key, default):
        self.known.add(key)
        value = self.data.get(key)
        return default if value is None else value

    def number(self, key, low, high, default=None):
        value = self.get(key, default)
        if value is None:
            return None
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) \
                or not low <= value <= high:
            raise ValueError(f"{self.where}: {key} must be a number from {low:g} to {high:g}")
        return value

    def flag(self, key, default):
        value = self.get(key, default)
        if not isinstance(value, bool):
            raise ValueError(f"{self.where}: {key} must be true or false")
        return value

    def choice(self, key, options, default):
        value = self.get(key, default)
        if value not in options:
            raise ValueError(f"{self.where}: {key} must be one of {', '.join(str(o) for o in options)}")
        return value

    def items(self, key, most):
        value = self.get(key, [])
        if not isinstance(value, list) or len(value) > most:
            raise ValueError(f"{self.where}: {key} must be a list of at most {most}")
        return value

    def done(self, out):
        extra = set(self.data) - self.known
        if extra:
            raise ValueError(f"{self.where}: unknown setting {', '.join(sorted(extra))}")
        return out


def read_way(data, where):
    r = Reader(data, where)
    out = r.done({"cut": r.flag("cut", False), "loss": r.number("loss", 0, 1, 0), "delay": r.number("delay", 0, 3600, 0),
                  "down": r.number("down", 0, LONGEST, 0), "up": r.number("up", 0, LONGEST, 0),
                  "quality": r.number("quality", 0, 1), "swing": r.number("swing", 10, 86400, 300)})
    if out["quality"] is not None and (out["down"] or out["cut"]):
        raise ValueError(f"{where}: choose either a random link, a flapping link or a cut link")
    if out["down"] and not out["up"]:
        raise ValueError(f"{where}: a flapping link needs both seconds down and seconds up")
    return out


def read_step(data, where, seconds=None):
    r = Reader(data, where)
    out = {"seconds": r.number("seconds", 1, LONGEST, seconds)}
    if out["seconds"] is None:
        raise ValueError(f"{where}: seconds is missing")
    out[UP] = read_way(r.get(UP, {}), f"{where}, operator to drone")
    out[DOWN] = read_way(r.get(DOWN, out[UP]), f"{where}, drone to operator")
    out[STICKS] = read_way(r.get(STICKS, {}), f"{where}, pilot's sticks")
    return r.done(out)


def read_pilot(data, test):
    """The remote control. None: always connected and not part of the test."""
    if data is None:
        if any(s[STICKS] != read_way({}, "") for s in test["steps"]):
            raise ValueError("Test: the stick link is spoiled, but the pilot's sticks are not part of the test")
        return None
    r = Reader(data, "Pilot")
    out = r.done({"flies": r.choice("flies", ("route", "sticks"), "sticks"),
                  "receiver": r.choice("receiver", ("silent", "holds"), "silent"),
                  "reaction": r.choice("reaction", ("home", "none"), "home"),
                  "timeout": r.number("timeout", 0.5, 10, 1), "route_goes_on": r.flag("route_goes_on", False)})
    if out["flies"] == "sticks" and (test["start"] == "ground" or test["operator"] == "mini_gcs"):
        raise ValueError("Pilot: flying by hand only works when this program is the operator and the drone begins in the air")
    return out


def make_step(data):
    return Step(data["seconds"], Way(**data[UP]), Way(**data[DOWN]), Way(**data[STICKS]))


def read(data, key="custom"):
    """Check a test and fill in what it leaves out. Raises ValueError."""
    r = Reader(data, "Test")
    title = r.get("title", "Custom test")
    if not isinstance(title, str) or not 1 <= len(title.strip()) <= 80:
        raise ValueError("Test: the name must have 1 to 80 characters")
    out = {"title": title.strip(), "start": r.choice("start", ("air", "ground"), "air"),
           "operator": r.choice("operator", ("bench", "mini_gcs"), "bench"),
           "steps": [read_step(s, f"Step {i}") for i, s in enumerate(r.items("steps", 200), 1)]}
    if not out["steps"]:
        raise ValueError("Test: add at least one link step")
    once = sum(s["seconds"] for s in out["steps"])
    out["pilot"] = read_pilot(r.get("pilot", None), out)
    out["total"] = r.number("total", 1, LONGEST, once)
    if once > LONGEST:
        raise ValueError("Test: the steps add up to more than 7 days")
    if out["total"] < once:
        raise ValueError("Test: the total time is shorter than its steps")

    out["orders"] = []
    for i, item in enumerate(r.items("orders", 50), 1):
        o = Reader(item, f"Order {i}")
        order = o.done({"at": o.number("at", 0, LONGEST, 0), "what": o.choice("what", ("home", "start", "goto"), "home"),
                        "repeat": o.flag("repeat", False), "every": o.number("every", 5, LONGEST),
                        "north": o.number("north", -FAR_M, FAR_M), "east": o.number("east", -FAR_M, FAR_M)})
        if (order["north"] is None) != (order["east"] is None):
            raise ValueError(f"Order {i}: a new target needs both north and east, or neither for a random one")
        if order["at"] >= out["total"]:
            raise ValueError(f"Order {i}: its time is after the end of the test")
        out["orders"].append(order)
    if out["orders"] and out["operator"] == "mini_gcs":
        raise ValueError("Test: with Mini GCS you give the orders yourself, so remove the ones in the test")
    out["orders"].sort(key=lambda o: o["at"])

    d = Reader(r.get("drone", {}), "Drone")
    out["drone"] = d.done({"timer": d.flag("timer", True), "timeout": d.number("timeout", 2, LONGEST, 5),
                           "link_check": d.flag("link_check", True), "window": d.number("window", 5, 300, 20),
                           "min_heard": d.number("min_heard", 1, 300, 7)})
    if out["drone"]["min_heard"] > out["drone"]["window"]:
        raise ValueError("Drone: the smarter check cannot expect more than one heartbeat a second")
    for name in ("window", "min_heard"):
        out["drone"][name] = round(out["drone"][name])

    u = Reader(r.get("rule", {}), "Pass rule")
    rule = out["rule"] = u.done({
        "home": u.choice("home", (None, "within", "never"), None), "home_s": u.number("home_s", 0.1, LONGEST),
        "from_step": int(u.number("from_step", 1, len(out["steps"]), 1)), "order_s": u.number("order_s", 0.1, LONGEST),
        "order_up_s": u.number("order_up_s", 0.1, LONGEST),
        "confirm_s": u.number("confirm_s", 0.1, LONGEST), "land_m": u.number("land_m", 0.1, 100_000),
        "old_sticks_s": u.number("old_sticks_s", 0.1, LONGEST)})
    if rule["old_sticks_s"] and not (out["pilot"] and out["pilot"]["flies"] == "sticks"):
        raise ValueError("Pass rule: it checks the sticks, but the pilot does not fly by hand")
    if rule["home"] == "within" and rule["home_s"] is None:
        raise ValueError("Pass rule: within how many seconds must the drone go home?")
    if (rule["order_s"] or rule["order_up_s"] or rule["confirm_s"]) and not out["orders"]:
        raise ValueError("Pass rule: it checks orders, but the operator gives none")
    out["stop_when_landed"] = r.flag("stop_when_landed", False)
    out["seed"] = r.get("seed", 1)
    if out["seed"] != "new":        # "new": a different random link every time
        out["seed"] = int(r.number("seed", 0, 2**31 - 1, 1))
    r.done(out)
    given = give_orders(out)
    return Test(key, out, Timeline([make_step(s) for s in out["steps"]], out["total"]),
                given)


def give_orders(data):
    """The orders one by one: "every" repeats an order, and a missing target is a random one."""
    rnd, out = random.Random(f"targets {data['seed']}"), []
    for o in data["orders"]:
        times = [o["at"]]
        if o["every"]:
            if (data["total"] - o["at"]) / o["every"] > MOST_ORDERS:
                raise ValueError(f"Test: more than {MOST_ORDERS} orders, give them less often")
            n = math.ceil((data["total"] - o["at"]) / o["every"])
            times = [o["at"] + i * o["every"] for i in range(n)]
        for t in times:
            target = None
            if o["what"] == "goto":
                target = (rnd.randint(-500, 500), rnd.randint(-500, 500)) if o["north"] is None else (o["north"], o["east"])
            out.append(Order(t, o["what"], o["repeat"], target))
    return sorted(out, key=lambda o: o.at)


def settle(test):
    """The test as it will fly: a "new" seed becomes a number, so that the flight can be repeated."""
    return test if test.seed != "new" else read(test.data | {"seed": random.randrange(1, 1_000_000)}, test.key)


def slug(title):
    return re.sub(r"[^a-z0-9]+", "_", title.lower()).strip("_")[:60] or "test"


def save(data, folder=None):
    """Check the test and write it to my_tests/. Returns its key."""
    test = read(data)
    folder = Path(folder or MY_TESTS)
    folder.mkdir(exist_ok=True)
    key = slug(test.title)
    (folder / f"{key}.json").write_text(json.dumps(test.data, indent=1) + "\n", encoding="utf-8")
    return key


def load(path):
    path = Path(path)
    try:
        return read(json.loads(path.read_text(encoding="utf-8")), path.stem)
    except ValueError as e:
        raise ValueError(f"{path.name}: {e}") from None


def saved(folder=None):
    """(tests in my_tests/, what is wrong with the files that cannot be used)"""
    good, bad = [], []
    for path in sorted(Path(folder or MY_TESTS).glob("*.json")):
        try:
            good.append(load(path))
        except (ValueError, OSError) as e:
            bad.append(str(e))
    return good, bad
