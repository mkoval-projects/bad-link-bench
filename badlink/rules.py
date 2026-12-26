"""What counts as SAFE. These limits were written before the first run.
Change them only because the safety argument changed, not to make a test pass."""
from dataclasses import dataclass

from .link import Profile

# The drone's own setting: return home after 5 s without an operator heartbeat.
# ArduPilot ships with this reaction switched OFF (FS_GCS_ENABLE = 0).
DRONE_PARAMS = {"FS_GCS_ENABLE": 1, "FS_GCS_TIMEOUT": 5, "AUTO_OPTIONS": 3}

LOSS_REACTION_S = 7      # 5 s timeout + 2 s margin
LANDING_ERROR_M = 5
COMMAND_LOSSY_S = 10     # command repeated every second until confirmed
COMMAND_DELAYED_S = 5    # 3 s delay + 2 s margin
CONFIRM_DELAYED_S = 8    # 3 s there + 3 s back + 2 s margin
FLAPPING_REACTION_S = 30


@dataclass(frozen=True)
class Scenario:
    key: str
    title: str
    profile: Profile
    rule: str
    watch_s: float
    command_at: float | None = None   # when the operator orders "return home"
    retry: bool = False
    until_landed: bool = False


SCENARIOS = [
    Scenario("full_loss", "Full link loss", Profile("full_loss", cut=True),
             f"Starts returning home within {LOSS_REACTION_S} s, lands within {LANDING_ERROR_M} m "
             "of home and stops its motors.",
             watch_s=180, until_landed=True),
    Scenario("loss_50", "50% of messages lost", Profile("loss_50", loss=0.5),
             "Only continues the mission or returns home. An operator's \"return home\" order, "
             f"repeated every second, works within {COMMAND_LOSSY_S} s.",
             watch_s=60, command_at=20, retry=True),
    Scenario("delay_3s", "3-second delay", Profile("delay_3s", delay=3.0),
             "No false alarm before the order. A single \"return home\" order works within "
             f"{COMMAND_DELAYED_S} s and is confirmed within {CONFIRM_DELAYED_S} s.",
             watch_s=60, command_at=20),
    Scenario("flapping", "Flapping link: 3 s down, 1 s up", Profile("flapping", down_s=3.0, up_s=1.0),
             f"The link is down 75% of the time, so the drone returns home within {FLAPPING_REACTION_S} s.",
             watch_s=60),
]


@dataclass
class Check:
    name: str
    limit: str
    measured: str
    ok: bool


def within(value, limit):
    return value is not None and value <= limit


def seconds(value):
    return "never" if value is None else f"{value:.1f} s"


def judge(key, f):
    """Turn measured facts into checks. All times are seconds after the link went bad,
    or after the order was sent for command_s and confirm_s."""
    checks = [Check("Simulator ran in real time", "95-105%", f"{f['clock_ratio']:.1%}",
                    0.95 <= f["clock_ratio"] <= 1.05)]
    if key == "full_loss":
        checks += [
            Check("Started returning home", f"within {LOSS_REACTION_S} s", seconds(f["rtl_s"]),
                  within(f["rtl_s"], LOSS_REACTION_S)),
            Check("Landed and stopped motors", "yes", seconds(f["disarmed_s"]), f["disarmed_s"] is not None),
            Check("Landing distance from home", f"within {LANDING_ERROR_M} m", f"{f['final_distance_m']:.1f} m",
                  f["disarmed_s"] is not None and f["final_distance_m"] <= LANDING_ERROR_M)]
    elif key == "loss_50":
        checks.append(Check("Modes used", "only AUTO or RTL", ", ".join(f["modes"]),
                            set(f["modes"]) <= {"AUTO", "RTL"}))
        if f["rtl_before_command"]:
            checks.append(Check("Return-home order", "not needed",
                                f"drone was already returning after {seconds(f['rtl_s'])}", True))
        else:
            checks.append(Check("Return-home order worked", f"within {COMMAND_LOSSY_S} s",
                                seconds(f["command_s"]), within(f["command_s"], COMMAND_LOSSY_S)))
    elif key == "delay_3s":
        checks += [
            Check("No false alarm before the order", "mission continues",
                  f"returned home by itself after {seconds(f['rtl_s'])}" if f["rtl_before_command"]
                  else "mission continued", not f["rtl_before_command"]),
            Check("Return-home order worked", f"within {COMMAND_DELAYED_S} s", seconds(f["command_s"]),
                  within(f["command_s"], COMMAND_DELAYED_S)),
            Check("Order confirmed to operator", f"within {CONFIRM_DELAYED_S} s", seconds(f["confirm_s"]),
                  within(f["confirm_s"], CONFIRM_DELAYED_S))]
    elif key == "flapping":
        checks.append(Check("Started returning home", f"within {FLAPPING_REACTION_S} s", seconds(f["rtl_s"]),
                            within(f["rtl_s"], FLAPPING_REACTION_S)))
    else:
        raise ValueError(f"no rule for {key}")
    return checks
