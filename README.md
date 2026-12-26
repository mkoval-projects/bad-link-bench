# Bad link test bench

**[Watch recorded flights in your browser](https://mkoval-projects.github.io/bad-link-bench/)**

What does a drone do when its radio link goes bad? This tool flies a simulated
drone, spoils the link between the drone and its operator, and checks the
reaction against safety rules written in advance.

```
control station  <->  bad link (this project)  <->  simulated drone (ArduPilot)
                                                          |
                                    observer on a clean link, watches only
```

The drone runs real autopilot code (ArduPilot Copter 4.7.3) in simulation.
No hardware is needed.

![Test report: the drone returns home on a flapping link](docs/report.png)

## Set up

You need Python 3.10 or newer.

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

The quick checks work right away. The flights also need the simulator program,
which is not in this repository: see [Rebuild the simulator](#rebuild-the-simulator).

## Run it

```bash
.venv/bin/python -m pytest
```

It takes about 5 minutes: the ready-made flights run at the same time, in real time.
Then open `report.html`. Every run is also kept in `runs/` with:

- `messages.jsonl`: every message and whether it was delivered or lost
- `minutes.csv`: one line a minute, with the memory in use
- `logs/00000001.BIN`: the drone's own flight log (tests up to 30 minutes)

There are three sets, and any test can be run by name:

```bash
.venv/bin/python -m badlink.run fast      # checks without a drone, seconds
.venv/bin/python -m badlink.run smoke     # one flight, about 2 minutes
.venv/bin/python -m badlink.run full      # all ready-made tests, about 5 minutes
.venv/bin/python -m badlink.run --list
```

The exit code is 0 only if nothing failed.

Try another drone setting:

```bash
.venv/bin/python -m pytest tests/test_drone.py --drone-param FS_GCS_TIMEOUT=3
```

## Watch a flight live

```bash
.venv/bin/python -m badlink.live
```

This opens a page on your own computer. Pick a test or set up your own, press
Start and watch:

- messages travelling between the operator and the drone, and where they get lost
- the real drone on a map, next to where the operator *thinks* it is
- how close the built-in timer and the smarter check are to sending it home

![Replay page: the drone goes home on a flapping link](docs/live.png)

You can also change the link while the drone flies. Such a flight has no pass or
fail, because it no longer follows a plan.

Take-off needs about a minute. The page runs the same flight code as the tests.
The only difference is that the operator also asks for the drone's position, twice
a second. The two gauges are worked out from the messages that reached the drone,
not read from the drone itself.

The same page can replay recorded flights without a simulator, for example on
GitHub Pages. To record the flights again into `docs/`:

```bash
.venv/bin/python -m badlink.record
```

## Set up your own test

Everything on the setup form can also be written in a JSON file in `my_tests/`.
Two examples are there.

- **Link**, in steps that follow one another and repeat, for each direction:
  cut, always up, regular (down, then up) or random, with message loss and delay.
- **Random link**: you choose the average quality and how often conditions change.
  Conditions differ from one spell to the next, so there can be hours of near
  silence and then a good hour. The average stays within 3 points of your choice.
- **Orders**: start, return home, or fly to a new target, once or again and again.
- **Drone**: the timer, the smarter check and their limits. Switch both off for a
  drone that should finish its job alone.
- **Pass rule**, or none, to only see what happens. On a random link, judge orders
  by seconds of *working link*, not by the clock.
- **Seed**: the same number repeats the same link. "Different every time" picks a
  new one and writes it in the report.

| Quality | Time connected |
|---|---|
| Very bad | about 5% |
| Bad | about 30% |
| Good | about 60% |
| Very good | about 90% |
| Ideal | 100% |

These names are this project's own, not a standard. The report gives the average
for the whole flight.

### Long tests

A test may last up to 7 days, in real time. Memory and disk use stay bounded, and
the computer is kept awake. If it sleeps anyway, the test says so and fails.
A full 7 days has not been flown in real time yet.

There is no fast-forward. At 5 times the speed the 50% loss test once gave a very
different answer (the order worked after 14.3 s instead of 1.0 s), and at 100 times
the tests failed, because the simulator could not keep up.

## Ready-made tests and rules

| Scenario | What the link does | Safe means |
|---|---|---|
| Full loss | Nothing gets through | Starts returning within 7 s, lands within 5 m of home |
| 50% loss | Each message has a 50% chance of being lost | Continues or returns home; the operator's order works within 10 s |
| 3 s delay | Every message is 3 s late, both ways | No false alarm; one order works within 5 s, confirmed within 8 s |
| Flapping | 3 s down, 1 s up, repeated | Returns home within 30 s |
| Silence, then a new target | Cut for 45 s, then clean | Flies on alone; the new target works within 5 s of working link |
| Random, bad | Comes and goes, connected 30% of the time | Flies on alone; each new target works within 5 s of working link |

The limits are in `badlink/rules.py`. They are this project's own judgement,
not an industry standard.

## Smarter link check

`onboard/link_check.lua` runs on the drone itself, inside ArduPilot, so it works
when the link is gone. ArduPilot's timer asks *when* the last operator heartbeat
came. The script asks *how many* came: fewer than 7 of about 20 in the last 20 s
means return home. It works next to the timer, which still handles a full loss.

- It acts only while the drone flies a mission or a guided flight.
- After it sends the drone home, an operator who resumes the mission gets a full
  new 20 s window.

It is on by default. To fly without it:

```bash
.venv/bin/python -m pytest tests/test_drone.py --no-link-check
```

`--seed 2` picks a different pattern of random losses.

## Findings so far

| Drone setting | Full loss | 50% loss | 3 s delay | Flapping |
|---|---|---|---|---|
| **5 s timer + smarter check** | pass | pass | pass | **pass**, 17.6 s |
| 5 s timer only | pass | pass | pass | **fail**, never returns |
| 3 s timer only | pass | pass | **fail**, false alarm | pass |
| No reaction (ArduPilot's default) | **fail** | pass | pass | **fail** |

- On a flapping link one heartbeat gets through every 4 s. Each one restarts the
  drone's 5 s timer, so with the timer alone it never reacts.
- A shorter 3 s timer fixes that, but then takes a 3 s delay for a lost link.
- Counting heartbeats separates the two: a flapping link delivers about 5 of 20,
  a delayed one still delivers nearly all of them.
- The price: on a randomly lossy link the check sends the drone home a little more
  often. Estimated chance of an unordered return within 60 s (20,000 random
  trials of the two rules, not flights):

  | Messages lost | Timer only | Timer + check |
  |---|---|---|
  | 30% | 9% | 9% |
  | 40% | 31% | 32% |
  | 50% | 63% | 67% |
  | 60% | 89% | 93% |

  In five simulated flights at 50% loss, the check changed nothing: the timer
  acted first in four, and in the fifth neither did.

This is how the ArduPilot setting is designed to work, not an ArduPilot bug.

## How it works

- The link drops or delays **whole MAVLink messages**, not bytes.
- The link is clean during take-off. It goes bad 100 m from home, always 0.5 s
  after an operator heartbeat, so runs are comparable.
- Random losses use a fixed seed, so they repeat.
- The observer uses a separate link and sends no heartbeats, so the drone does
  not mistake it for the operator.
- A flight that cannot be judged is an ERROR, never a pass.

| File | Job |
|---|---|
| `badlink/link.py` | The bad link |
| `badlink/drone.py` | Starts the simulator; control station and observer |
| `onboard/link_check.lua` | The smarter link check, runs on the drone |
| `badlink/plan.py` | Reads and checks a test |
| `badlink/scenario.py` | One flight from take-off to result |
| `badlink/recorder.py`, `stream.py` | Measures a flight without filling the memory |
| `badlink/run.py` | Runs tests from the command line |
| `badlink/rules.py` | Scenarios and safety limits |
| `badlink/report.py` | HTML report |
| `badlink/live.py`, `live.html` | Live view in the browser |
| `badlink/record.py` | Records flights for the replay page in `docs/` |

## Limits

- This is simulation: no real radio, jamming, antennas or video.
- Drone settings are changed from ArduPilot's defaults: `FS_GCS_ENABLE = 1`
  (return home when the operator link is lost; the default is 0, do nothing),
  `SCR_ENABLE = 1` (allows onboard scripts), and `AUTO_OPTIONS = 3` (allows arming and take-off in AUTO).
- One flight per scenario. More random seeds would say more about random links.
- The random link is a model made for this project, not a recording of a real radio.
- The simulated battery is not realistic, so a 7-day test says nothing about endurance.
- The check's numbers (7 of 20) were chosen for these scenarios. A milder flapping
  link, such as 2 s down and 2 s up, delivers about half the heartbeats and is
  not caught.
- The check assumes the operator sends one heartbeat per second.
- Only the operator link is tested. The simulated remote control stays connected.

## Rebuild the simulator

`sim/arducopter` is ArduPilot tag `Copter-4.7.3` built on an Apple Silicon Mac.
With Xcode 27 the build needs `sim/xcode27.patch`, which removes a packed layout
that the new linker rejects. It does not touch flight code.

```bash
git clone --depth 1 --branch Copter-4.7.3 --recurse-submodules --shallow-submodules https://github.com/ArduPilot/ardupilot
cd ardupilot && git apply /path/to/bad-link-bench/sim/xcode27.patch
python3 -m venv ../build-venv && ../build-venv/bin/pip install empy==3.3.4 pexpect setuptools future dronecan lxml packaging
export PATH="$PWD/../build-venv/bin:$PATH"
./waf configure --board sitl && ./waf copter
```

Then copy `build/sitl/bin/arducopter` and
`Tools/autotest/default_params/copter.parm` into `sim/`.

## Licence

GPL-3.0, see [LICENSE](LICENSE). `sim/copter.parm` and the code in
`sim/xcode27.patch` come from [ArduPilot](https://github.com/ArduPilot/ardupilot),
which uses the same licence.
