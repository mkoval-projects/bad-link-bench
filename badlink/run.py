"""Flies tests from the command line and says pass or fail.

    .venv/bin/python -m badlink.run fast            checks without a drone, seconds
    .venv/bin/python -m badlink.run smoke           one flight, about 2 minutes
    .venv/bin/python -m badlink.run full            all ready-made tests at once, about 5 minutes
    .venv/bin/python -m badlink.run my_test other   your tests from my_tests/, or .json files

Several tests fly at the same time, one simulated drone each. The exit code is
0 only if no test failed, so a build server can use it."""
import argparse
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

from . import plan, report, rules, scenario
from .drone import ROOT

INSTANCE = 40
MOST = 8                    # flights at the same time
SETS = {"smoke": ["flapping"], "full": list(rules.READY)}


class Printer(scenario.Watcher):
    def __init__(self, title):
        self.title = title

    def phase(self, text):
        print(f"{datetime.now():%H:%M:%S}  {self.title}: {text}", flush=True)

    def spoiled(self, start):
        self.phase("The test begins")


def find(name):
    """Tests by set, by name or by file."""
    if name in SETS:
        return [t for t in rules.TESTS if t.key in SETS[name]]
    ready = [t for t in rules.TESTS if t.key == name]
    if ready:
        return ready
    path = Path(name) if name.endswith(".json") else plan.MY_TESTS / f"{name}.json"
    if not path.exists():
        raise ValueError(f"there is no test called {name}; see --list")
    return [plan.load(path)]


def main():
    parser = argparse.ArgumentParser(prog="badlink.run", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("tests", nargs="*", help="fast, smoke, full, or names of tests")
    parser.add_argument("--list", action="store_true", help="show all tests")
    args = parser.parse_args()
    if args.list:
        mine, broken = plan.saved()
        for t in rules.TESTS + mine:
            print(f"{t.key:28} {plan.length(t.total):>12}  {t.title}. {t.rule_text}")
        for text in broken:
            print(f"Cannot be used: {text}")
        return 0
    if not args.tests:
        parser.error("which tests? For example: smoke")
    code = 0
    if "fast" in args.tests:
        code = subprocess.run([sys.executable, "-m", "pytest", "-q", "--ignore=tests/test_drone.py"], cwd=ROOT).returncode
    try:
        chosen = {t.key: t for name in args.tests if name != "fast" for t in find(name)}
    except ValueError as e:
        parser.exit(2, f"{e}\n")
    if not chosen:
        return code
    if len(chosen) > MOST:
        parser.exit(2, f"at most {MOST} tests at the same time\n")
    if not (ROOT / "sim/arducopter").exists():
        parser.exit(2, "sim/arducopter is missing, see README.md\n")

    started = datetime.now()
    folder = ROOT / "runs" / started.strftime("run_%Y-%m-%d_%H-%M-%S")
    watchers = [Printer(t.title) for t in chosen.values()]
    with ThreadPoolExecutor(len(chosen)) as pool:
        jobs = [pool.submit(scenario.run, t, folder / t.key, INSTANCE + i, None, w)
                for i, (t, w) in enumerate(zip(chosen.values(), watchers))]
        try:
            results = [j.result() for j in jobs]
        except KeyboardInterrupt:
            print("Stopping", flush=True)
            for w in watchers:
                w.stopped = True
            results = [j.result() for j in jobs]
    report.write(results, folder / "report.html", started)
    print()
    for r in results:
        print(f"{r.status:9} {r.test.title}: {report.why(r) if not r.error else r.error.strip().splitlines()[-1]}")
    print(f"Report: {folder / 'report.html'}")
    return 1 if code or any(r.status in ("FAIL", "ERROR") for r in results) else 0


if __name__ == "__main__":
    sys.exit(main())
