import shutil
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

import pytest

from badlink import plan, report, rules, scenario

ROOT = Path(__file__).resolve().parent.parent


def pytest_addoption(parser):
    parser.addoption("--drone-param", action="append", default=[], metavar="NAME=VALUE",
                     help="change a drone setting for this run, e.g. FS_GCS_TIMEOUT=3")
    parser.addoption("--no-link-check", action="store_true",
                     help="fly without onboard/link_check.lua, with ArduPilot's own timer only")
    parser.addoption("--seed", type=int, default=1, help="which random losses to use")


@pytest.fixture(scope="session")
def flights(request):
    """Flies all selected tests at the same time, one simulated drone each."""
    if not (ROOT / "sim/arducopter").exists():
        pytest.fail("sim/arducopter is missing, see README.md")
    params = {name: float(value) for name, value in
              (item.split("=") for item in request.config.getoption("--drone-param"))}
    wanted = {i.callspec.params["key"] for i in request.session.items if "flights" in i.fixturenames}
    change = {"link_check": False} if request.config.getoption("--no-link-check") else {}
    chosen = [plan.read(data | {"seed": request.config.getoption("--seed"), "drone": data.get("drone", {}) | change}, key) for key, data in rules.READY.items() if key in wanted]
    started = datetime.now()
    folder = ROOT / "runs" / started.strftime("%Y-%m-%d_%H-%M-%S")
    folder.mkdir(parents=True)
    with ThreadPoolExecutor(len(chosen)) as pool:
        jobs = [pool.submit(scenario.run, t, folder / t.key, 10 + i, params) for i, t in enumerate(chosen)]
        results = [j.result() for j in jobs]
    report.write(results, folder / "report.html", started)
    shutil.copy(folder / "report.html", ROOT / "report.html")
    return {r.test.key: r for r in results}


def pytest_terminal_summary(terminalreporter):
    if any("test_drone" in r.nodeid for k in ("passed", "failed") for r in terminalreporter.getreports(k)):
        terminalreporter.write_line(f"Report: {ROOT / 'report.html'}")
