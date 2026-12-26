"""Records flights for the replay page in docs/, which GitHub Pages can host.

    .venv/bin/python -m badlink.record

The page there is the same as the live view, but it plays these recordings."""
import json
import sys
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime

from . import plan, rules
from .drone import ROOT
from .live import INSTANCE, Flight, page

DOCS = ROOT / "docs"
# (file, title, ready-made test, smarter check on the drone, what to look for)
FLIGHTS = [
    ("flapping_timer_only", "Flapping link, built-in timer only", "flapping", False,
     "Watch the timer: one heartbeat every 4 s keeps restarting it."),
    ("flapping", "Flapping link, with the smarter check", "flapping", True,
     "Watch the smarter check: it counts heartbeats, so a single one does not fool it."),
    ("full_loss", "Full link loss", "full_loss", True, "Watch the built-in timer reach 5 s."),
    ("loss_50", "50% of messages lost", "loss_50", True, "Watch how many orders are lost before one gets through."),
    ("delay_3s", "3-second delay", "delay_3s", True,
     "Watch the map: the operator sees where the drone was 3 s ago."),
    ("new_route", "Silence, then a new target", "new_route", False,
     "Watch the map: the order waits for the link, then the drone changes its route."),
    ("random_bad", "Random link, connected 30% of the time", "random_bad", False,
     "Watch the link come and go at random while new targets try to get through."),
]


def tape(flight):
    """The flight's events in time order; time 0 is when the link went bad."""
    out = [e | {"t": round(e["t"] - flight.spoiled_at, 3)} for e in flight.tape]
    return sorted(out, key=lambda e: e["t"])


def main():
    started = datetime.now()
    runs = ROOT / "runs" / started.strftime("record_%Y-%m-%d_%H-%M-%S")
    flights = [Flight(plan.read(rules.READY[key] | {"drone": rules.READY[key].get("drone", {}) | {"link_check": check}}, key), runs / file, INSTANCE + 1 + i, keep_tape=True)
               for i, (file, _, key, check, _) in enumerate(FLIGHTS)]
    print(f"Flying {len(flights)} flights at the same time, up to 4 minutes", flush=True)
    with ThreadPoolExecutor(len(flights)) as pool:
        list(pool.map(Flight.fly, flights))
    broken = [f"{f.folder.name}: {f.tape[-1]['why']}" for f in flights if f.tape[-1]["status"] == "ERROR"]
    if broken:
        sys.exit("Nothing was written, these flights did not finish:\n" + "\n".join(broken))
    out = DOCS / "recordings"
    out.mkdir(parents=True, exist_ok=True)
    listing = []
    for flight, (file, title, _, _, about) in zip(flights, FLIGHTS):
        (out / f"{file}.json").write_text(json.dumps(tape(flight), separators=(",", ":")))
        (out / f"{file}.html").write_bytes((flight.folder / "report.html").read_bytes())
        listing.append({"file": file, "title": title, "about": about, "date": f"{started:%Y-%m-%d}"})
        print(f"{title}: {flight.tape[-1]['status']}")
    (DOCS / "index.html").write_text(page(recordings=listing, tests=[], broken=[]), encoding="utf-8")
    (DOCS / ".nojekyll").touch()
    print(f"Written to {DOCS}")


if __name__ == "__main__":
    main()
