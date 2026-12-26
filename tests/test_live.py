"""The live view: what it reads from a flight, how it stays small, and who may
talk to it. No simulator needed."""
import http.client
import json
import threading
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

import pytest

from badlink import clock, live, plan, record, rules
from badlink.link import DOWN, UP
from badlink.stream import Stream


def flight_with(*events, spoiled=10.0):
    f = live.Flight(rules.TESTS[0], "unused", keep_tape=True)
    f.parts = {name: SimpleNamespace(inbox=Stream(), events=Stream()) for name in ("observer", "station", "link")}
    f.spoiled(spoiled)
    for e in events:
        f.parts["link"].events.append(e)
    f.collect()
    return f


def sent(number, t, direction, kind, lost=False):
    return {"kind": "sent", "id": number, "t": t, "dir": direction, "type": kind, "lost": lost}


def arrived(number, t, direction, kind):
    return {"kind": "arrived", "id": number, "t": t, "dir": direction, "type": kind}


def kinds(f):
    return [(e["kind"], e.get("what")) for e in f.tape if e["kind"] in ("sent", "arrived")]


def test_a_delayed_message_is_sent_first_and_arrives_later():
    f = flight_with(sent(1, 11.0, UP, "HEARTBEAT"))
    assert kinds(f) == [("sent", "beat")]
    f.parts["link"].events.append(arrived(1, 14.0, UP, "HEARTBEAT"))
    f.collect()
    f.collect()
    assert kinds(f) == [("sent", "beat"), ("arrived", "beat")]
    assert f.tape[-1]["t"] == 14.0 and not f.shown


def test_a_lost_message_never_arrives():
    f = flight_with(sent(1, 11.0, UP, "COMMAND_INT", lost=True))
    assert kinds(f) == [("sent", "order")] and f.tape[-1]["lost"]


def test_link_changes_from_the_real_link_reach_the_page():
    f = flight_with({"kind": "link", "t": 10.0, "up": True, "loss": 0, "delay": 0},
                    {"kind": "link", "t": 12.0, "up": False, "loss": 0, "delay": 0})
    assert [(e["t"], e["up"]) for e in f.tape if e["kind"] == "link"] == [(10.0, True), (12.0, False)]
    assert f.bands.items == [(10.0, 2.0, 2.0, 2.0)]


def test_setup_messages_are_not_shown_as_orders():
    f = flight_with(sent(1, 9.0, UP, "COMMAND_LONG"), arrived(1, 9.0, UP, "COMMAND_LONG"),
                    sent(2, 9.0, DOWN, "COMMAND_ACK"), sent(3, 11.0, UP, "PARAM_REQUEST_READ"))
    assert kinds(f) == []


def test_recording_starts_counting_when_the_link_goes_bad():
    f = flight_with(sent(1, 11.5, UP, "HEARTBEAT"), arrived(1, 11.51, UP, "HEARTBEAT"))
    tape = record.tape(f)
    assert [e["t"] for e in tape if e["kind"] == "spoiled"] == [0]
    assert tape == sorted(tape, key=lambda e: e["t"])


def test_a_week_of_flight_stays_small(monkeypatch):
    now = [0.0]
    monkeypatch.setattr(clock, "now", lambda: now[0])
    f = live.Flight(rules.TESTS[0], "unused")
    f.spoiled(0.0)
    for i in range(7 * 86400 // 2):
        now[0] = i * 2.0
        f.add("sent", id=i, what="beat", lost=i % 2 == 0)
        f.add("drone", n=i % 500, e=0, alt=20, clock=now[0])
        f.add("link", up=i % 2 == 0, loss=0, delay=0)
    events, _ = f.snapshot()
    assert len(events) < 5000 and f.tape is None
    assert sum(e["sent"] for e in events if e["kind"] == "beats") > 300_000      # the past is summarised, not dropped
    assert events[-1]["t"] == now[0]


def test_preview_tells_the_average_quality():
    p = live.preview({"steps": [{"seconds": 7 * 86400, "to_drone": {"quality": 0.6, "swing": 3600}}], "seed": 5})
    assert p["name"] == "Good" and abs(p["quality"] - 0.6) < 0.05 and len(p["columns"]) == 400
    assert live.preview({"steps": [{"seconds": 60}]})["name"] == "Ideal"


@pytest.fixture
def port():
    server = ThreadingHTTPServer(("127.0.0.1", 0), live.handler(live.Bench()))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield server.server_address[1]
    server.shutdown()
    server.server_close()


def ask(port, method, path, body=None, **headers):
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    c.request(method, path, body, headers)
    answer = c.getresponse()
    return answer.status, answer.read().decode()


def test_page_is_served_with_the_tests(port):
    status, text = ask(port, "GET", "/")
    assert status == 200 and '"random_bad"' in text and "/*SETUP*/" not in text


def test_other_websites_cannot_start_a_flight(port):
    assert ask(port, "POST", "/start", "{}", Origin="https://example.com")[0] == 403
    assert ask(port, "GET", "/", Host="example.com")[0] == 403


def test_bad_requests_are_refused_with_a_reason(port):
    status, text = ask(port, "POST", "/start", '{"steps": []}')
    assert status == 400 and "at least one link step" in json.loads(text)["error"]
    assert ask(port, "POST", "/start", "[1]")[0] == 400
    assert ask(port, "POST", "/link", '{"to_drone": {"cut": true}}')[0] == 409     # nothing is flying
    assert ask(port, "GET", "/../README.md")[0] == 404


def test_save_keeps_the_test(port, tmp_path, monkeypatch):
    monkeypatch.setattr(plan, "MY_TESTS", tmp_path)
    assert ask(port, "POST", "/save", json.dumps(rules.READY["flapping"] | {"title": "My ../ test"}))[0] == 200
    (test,), broken = plan.saved()
    assert test.key == "my_test" and not broken and test.rule["home_s"] == 30


def test_the_sticks_have_their_own_state_for_a_page_that_opens_late():
    f = flight_with()
    f.parts["sticks"] = SimpleNamespace(events=Stream())
    for e in ({"kind": "stick", "t": 10.0, "up": True, "loss": 0, "delay": 0},
              {"kind": "stick", "t": 12.0, "up": False, "loss": 0, "delay": 0}, {"kind": "signal", "t": 12.0, "ok": False}):
        f.parts["sticks"].events.append(e)
    f.collect()
    assert f.stick_bands.items == [(10.0, 2.0, 2.0, 2.0)] and f.bands.items == []
    late = {e["kind"]: e for e in f.snapshot()[0]}
    assert late["stickband"]["up"] == 2.0 and late["stick"]["up"] is False and late["signal"]["ok"] is False


def test_changing_the_sticks_by_hand_needs_sticks_in_the_test():
    f = flight_with()
    assert not f.change_link({"sticks": {"cut": True}}) and not f.by_hand
    changed = []
    f.parts["sticks"] = SimpleNamespace(set_timeline=lambda t: changed.append(t) or 11.0)
    assert f.change_link({"sticks": {"cut": True}}) and changed[0].steps[0].sticks.cut
    assert f.tape[-1]["link"] == "sticks"


def test_preview_shows_the_sticks_only_when_they_are_tested():
    assert "sticks" not in live.preview({"steps": [{"seconds": 60}]})
    p = live.preview({"steps": [{"seconds": 60, "sticks": {"down": 0.8, "up": 0.2}}], "pilot": {}})
    assert p["name"] == "Ideal" and abs(p["sticks"]["quality"] - 0.2) < 0.03
