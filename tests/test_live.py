"""The live view: what it reads from a flight, and who may talk to it. No simulator needed."""
import http.client
import threading
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

import pytest

from badlink import live, record, rules
from badlink.link import DOWN, UP


def flight_with(log):
    f = live.Flight(rules.SCENARIOS[0], True, "unused")
    f.parts = {"observer": SimpleNamespace(inbox=[]), "station": SimpleNamespace(inbox=[]),
               "link": SimpleNamespace(log=log)}
    f.spoiled(10.0)
    return f


def entry(t, direction, kind, fate="queued", sent_at=None):
    return {"t": t, "dir": direction, "type": kind, "fate": fate, "sent_at": sent_at}


def kinds(f):
    return [(e["kind"], e.get("what")) for e in f.events if e["kind"] in ("sent", "arrived")]


def test_a_delayed_message_is_sent_first_and_arrives_later():
    message = entry(11.0, UP, "HEARTBEAT")
    f = flight_with([message])
    f.collect()
    assert kinds(f) == [("sent", "beat")]
    message.update(fate="delivered", sent_at=14.0)
    f.collect()
    f.collect()
    assert kinds(f) == [("sent", "beat"), ("arrived", "beat")]
    assert f.events[-1]["t"] == 14.0


def test_a_lost_message_never_arrives():
    f = flight_with([entry(11.0, UP, "COMMAND_LONG", "lost")])
    f.collect()
    assert kinds(f) == [("sent", "order")] and f.events[-1]["lost"]


def test_setup_messages_are_not_shown_as_orders():
    f = flight_with([entry(9.0, UP, "COMMAND_LONG", "delivered", 9.0), entry(9.0, DOWN, "COMMAND_ACK", "delivered", 9.0),
                     entry(11.0, UP, "PARAM_REQUEST_READ", "delivered", 11.0)])
    f.collect()
    assert kinds(f) == []


def test_the_page_uses_the_same_limits_as_the_drone():
    assert live.check_limits() == {"window": 20, "min": 7, "spacing": 0.5}


def test_recording_starts_counting_when_the_link_goes_bad():
    f = flight_with([entry(11.5, UP, "HEARTBEAT", "delivered", 11.51)])
    f.collect()
    tape = record.tape(f)
    assert [e["t"] for e in tape if e["kind"] == "spoiled"] == [0]
    assert tape == sorted(tape, key=lambda e: e["t"])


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


def test_page_is_served_with_the_scenarios(port):
    status, text = ask(port, "GET", "/")
    assert status == 200 and '"flapping"' in text and "/*SETUP*/" not in text


def test_other_websites_cannot_start_a_flight(port):
    assert ask(port, "POST", "/start", "{}", Origin="https://example.com")[0] == 403
    assert ask(port, "GET", "/", Host="example.com")[0] == 403


def test_unknown_scenario_and_bad_requests_are_refused(port):
    assert ask(port, "POST", "/start", '{"scenario": "nope"}')[0] == 409
    assert ask(port, "POST", "/start", "[1]")[0] == 400
    assert ask(port, "GET", "/../README.md")[0] == 404
