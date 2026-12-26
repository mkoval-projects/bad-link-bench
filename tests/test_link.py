"""Checks the bad link itself. No simulator needed, takes about a second."""
import socket
import time

import pytest

from badlink.link import (DOWN, UP, BadLink, Decider, MessageLog, MessageSplitter, Step, Timeline, Way, mavlink,
                          weather)


def line(way, seconds=100_000):
    return Timeline([Step(seconds, way, way)])


def fates(way, n=1000, seed=1, direction=UP):
    d = Decider(line(way), direction, seed)
    return [d.deliver_after(i * 0.01) for i in range(n)]


def heartbeat(seq=0):
    mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    mav.seq = seq
    return mav.heartbeat_encode(2, 3, 0, 0, 4).pack(mav)


def test_clean_link_delivers_everything_at_once():
    assert fates(Way()) == [0.0] * 1000


def test_cut_link_delivers_nothing():
    assert fates(Way(cut=True)) == [None] * 1000


def test_loss_is_close_to_the_requested_share():
    lost = fates(Way(loss=0.5), n=10_000).count(None)
    assert 0.48 < lost / 10_000 < 0.52


def test_same_seed_gives_the_same_losses():
    assert fates(Way(loss=0.5), seed=7) == fates(Way(loss=0.5), seed=7)
    assert fates(Way(loss=0.5), seed=7) != fates(Way(loss=0.5), seed=8)


def test_delay_holds_every_message():
    assert fates(Way(delay=3.0)) == [3.0] * 1000


@pytest.mark.parametrize("t, up", [(0, False), (2.99, False), (3.0, True), (3.99, True),
                                   (4.0, False), (7.5, True)])
def test_flapping_is_down_three_seconds_then_up_one(t, up):
    assert Way(down=3, up=1).state(t)[0] is up


@pytest.mark.parametrize("quality", [0.05, 0.3, 0.6, 0.9])
@pytest.mark.parametrize("seconds, swing", [(300, 60), (7200, 900), (7 * 86400, 7200)])
def test_random_link_keeps_the_average_that_was_asked_for(quality, seconds, swing):
    assert abs(weather(quality, swing, seconds, "x").share - quality) <= 0.03


def test_random_link_measured_from_outside_agrees():
    way = Way(quality=0.6, swing=300)
    assert abs(sum(way.state(t, 86400, "a")[0] for t in range(86400)) / 86400 - 0.6) < 0.04


def test_random_link_is_irregular_and_repeatable():
    w = weather(0.3, 300, 7200, "x")
    lengths = [b - a for a, b in zip(w.changes, w.changes[1:])]
    assert max(lengths) > 10 * sorted(lengths)[len(lengths) // 2]
    states = lambda seed: [Way(quality=0.3).state(t, 7200, seed)[0] for t in range(7200)]
    assert states("x") == states("x") != states("y")


def test_ideal_and_dead_random_links():
    assert all(Way(quality=1).state(t, 1000, "x")[0] for t in range(1000))
    assert not any(Way(quality=0).state(t, 1000, "x")[0] for t in range(1000))


def test_both_directions_of_a_random_link_go_together():
    timeline = line(Way(quality=0.5), 600)
    up, down = Decider(timeline, UP, 3), Decider(timeline, DOWN, 3)
    assert [up.state(t)[0] for t in range(600)] == [down.state(t)[0] for t in range(600)]


def test_steps_follow_one_another_and_repeat_for_a_week():
    t = Timeline([Step(10, Way(cut=True)), Step(20)], 7 * 86400)
    assert [t.at(s)[0] for s in (0, 9.9, 10, 29.9, 30, 40)] == [0, 0, 1, 1, 0, 1]
    assert t.at(7 * 86400 + 99)[3] == 7 * 86400 // 30 - 1


def test_message_log_stays_small_and_keeps_the_start(tmp_path):
    log = MessageLog(tmp_path / "log.jsonl", max_bytes=1000, newest=2)
    for i in range(1000):
        log.write({"n": i})
    log.close()
    files = list(tmp_path.iterdir())
    assert len(files) == 3 and sum(f.stat().st_size for f in files) <= 3000
    assert (tmp_path / "log.jsonl").read_text().startswith('{"n": 0}')
    assert any('{"n": 999}' in f.read_text() for f in files)


def test_splitter_joins_a_message_that_arrives_in_pieces():
    raw = heartbeat()
    s = MessageSplitter()
    assert s.feed(raw[:5]) == []
    assert s.feed(raw[5:]) == [("HEARTBEAT", raw)]


def test_splitter_separates_messages_and_skips_noise():
    a, b = heartbeat(1), heartbeat(2)
    assert MessageSplitter().feed(b"\x00\x01" + a + b) == [("HEARTBEAT", a), ("HEARTBEAT", b)]


@pytest.fixture
def wires(tmp_path):
    """A real BadLink between a fake drone and a fake station."""
    server = socket.create_server(("127.0.0.1", 0))
    link = BadLink(server.getsockname()[1], tmp_path / "log.jsonl")
    drone, _ = server.accept()
    station = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    station.connect(("127.0.0.1", link.port))
    drone.settimeout(1)
    station.settimeout(1)
    yield link, drone, station
    link.close()
    assert link.error is None
    for s in (server, drone, station):
        s.close()


def test_proxy_passes_messages_unchanged_both_ways(wires):
    _, drone, station = wires
    station.send(heartbeat(1))
    assert drone.recv(999) == heartbeat(1)
    drone.sendall(heartbeat(2))
    assert station.recv(999) == heartbeat(2)


def test_proxy_cuts_both_ways_and_logs_it(wires):
    link, drone, station = wires
    station.send(heartbeat(1))
    drone.recv(999)
    link.set_timeline(line(Way(cut=True)))
    station.send(heartbeat(2))
    drone.sendall(heartbeat(3))
    drone.settimeout(0.3)
    station.settimeout(0.3)
    with pytest.raises(TimeoutError):
        drone.recv(999)
    with pytest.raises(TimeoutError):
        station.recv(999)
    sent = [e for e in link.events.since(0)[0] if e["kind"] == "sent"]
    assert {(e["dir"], e["lost"]) for e in sent[-2:]} == {(UP, True), (DOWN, True)}


def test_proxy_delays_by_the_requested_time(wires):
    link, drone, station = wires
    link.set_timeline(line(Way(delay=0.5)))
    sent = time.monotonic()
    station.send(heartbeat(1))
    assert drone.recv(999) == heartbeat(1)
    assert 0.5 <= time.monotonic() - sent < 0.6
