"""Checks the bad link itself. No simulator needed, takes about a second."""
import socket
import time

import pytest

from badlink.link import DOWN, UP, BadLink, Decider, MessageSplitter, Profile, mavlink


def fates(profile, n=1000, seed=1):
    d = Decider(profile, seed)
    return [d.deliver_after(i * 0.01) for i in range(n)]


def heartbeat(seq=0):
    mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    mav.seq = seq
    return mav.heartbeat_encode(2, 3, 0, 0, 4).pack(mav)


def test_clean_link_delivers_everything_at_once():
    assert fates(Profile()) == [0.0] * 1000


def test_cut_link_delivers_nothing():
    assert fates(Profile(cut=True)) == [None] * 1000


def test_loss_is_close_to_the_requested_share():
    lost = fates(Profile(loss=0.5), n=10_000).count(None)
    assert 0.48 < lost / 10_000 < 0.52


def test_same_seed_gives_the_same_losses():
    assert fates(Profile(loss=0.5), seed=7) == fates(Profile(loss=0.5), seed=7)
    assert fates(Profile(loss=0.5), seed=7) != fates(Profile(loss=0.5), seed=8)


def test_delay_holds_every_message():
    assert fates(Profile(delay=3.0)) == [3.0] * 1000


@pytest.mark.parametrize("t, up", [(0, False), (2.99, False), (3.0, True), (3.99, True),
                                   (4.0, False), (7.5, True)])
def test_flapping_is_down_three_seconds_then_up_one(t, up):
    assert Profile(down_s=3, up_s=1).is_up(t) is up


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
    link.set_profile(Profile(cut=True))
    station.send(heartbeat(2))
    drone.sendall(heartbeat(3))
    drone.settimeout(0.3)
    station.settimeout(0.3)
    with pytest.raises(TimeoutError):
        drone.recv(999)
    with pytest.raises(TimeoutError):
        station.recv(999)
    assert {(e["dir"], e["fate"]) for e in link.log[-2:]} == {(UP, "lost"), (DOWN, "lost")}


def test_proxy_delays_by_the_requested_time(wires):
    link, drone, station = wires
    link.set_profile(Profile(delay=0.5))
    sent = time.monotonic()
    station.send(heartbeat(1))
    assert drone.recv(999) == heartbeat(1)
    assert 0.5 <= time.monotonic() - sent < 0.6
