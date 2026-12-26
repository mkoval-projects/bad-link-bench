"""Mini GCS as the operator: the bad link in the middle, and what we hear of it.
No simulator and no Mini GCS needed."""
import socket
import time

import pytest

from badlink import mini_gcs, plan
from badlink.drone import HOME, M, metres
from badlink.link import DOWN, UP, BadLink


def packed(message, system=255):
    mav = M.MAVLink(None, srcSystem=system, srcComponent=190)
    return message.pack(mav)


def item(seq, command, lat, lon):
    return packed(M.MAVLink_mission_item_int_message(
        1, 1, seq, M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, command, 0, 1, 0, 0, 0, 0,
        round(lat * 1e7), round(lon * 1e7), 80, 0))


def upload(points):
    """Home, take-off, the points, return: what Mini GCS sends."""
    n = len(points)
    return [packed(M.MAVLink_mission_count_message(1, 1, n + 3, 0)),
            item(0, M.MAV_CMD_NAV_WAYPOINT, *HOME[:2]), item(1, M.MAV_CMD_NAV_TAKEOFF, *HOME[:2]),
            *(item(i + 2, M.MAV_CMD_NAV_WAYPOINT, *p) for i, p in enumerate(points)),
            item(n + 2, M.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0)]


POINTS = [(43.0961, 11.6440), (43.0940, 11.6420)]


def test_an_uploaded_route_is_heard_without_home_and_takeoff():
    heard = mini_gcs.Listener()
    for raw in upload(POINTS):
        heard.delivered(UP, raw)
    (_, route), = heard.routes.since(0)[0]
    assert route == [pytest.approx(metres(round(a * 1e7), round(b * 1e7))) for a, b in POINTS]


def test_a_route_that_did_not_fully_arrive_is_not_a_route():
    heard = mini_gcs.Listener()
    for i, raw in enumerate(upload(POINTS)):
        if i != 3:
            heard.delivered(UP, raw)
    assert not heard.routes.since(0)[0]


def test_a_repeated_part_does_not_make_a_second_route():
    heard = mini_gcs.Listener()
    parts = upload(POINTS)
    for raw in parts + parts[-1:]:
        heard.delivered(UP, raw)
    assert len(heard.routes.since(0)[0]) == 1


def test_the_link_speaks_to_the_control_station_first(tmp_path):
    """The bridge waits for the drone's first message, so the link must know where to send it."""
    station, server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), socket.socket()
    for s in (station, server):
        s.bind(("127.0.0.1", 0))
    server.listen()
    station.settimeout(5)
    heard = []
    link = BadLink(server.getsockname()[1], tmp_path / "messages.jsonl", 1, station.getsockname()[1],
                   lambda way, raw: heard.append(way))
    try:
        peer, _ = server.accept()
        beat = packed(M.MAVLink_heartbeat_message(2, 3, 0, 0, 4, 3), system=1)
        peer.sendall(beat)
        raw, back = station.recvfrom(2048)
        assert raw == beat
        station.sendto(packed(M.MAVLink_heartbeat_message(6, 8, 0, 0, 4, 3)), back)
        peer.settimeout(5)
        assert peer.recv(2048)
        end = time.monotonic() + 2
        while len(heard) < 2 and time.monotonic() < end:
            time.sleep(0.01)
        assert heard == [DOWN, UP]
        peer.close()
    finally:
        link.close()
        for s in (station, server):
            s.close()


def test_orders_and_a_person_do_not_mix():
    test = {"title": "x", "operator": "mini_gcs", "steps": [{"seconds": 10}]}
    assert plan.read(test).operator == "mini_gcs"
    with pytest.raises(ValueError, match="Mini GCS"):
        plan.read(test | {"orders": [{"at": 1, "what": "home"}]})


def test_a_missing_mini_gcs_is_explained(tmp_path, monkeypatch):
    monkeypatch.setattr(mini_gcs, "BRIDGE", tmp_path / "nothing")
    with pytest.raises(RuntimeError, match="not set up"):
        mini_gcs.MiniGcs(tmp_path)
