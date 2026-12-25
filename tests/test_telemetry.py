from __future__ import annotations

import json
import math

import pytest

from flypi.telemetry import GPS, Battery, Position, Telemetry

SECTIONS = {
    "position": {"lat", "lon", "alt_msl", "alt_rel", "heading"},
    "velocity": {"north", "east", "down", "groundspeed", "airspeed", "climb_rate"},
    "attitude": {"roll", "pitch", "yaw"},
    "battery": {"voltage", "current", "remaining"},
    "gps": {"fix_type", "satellites", "hdop"},
}


def test_to_dict_of_empty_snapshot_is_json_serialisable():
    d = Telemetry().to_dict()
    assert json.loads(json.dumps(d)) == d
    assert d["armed"] is False
    assert d["mode"] is None
    for name, keys in SECTIONS.items():
        assert set(d[name]) == keys
        assert all(v is None for v in d[name].values())


def test_to_dict_carries_values_and_leaves_out_derived_properties():
    t = Telemetry(
        armed=True,
        mode="GUIDED",
        position=Position(lat=-35.363261, lon=149.16523, alt_rel=4.5),
        battery=Battery(voltage=12.6, remaining=87),
        gps=GPS(fix_type=3, satellites=12),
    )
    d = t.to_dict()
    assert d["armed"] is True
    assert d["mode"] == "GUIDED"
    assert d["position"]["lat"] == -35.363261
    assert d["battery"] == {"voltage": 12.6, "current": None, "remaining": 87}
    assert d["gps"] == {"fix_type": 3, "satellites": 12, "hdop": None}
    assert "has_3d_fix" not in d["gps"]


def test_to_dict_replaces_nonfinite_values_only_in_the_output():
    t = Telemetry(
        heartbeat_age=math.inf,
        position=Position(lat=-35.0, lon=0.0, alt_rel=math.nan),
        battery=Battery(current=-math.inf),
    )
    d = t.to_dict()
    json.dumps(d, allow_nan=False)
    assert d["heartbeat_age"] is None
    assert d["position"]["alt_rel"] is None
    assert d["battery"]["current"] is None
    assert d["position"]["lat"] == -35.0
    assert d["position"]["lon"] == 0.0
    assert math.isnan(t.position.alt_rel)
    assert t.battery.current == -math.inf


def test_to_dict_returns_a_copy():
    t = Telemetry()
    t.to_dict()["position"]["lat"] = 1.0
    assert t.position.lat is None


def test_to_dict_of_live_telemetry_round_trips_through_json(fly):
    drone, _ = fly()
    t = drone.wait_until(
        lambda t: t.position.lat is not None and t.battery.voltage is not None,
        timeout=5,
        description="telemetry",
    )
    d = json.loads(json.dumps(t.to_dict()))
    assert d["mode"] == "STABILIZE"
    assert d["position"]["lat"] == pytest.approx(-35.363261)
    assert d["battery"]["remaining"] == 87
    assert d["gps"]["fix_type"] == 3


def test_home_position_none_before_arrival_and_requested_on_wait_ready(fly):
    drone, vehicle = fly(has_home=False)
    assert drone.home is None

    # wait_ready requests HOME_POSITION, which is refused while the vehicle has none yet.
    drone.wait_ready(timeout=5)
    assert drone.home is None

    # Arming sets and sends HOME_POSITION.
    drone.arm()
    drone.wait_until(lambda _: drone.home is not None, timeout=3, description="home position")
    home = drone.home
    assert home is not None
    assert home.lat == pytest.approx(-35.363261)
    assert home.lon == pytest.approx(149.16523)
    assert home.alt_msl == pytest.approx(100.0)
    assert drone.telemetry.position.distance_to(home.lat, home.lon) == pytest.approx(0.0, abs=1.0)
    assert home.distance_to(home.lat, home.lon) == pytest.approx(0.0, abs=1e-6)

    # A subsequent HOME_POSITION replaces the previous value (e.g. re-arming elsewhere).
    vehicle.send_home_position(lat=-35.3640, lon=149.1660, alt_msl=112.5)
    drone.wait_until(
        lambda _: drone.home is not None and abs(drone.home.alt_msl - 112.5) < 0.01,
        timeout=3,
        description="updated home position",
    )
    updated = drone.home
    assert updated is not None
    assert updated.lat == pytest.approx(-35.3640)
    assert updated.lon == pytest.approx(149.1660)
    assert updated.alt_msl == pytest.approx(112.5)


def test_home_position_fetched_during_wait_ready(fly):
    drone, _ = fly()
    assert drone.home is None

    drone.wait_ready(timeout=5)
    home = drone.home
    assert home is not None
    assert home.lat == pytest.approx(-35.363261)
    assert home.lon == pytest.approx(149.16523)
    assert home.alt_msl == pytest.approx(100.0)
