from __future__ import annotations

import json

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
