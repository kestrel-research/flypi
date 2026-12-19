from __future__ import annotations

import pytest

import flypi
from flypi import drone as drone_module

PARAMS = {"FS_GCS_ENABLE": 0.0, "RTL_ALT": 1500.0, "WPNAV_SPEED": 500.0}


@pytest.fixture
def fast_params(monkeypatch):
    """Shorten the wait for an answer so the no-answer paths run quickly."""
    monkeypatch.setattr(drone_module, "_PARAM_WAIT", 0.2)


def test_get_param_reads_the_value(fly):
    drone, vehicle = fly(params=PARAMS)
    value = drone.get_param("RTL_ALT")
    assert value == 1500.0
    assert isinstance(value, float)
    assert vehicle.param_reads_received == 1


def test_set_param_writes_and_confirms(fly):
    drone, vehicle = fly(params=PARAMS)
    drone.set_param("RTL_ALT", 2000)
    assert vehicle.params["RTL_ALT"] == 2000.0
    assert drone.get_param("RTL_ALT") == 2000.0
    assert vehicle.param_sets_received == 1


def test_set_param_accepts_a_value_that_is_rounded_to_float32(fly):
    drone, vehicle = fly(params=PARAMS)
    drone.set_param("WPNAV_SPEED", 0.1)  # 0.1 is not exact as a float32
    assert drone.get_param("WPNAV_SPEED") == pytest.approx(0.1, rel=1e-6)


def test_16_character_name_is_not_truncated(fly):
    name = "A" * 16  # exactly 16: not null-terminated on the wire
    drone, vehicle = fly(params={name: 3.0})
    assert drone.get_param(name) == 3.0
    drone.set_param(name, 4.0)
    assert vehicle.params[name] == 4.0


def test_get_param_for_an_unknown_name_raises(fly, fast_params):
    drone, vehicle = fly(params=PARAMS)
    with pytest.raises(flypi.ParamError, match="NO_SUCH_PARAM") as info:
        drone.get_param("NO_SUCH_PARAM")
    assert info.value.name == "NO_SUCH_PARAM"
    assert info.value.actual is None
    assert vehicle.param_reads_received == drone_module._PARAM_ATTEMPTS


def test_set_param_for_an_unknown_name_raises(fly, fast_params):
    drone, vehicle = fly(params=PARAMS)
    with pytest.raises(flypi.ParamError, match="NO_SUCH_PARAM"):
        drone.set_param("NO_SUCH_PARAM", 1)
    assert "NO_SUCH_PARAM" not in vehicle.params


def test_lost_echo_is_resent(fly, fast_params):
    drone, vehicle = fly(params=PARAMS, drop_param_echoes=1)
    drone.set_param("RTL_ALT", 2500)
    assert vehicle.params["RTL_ALT"] == 2500.0
    assert vehicle.param_sets_received == 2


def test_lost_answer_to_a_read_is_asked_again(fly, fast_params):
    drone, vehicle = fly(params=PARAMS, drop_param_echoes=2)
    assert drone.get_param("RTL_ALT") == 1500.0
    assert vehicle.param_reads_received == 3


def test_set_param_that_never_echoes_raises(fly, fast_params):
    drone, vehicle = fly(params=PARAMS, drop_param_echoes=100)
    with pytest.raises(flypi.ParamError, match="RTL_ALT") as info:
        drone.set_param("RTL_ALT", 2500)
    assert info.value.actual is None
    assert vehicle.param_sets_received == drone_module._PARAM_ATTEMPTS


def test_clamped_value_raises_and_reports_the_stored_value(fly, fast_params):
    drone, vehicle = fly(params=PARAMS, param_limits={"RTL_ALT": (200.0, 8000.0)})
    with pytest.raises(flypi.ParamError, match="8000") as info:
        drone.set_param("RTL_ALT", 99999)
    assert info.value.name == "RTL_ALT"
    assert info.value.requested == 99999.0
    assert info.value.actual == 8000.0
    assert vehicle.param_sets_received == 1  # a clamped value is final, not retried


@pytest.mark.parametrize("name", ["", "A" * 17, "RTL ALT\0", "ALT_\u00e9"])
def test_bad_names_are_rejected_before_anything_is_sent(fly, name):
    drone, vehicle = fly(params=PARAMS)
    with pytest.raises(ValueError, match="parameter name"):
        drone.get_param(name)
    with pytest.raises(ValueError, match="parameter name"):
        drone.set_param(name, 1)
    assert vehicle.param_reads_received == 0
    assert vehicle.param_sets_received == 0


@pytest.mark.parametrize("value", [float("nan"), float("inf"), 1e39, "5", None, True])
def test_bad_values_are_rejected_before_anything_is_sent(fly, value):
    drone, vehicle = fly(params=PARAMS)
    with pytest.raises((ValueError, TypeError), match="value"):
        drone.set_param("RTL_ALT", value)
    assert vehicle.param_sets_received == 0


def test_other_params_are_not_confused_with_the_requested_one(fly):
    drone, vehicle = fly(params=PARAMS)
    assert drone.get_param("WPNAV_SPEED") == 500.0
    assert drone.get_param("FS_GCS_ENABLE") == 0.0
    assert drone.get_param("RTL_ALT") == 1500.0


@pytest.mark.parametrize("order", ["before", "after"])
def test_stale_echo_does_not_fail_a_write_that_succeeded(fly, fast_params, order):
    # A second GCS makes the vehicle re-broadcast the old value around our echo.
    drone, vehicle = fly(params=PARAMS, stale_param_values={"RTL_ALT": (1500.0, order)})
    drone.set_param("RTL_ALT", 2000)
    assert vehicle.params["RTL_ALT"] == 2000.0
    assert vehicle.param_sets_received == 1


def test_get_param_ignores_a_parameter_from_another_component(fly, fast_params):
    # A gimbal on the same system answers first with its own RTL_ALT.
    drone, _ = fly(params=PARAMS, foreign_param_values={"RTL_ALT": 7.0})
    assert drone.get_param("RTL_ALT") == 1500.0


def test_set_param_is_not_confirmed_by_another_component(fly, fast_params):
    drone, vehicle = fly(
        params=PARAMS,
        drop_param_echoes=99,  # the autopilot's own echoes are lost
        foreign_param_values={"RTL_ALT": 2000.0},  # a gimbal "confirms" the new value
    )
    with pytest.raises(flypi.ParamError, match="did not confirm"):
        drone.set_param("RTL_ALT", 2000)
    assert vehicle.param_sets_received == 3  # resent, because only the autopilot counts
