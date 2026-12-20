from __future__ import annotations

import logging
import threading
import time

import pytest


def test_on_message_receives_custom_messages_and_remove_stops_delivery(fly):
    drone, vehicle = fly()
    received: list[int] = []
    got_first = threading.Event()

    def on_distance(msg):
        received.append(msg.current_distance)
        got_first.set()

    # Case-insensitive message name matching.
    remove = drone.on_message("distance_sensor", on_distance)
    vehicle.send_distance_sensor(245)
    assert got_first.wait(timeout=3.0)
    assert received == [245]

    # Removing stops further delivery and is safe to call repeatedly.
    remove()
    remove()
    vehicle.send_distance_sensor(310)
    time.sleep(0.2)
    assert received == [245]


def test_close_from_message_listener_closes_link(fly):
    drone, vehicle = fly()
    closed = threading.Event()

    def close_link(msg):
        drone.close()
        closed.set()

    drone.on_message("DISTANCE_SENSOR", close_link)
    vehicle.send_distance_sensor(245)
    assert closed.wait(timeout=3.0)
    drone._thread.join(timeout=1.0)
    assert not drone._thread.is_alive()
    assert drone._link.port.fileno() == -1


def test_on_message_wildcard_receives_all_vehicle_messages_and_ignores_other_systems(fly):
    drone, vehicle = fly(extra_heartbeats=True)
    types: set[str] = set()
    systems: set[int] = set()
    got_both = threading.Event()

    def on_any(msg):
        mtype = msg.get_type()
        types.add(mtype)
        systems.add(msg.get_srcSystem())
        if "HEARTBEAT" in types and "RC_CHANNELS" in types:
            got_both.set()

    remove = drone.on_message("*", on_any)
    try:
        vehicle.send_rc_channels(chan5_raw=1950)
        assert got_both.wait(timeout=3.0)
    finally:
        remove()

    assert "HEARTBEAT" in types
    assert "RC_CHANNELS" in types
    assert systems == {drone.target_system}


def test_on_message_same_callback_registered_twice_removes_independently(fly):
    drone, vehicle = fly()
    calls: list[int] = []
    done = threading.Event()

    def cb(msg):
        calls.append(msg.current_distance)
        if len(calls) >= 2:
            done.set()

    remove_first = drone.on_message("DISTANCE_SENSOR", cb)
    remove_second = drone.on_message("DISTANCE_SENSOR", cb)

    vehicle.send_distance_sensor(100)
    assert done.wait(timeout=3.0)
    assert calls == [100, 100]

    remove_first()
    done.clear()

    got_third = threading.Event()
    remove_probe = drone.on_message("DISTANCE_SENSOR", lambda _: got_third.set())
    vehicle.send_distance_sensor(200)
    assert got_third.wait(timeout=3.0)
    remove_probe()
    remove_second()

    assert calls == [100, 100, 200]


def test_raising_callback_is_logged_and_does_not_stop_link_or_heartbeats(fly, caplog):
    drone, vehicle = fly()
    after_boom: list[int] = []
    got_second = threading.Event()
    heartbeats_seen = threading.Event()
    heartbeat_count = 0

    def bad_listener(msg):
        raise RuntimeError("boom in listener")

    def good_listener(msg):
        after_boom.append(msg.current_distance)
        got_second.set()

    def count_heartbeats(msg):
        nonlocal heartbeat_count
        heartbeat_count += 1
        if heartbeat_count >= 3:
            heartbeats_seen.set()

    remove_bad = drone.on_message("DISTANCE_SENSOR", bad_listener)
    remove_good = drone.on_message("DISTANCE_SENSOR", good_listener)
    remove_hb = drone.on_message("HEARTBEAT", count_heartbeats)

    try:
        with caplog.at_level(logging.WARNING, logger="flypi"):
            vehicle.send_distance_sensor(420)
            assert got_second.wait(timeout=3.0)
            # Confirm heartbeats and link processing keep flowing after the exception.
            assert heartbeats_seen.wait(timeout=3.0)
            assert drone.is_connected
    finally:
        remove_bad()
        remove_good()
        remove_hb()

    assert after_boom == [420]
    assert any(
        "DISTANCE_SENSOR" in record.getMessage() and record.exc_info is not None
        for record in caplog.records
    )


def test_slow_callback_logs_warning(fly, caplog):
    drone, vehicle = fly()
    done = threading.Event()

    def slow_listener(msg):
        time.sleep(0.08)
        done.set()

    remove = drone.on_message("DISTANCE_SENSOR", slow_listener)
    try:
        with caplog.at_level(logging.WARNING, logger="flypi"):
            vehicle.send_distance_sensor(150)
            assert done.wait(timeout=3.0)
            # Give the link thread a moment to finish logging after done.set().
            time.sleep(0.05)
    finally:
        remove()

    assert any(
        "DISTANCE_SENSOR" in record.getMessage() and "ms" in record.getMessage()
        for record in caplog.records
    )


def test_on_message_thread_safe_add_and_remove_during_dispatch(fly):
    drone, _ = fly()
    self_removed_calls = 0
    self_removed_done = threading.Event()
    remove_holder: list = []

    def one_shot(msg):
        nonlocal self_removed_calls
        self_removed_calls += 1
        remove_holder[0]()
        self_removed_done.set()

    remove_holder.append(drone.on_message("HEARTBEAT", one_shot))
    assert self_removed_done.wait(timeout=3.0)
    time.sleep(0.2)
    assert self_removed_calls == 1

    # Concurrently churn listeners across threads while HEARTBEATs are arriving.
    errors: list[BaseException] = []

    def worker():
        try:
            for _ in range(50):
                rem = drone.on_message("HEARTBEAT", lambda _: None)
                time.sleep(0.002)
                rem()
        except BaseException as exc:  # pragma: no cover - defensive
            errors.append(exc)

    threads = [threading.Thread(target=worker) for _ in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=5.0)
    assert not errors
    assert drone.is_connected


def test_on_message_rejects_empty_msg_type(fly):
    drone, _ = fly()
    with pytest.raises(ValueError, match="msg_type"):
        drone.on_message("   ", lambda _: None)


def test_on_message_rejects_unknown_msg_type_with_suggestion(fly):
    drone, _ = fly()
    with pytest.raises(ValueError, match="RANGEFINDER"):
        drone.on_message("RANGEFNDER", lambda _: None)


def test_on_message_rejects_unknown_msg_type_without_suggestion(fly):
    drone, _ = fly()
    with pytest.raises(ValueError, match="Unknown MAVLink message 'BANANA'") as excinfo:
        drone.on_message("BANANA", lambda _: None)
    assert "Did you mean" not in str(excinfo.value)


def test_on_message_accepts_mavlink2_only_msg_type(fly):
    # ODOMETRY exists only in the MAVLink 2 dialect; real ArduPilot/PX4
    # vehicles send it, so it must not be rejected as unknown.
    drone, _ = fly()
    remove = drone.on_message("ODOMETRY", lambda _: None)
    remove()


def test_on_message_accepts_lowercase_and_wildcard(fly):
    drone, _ = fly()
    remove_lower = drone.on_message("rc_channels", lambda _: None)
    remove_wildcard = drone.on_message("*", lambda _: None)
    remove_lower()
    remove_wildcard()


def test_calling_commands_or_waits_from_callback_raises_runtime_error_without_deadlock(fly):
    drone, vehicle = fly()
    command_errors: list[Exception] = []
    wait_errors: list[Exception] = []
    done_cmd = threading.Event()
    done_wait = threading.Event()

    def on_distance_cmd(msg):
        try:
            drone.set_mode("LOITER")
        except Exception as exc:
            command_errors.append(exc)
        finally:
            done_cmd.set()

    def on_distance_wait(msg):
        try:
            drone.wait_until(lambda t: t.mode == "LOITER", timeout=1.0)
        except Exception as exc:
            wait_errors.append(exc)
        finally:
            done_wait.set()

    remove_cmd = drone.on_message("DISTANCE_SENSOR", on_distance_cmd)
    remove_wait = drone.on_message("DISTANCE_SENSOR", on_distance_wait)
    try:
        vehicle.send_distance_sensor(200)
        assert done_cmd.wait(timeout=2.0)
        assert done_wait.wait(timeout=2.0)
    finally:
        remove_cmd()
        remove_wait()

    assert len(command_errors) == 1
    assert isinstance(command_errors[0], RuntimeError)
    assert "on_message()" in str(command_errors[0])

    assert len(wait_errors) == 1
    assert isinstance(wait_errors[0], RuntimeError)
    assert "on_message()" in str(wait_errors[0])

    # Command was never transmitted to the vehicle and the link stays healthy.
    assert drone.mode == "STABILIZE"
    assert drone.is_connected
    drone.set_mode("LOITER")
    assert drone.mode == "LOITER"
