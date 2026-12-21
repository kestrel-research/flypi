"""Tests for the 0.1.1 reliability guarantees.

Each test pins down one way a real autopilot or link misbehaves, and checks
flypi turns it into either success or a clear, specific error - never a hang
or a silent failure.
"""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace

import pytest

import flypi
from flypi import drone as drone_module

ARM = drone_module.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
SET_MODE = drone_module.mavlink.MAV_CMD_DO_SET_MODE
INTERVAL = drone_module.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL


# --------------------------------------------------------------- confirmation


def test_lost_ack_is_retried_with_incrementing_confirmation(fly):
    drone, vehicle = fly(drop_acks={ARM: 1})
    drone.arm(timeout=1)
    assert drone.armed
    arm_confirmations = [c for cmd, c in vehicle.confirmations if cmd == ARM]
    assert arm_confirmations[:2] == [0, 1]


def test_temporarily_rejected_is_retried(fly):
    drone, vehicle = fly(temp_rejects={ARM: 1})
    drone.arm()
    assert drone.armed
    assert vehicle.commands_received.count(ARM) == 2


def test_temporarily_rejected_every_time_raises_rejected(fly):
    drone, _ = fly(temp_rejects={ARM: 99})
    with pytest.raises(flypi.CommandRejected) as excinfo:
        drone.arm()
    assert excinfo.value.result == "MAV_RESULT_TEMPORARILY_REJECTED"


def test_in_progress_waits_for_final_ack_without_resending(fly):
    # The command takes longer than the per-attempt ACK timeout (1 s).
    drone, vehicle = fly(in_progress={ARM: 1.5})
    drone.arm(timeout=1)
    assert drone.armed
    assert vehicle.commands_received.count(ARM) == 1


def test_command_stuck_in_progress_times_out_instead_of_hanging(fly, monkeypatch):
    monkeypatch.setattr(drone_module, "_PROGRESS_TIMEOUT", 1.0)
    drone, vehicle = fly(in_progress={ARM: float("inf")})
    start = time.monotonic()
    with pytest.raises(flypi.CommandTimeout, match="IN_PROGRESS"):
        drone.arm(timeout=0.5)
    assert time.monotonic() - start < 3
    assert vehicle.commands_received.count(ARM) == 1  # never resent


def test_timeout_message_says_what_to_check(fly):
    drone, _ = fly(ack_commands=False, no_interval_ack=True)
    with pytest.raises(flypi.CommandTimeout, match="two-way"):
        drone.arm(timeout=0.2)


def test_gimbal_ack_is_not_mistaken_for_the_autopilots(fly):
    drone, _ = fly(gimbal_acks=True, ack_delay=0.2)
    drone.arm()  # the gimbal says FAILED at once; the autopilot says ACCEPTED 0.2 s later
    assert drone.armed


def test_a_gimbal_attitude_does_not_replace_the_vehicle_attitude(fly):
    drone, _ = fly()
    drone.wait_ready(timeout=5)
    before = drone.telemetry.attitude.roll
    assert before is not None

    gimbal_attitude = SimpleNamespace(
        get_type=lambda: "ATTITUDE",
        get_srcSystem=lambda: 1,
        get_srcComponent=lambda: 154,
        roll=1.0,  # ~57 degrees
        pitch=0.0,
        yaw=0.0,
    )
    with drone._cond:
        drone._handle(gimbal_attitude)

    assert drone.telemetry.attitude.roll == before


def test_a_gimbal_position_does_not_replace_the_vehicle_position(fly):
    drone, _ = fly()
    drone.wait_ready(timeout=5)
    before = drone.telemetry.position.lat
    speed = drone.telemetry.velocity.north
    assert before is not None

    gimbal_position = SimpleNamespace(
        get_type=lambda: "GLOBAL_POSITION_INT",
        get_srcSystem=lambda: 1,
        get_srcComponent=lambda: 154,
        lat=-337_000_000,  # 33.7 degrees south
        lon=1_512_000_000,
        alt=50_000,
        relative_alt=10_000,
        hdg=0,
        vx=100,
        vy=100,
        vz=0,
    )
    with drone._cond:
        assert drone._handle(gimbal_position)

    assert drone.telemetry.position.lat == before
    assert drone.telemetry.velocity.north == speed


def test_a_gimbals_message_still_reaches_a_listener(fly):
    drone, _ = fly()
    drone.wait_ready(timeout=5)
    before = drone.telemetry.attitude.roll

    gimbal_attitude = SimpleNamespace(
        get_type=lambda: "ATTITUDE",
        get_srcSystem=lambda: 1,
        get_srcComponent=lambda: 154,
        roll=1.0,
        pitch=0.0,
        yaw=0.0,
    )
    with drone._cond:
        # True is what makes the link thread hand the message to the listeners.
        assert drone._handle(gimbal_attitude)

    assert drone.telemetry.attitude.roll == before


def test_ack_addressed_to_another_gcs_is_ignored(fly):
    drone, _ = fly()
    mine = SimpleNamespace(
        get_srcComponent=lambda: 1, target_system=drone._source_system, target_component=0
    )
    other = SimpleNamespace(get_srcComponent=lambda: 1, target_system=42, target_component=0)
    mavlink1 = SimpleNamespace(get_srcComponent=lambda: 1)
    assert drone._ack_is_for_us(mine)
    assert drone._ack_is_for_us(mavlink1)
    assert not drone._ack_is_for_us(other)


def test_concurrent_commands_from_two_threads(fly):
    drone, _ = fly()
    errors: list[BaseException] = []

    def worker(mode: str) -> None:
        try:
            for _ in range(3):
                # The other thread may change the mode first, so a wait can
                # time out; that is the expected outcome of this race.
                try:
                    drone.set_mode(mode)
                    drone.set_mode("STABILIZE")
                except flypi.WaitTimeout:
                    pass
        except BaseException as exc:  # pragma: no cover - reported below
            errors.append(exc)

    def reader() -> None:
        for _ in range(500):
            t = drone.telemetry
            assert t.position.lat is None or -90 <= t.position.lat <= 90

    threads = [
        threading.Thread(target=worker, args=("LOITER",)),
        threading.Thread(target=worker, args=("GUIDED",)),
        threading.Thread(target=reader),
    ]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=30)
    for t in threads:
        t.join(timeout=30)
    assert not any(t.is_alive() for t in threads), "a worker thread did not finish"
    assert not errors


def test_stream_requests_are_confirmed(fly):
    drone, vehicle = fly()
    assert vehicle.commands_received.count(INTERVAL) == len(drone_module._STREAM_RATES)
    assert drone.unconfirmed_streams == []


def test_refused_stream_requests_are_recorded_not_fatal(fly):
    drone, _ = fly(refuse_interval=True)
    assert "GLOBAL_POSITION_INT" in drone.unconfirmed_streams
    drone.wait_ready(timeout=5)  # still flyable on the default streams


def test_unanswered_stream_requests_do_not_stall_connect(make_vehicle):
    _, address = make_vehicle(no_interval_ack=True)
    start = time.monotonic()
    with flypi.connect(address, timeout=5) as drone:
        assert len(drone.unconfirmed_streams) == len(drone_module._STREAM_RATES)
    assert time.monotonic() - start < 4  # gives up after the first stream, not all five


# ---------------------------------------------------------------- clear errors


def test_prearm_reason_arriving_after_the_ack_is_included(fly):
    drone, _ = fly(prearm_ok=False, late_prearm=True)
    with pytest.raises(flypi.CommandRejected) as excinfo:
        drone.arm()
    assert "PreArm: Battery below minimum" in str(excinfo.value)
    assert excinfo.value.status_messages[0].startswith("PreArm:")


def test_older_prearm_reasons_are_attached_to_a_refused_arm(fly, monkeypatch):
    # ArduPilot repeats failing pre-arm checks about every 30 s while disarmed, so
    # the reason may have arrived well before the arm attempt.
    monkeypatch.setattr(drone_module, "_STATUS_WINDOW", 0.1)
    monkeypatch.setattr(drone_module, "_REJECT_GRACE", 0.1)
    drone, vehicle = fly()
    vehicle.statustext("PreArm: Compass not calibrated")
    drone.wait_until(lambda t: drone.status_messages, timeout=3)
    time.sleep(0.3)
    vehicle.prearm_ok = False
    vehicle.late_prearm = True  # its fresh reason arrives too late for the grace window
    with pytest.raises(flypi.CommandRejected, match="Compass not calibrated"):
        drone.arm()


def test_full_length_last_chunk_is_not_lost(fly):
    # A text whose length is a multiple of 50 ends on a full chunk, so the next
    # id from the same component is what shows that it is finished.
    drone, _ = fly()
    text = "A" * 100
    with drone._cond:
        drone._handle_statustext(SimpleNamespace(text=text[:50], id=7, chunk_seq=0))
        drone._handle_statustext(SimpleNamespace(text=text[50:], id=7, chunk_seq=1))
        assert drone.status_messages == []  # could still be continued
        drone._handle_statustext(SimpleNamespace(text="PreArm: GPS", id=8, chunk_seq=0))
        assert drone.status_messages == [text, "PreArm: GPS"]


def test_another_component_does_not_end_a_pending_text(fly):
    # A gimbal or companion computer sends STATUSTEXT with its own ids, which
    # must not cut the autopilot's text short.
    drone, _ = fly()
    text = "PreArm: " + "x" * 42

    def autopilot() -> int:
        return 1

    def gimbal() -> int:
        return 2

    with drone._cond:
        drone._handle_statustext(
            SimpleNamespace(text=text, id=7, chunk_seq=0, get_srcComponent=autopilot)
        )
        drone._handle_statustext(
            SimpleNamespace(text="gimbal ready", id=9, chunk_seq=0, get_srcComponent=gimbal)
        )
        assert drone.status_messages == ["gimbal ready"]
        drone._handle_statustext(
            SimpleNamespace(text=" check failed", id=7, chunk_seq=1, get_srcComponent=autopilot)
        )
        assert drone.status_messages == ["gimbal ready", text + " check failed"]


def test_full_length_last_chunk_is_published_after_a_quiet_period(fly, monkeypatch):
    # Nothing follows an exact-50 text, so the quiet period has to publish it.
    monkeypatch.setattr(drone_module, "_STATUSTEXT_QUIET", 0.05)
    drone, _ = fly()
    text = "PreArm: " + "x" * 42
    with drone._cond:
        drone._handle_statustext(SimpleNamespace(text=text, id=7, chunk_seq=0))
        assert drone.status_messages == []  # could still be continued
    time.sleep(0.1)
    assert drone.status_messages == [text]


def test_exact_hundred_char_prearm_reason_is_in_the_rejection(fly):
    # The reason arrives in two full chunks just before the arm is refused, so
    # the rejection has to publish it even though it is younger than the quiet
    # period, and it has to keep the time the last chunk arrived.
    drone, vehicle = fly()
    reason = "PreArm: " + "x" * 92
    assert len(reason) == 100
    with drone._cond:
        drone._handle_statustext(SimpleNamespace(text=reason[:50], id=7, chunk_seq=0))
        drone._handle_statustext(SimpleNamespace(text=reason[50:], id=7, chunk_seq=1))
        assert drone.status_messages == []
    vehicle.prearm_ok = False
    with pytest.raises(flypi.CommandRejected) as excinfo:
        drone.arm()
    assert reason in excinfo.value.status_messages


def test_chunked_statustext_is_reassembled(fly):
    drone, _ = fly()
    first = "PreArm: " + "x" * 42  # exactly one full 50-char chunk
    assert len(first) == 50
    with drone._cond:
        drone._handle_statustext(SimpleNamespace(text=first, id=7))
        assert drone.status_messages == []  # waiting for the rest
        drone._handle_statustext(SimpleNamespace(text=" check failed", id=7))
    assert drone.status_messages == [first + " check failed"]


def test_statustext_does_not_join_separate_messages_with_the_same_id(fly):
    drone, _ = fly()
    with drone._cond:
        drone._handle_statustext(SimpleNamespace(text="a" * 50, id=7, chunk_seq=0))
        drone._handle_statustext(SimpleNamespace(text="new message", id=7, chunk_seq=0))
    assert drone.status_messages == ["new message"]


def test_statustext_ignores_a_duplicate_chunk(fly):
    drone, _ = fly()
    parts = ["a" * 50, "b" * 50, "end"]
    with drone._cond:
        for seq in (0, 1, 1, 2):
            drone._handle_statustext(SimpleNamespace(text=parts[seq], id=7, chunk_seq=seq))
    assert drone.status_messages == ["".join(parts)]


def test_statustext_whose_first_chunk_was_lost_is_dropped(fly):
    drone, _ = fly()
    with drone._cond:
        # The first chunk never arrived, over a lossy link or because the
        # connection was made mid-text: a chunk_seq=1 with nothing pending is
        # not the start of a text, and must not raise on the way out.
        drone._handle_statustext(SimpleNamespace(text="b" * 50, id=7, chunk_seq=1))
        drone._handle_statustext(SimpleNamespace(text="end", id=7, chunk_seq=2))
    assert drone.status_messages == []


def test_statustext_does_not_log_a_message_with_a_missing_chunk(fly):
    drone, _ = fly()
    with drone._cond:
        drone._handle_statustext(SimpleNamespace(text="a" * 50, id=7, chunk_seq=0))
        drone._handle_statustext(SimpleNamespace(text="end", id=7, chunk_seq=2))
    assert drone.status_messages == []


# ---------------------------------------------------- lost links, no hanging


def test_link_thread_survives_a_malformed_message(fly, monkeypatch):
    drone, _ = fly()
    original = drone._handle
    calls = {"n": 0}

    def flaky(msg):
        calls["n"] += 1
        if calls["n"] == 3:
            raise RuntimeError("malformed message")
        original(msg)

    monkeypatch.setattr(drone, "_handle", flaky)
    time.sleep(0.5)
    assert drone._thread.is_alive()
    assert drone.is_connected
    drone.set_mode("LOITER")


def test_dead_link_thread_raises_connection_lost(fly):
    drone, _ = fly()
    with drone._cond:
        drone._thread_error = RuntimeError("boom")
    with pytest.raises(flypi.ConnectionLost, match="link thread stopped"):
        drone.wait_until(lambda t: False, timeout=5)


def test_connection_lost_during_command(fly):
    drone, vehicle = fly(connect_kwargs={"heartbeat_timeout": 0.5}, ack_commands=False)
    vehicle.heartbeats_enabled = False
    start = time.monotonic()
    with pytest.raises(flypi.ConnectionLost, match="No heartbeat"):
        drone.arm(timeout=5)
    assert time.monotonic() - start < 2


def test_connection_lost_during_takeoff(fly):
    drone, vehicle = fly(connect_kwargs={"heartbeat_timeout": 0.5}, climb_rate=0.5)
    drone.wait_ready(timeout=5)
    drone.arm()
    drone.takeoff(20, wait=False)
    vehicle.heartbeats_enabled = False
    with pytest.raises(flypi.ConnectionLost):
        drone.wait_until(lambda t: False, timeout=10)


# ------------------------------------------------------- interrupted flights


def test_failsafe_mode_change_interrupts_takeoff(fly):
    drone, vehicle = fly(climb_rate=1.0, descent_rate=0.5)
    drone.wait_ready(timeout=5)
    drone.arm()

    def failsafe() -> None:
        time.sleep(0.5)
        vehicle.custom_mode = 6  # RTL, as a battery failsafe would do
        vehicle.statustext("Battery 1 is low 10.2V used 0 mAh")

    threading.Thread(target=failsafe, daemon=True).start()
    with pytest.raises(flypi.FlightInterrupted, match="GUIDED to RTL") as excinfo:
        drone.takeoff(30, timeout=20)
    assert excinfo.value.mode == "RTL"
    assert "Battery 1 is low" in str(excinfo.value)


def test_disarm_during_takeoff_is_flight_interrupted(fly):
    drone, vehicle = fly(climb_rate=1.0)
    drone.wait_ready(timeout=5)
    drone.arm()
    threading.Timer(0.5, lambda: setattr(vehicle, "armed", False)).start()
    with pytest.raises(flypi.FlightInterrupted, match="disarmed during takeoff"):
        drone.takeoff(30, timeout=20)


def test_pilot_taking_over_during_landing_raises(fly):
    drone, vehicle = fly(descent_rate=1.0)
    drone.wait_ready(timeout=5)
    drone.arm()
    drone.takeoff(5, timeout=10)
    threading.Timer(0.5, lambda: setattr(vehicle, "custom_mode", 5)).start()  # LOITER
    with pytest.raises(flypi.FlightInterrupted, match="switched to LOITER"):
        drone.land(timeout=20)


def test_flight_interrupted_is_a_flypi_error():
    assert issubclass(flypi.FlightInterrupted, flypi.FlypiError)
