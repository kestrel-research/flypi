"""A tiny MAVLink vehicle emulator for tests.

It speaks real MAVLink over UDP loopback, so flypi is tested end to end through
pymavlink and real sockets, without needing ArduPilot or PX4 SITL installed.
It emulates just enough of an ArduCopter- or PX4-style multicopter to exercise
connecting, telemetry, mode changes, arming, takeoff, landing and goto.
"""

from __future__ import annotations

import contextlib
import math
import socket
import struct
import threading
import time
from typing import Any

from pymavlink import mavutil

mavlink = mavutil.mavlink

APM_MODES = {"STABILIZE": 0, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9}
PX4_AUTO = mavutil.PX4_CUSTOM_MAIN_MODE_AUTO
PX4_POSCTL = mavutil.PX4_CUSTOM_MAIN_MODE_POSCTL
PX4_SUB_TAKEOFF = mavutil.PX4_CUSTOM_SUB_MODE_AUTO_TAKEOFF
PX4_SUB_LOITER = mavutil.PX4_CUSTOM_SUB_MODE_AUTO_LOITER
PX4_SUB_LAND = mavutil.PX4_CUSTOM_SUB_MODE_AUTO_LAND
PX4_SUB_RTL = mavutil.PX4_CUSTOM_SUB_MODE_AUTO_RTL
HOME_LAT = -35.363261
HOME_LON = 149.16523
EARTH_RADIUS = 6378137.0


def free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def px4_custom_mode(main: int, sub: int = 0) -> int:
    return (main << 16) | (sub << 24)


class _UdpLink:
    """Fake vehicle's UDP link, on its own source port.

    Windows udpout binds to the destination port, so flypi and the fake vehicle would share it.
    """

    def __init__(self, port: int) -> None:
        self.port = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.port.bind(("127.0.0.1", 0))
        self.port.connect(("127.0.0.1", port))
        self.port.setblocking(False)
        self.mav = mavlink.MAVLink(self, srcSystem=1, srcComponent=1)

    def write(self, buf: bytes) -> None:
        with contextlib.suppress(OSError):
            self.port.send(buf)

    def recv_match(
        self, blocking: bool = False, type: str | None = None, timeout: float | None = None
    ) -> Any:
        while True:
            try:
                data = self.port.recv(65535)
            except (BlockingIOError, ConnectionResetError, ConnectionRefusedError):
                return None
            for msg in self.mav.parse_buffer(data) or []:
                if type is None or msg.get_type() == type:
                    return msg

    def close(self) -> None:
        self.port.close()


class FakeVehicle(threading.Thread):
    def __init__(
        self,
        port: int,
        *,
        autopilot: str = "ardupilot",
        prearm_ok: bool = True,
        gps_fix: int = 3,
        ack_commands: bool = True,
        extra_heartbeats: bool = False,
        rate_hz: float = 25.0,
        climb_rate: float = 10.0,
        descent_rate: float = 8.0,
        drop_acks: dict[int, int] | None = None,
        temp_rejects: dict[int, int] | None = None,
        in_progress: dict[int, float] | None = None,
        late_prearm: bool = False,
        gimbal_acks: bool = False,
        no_interval_ack: bool = False,
        refuse_interval: bool = False,
        ack_delay: float = 0.0,
        cruise_speed: float = 20.0,
        ignore_position_targets: bool = False,
        echo_frame: int = mavlink.MAV_FRAME_GLOBAL,
        drop_position_targets: int = 0,
        has_home: bool = True,
        params: dict[str, float] | None = None,
        drop_param_echoes: int = 0,
        param_limits: dict[str, tuple[float, float]] | None = None,
        stale_param_values: dict[str, tuple[float, str]] | None = None,
        foreign_param_values: dict[str, float] | None = None,
    ) -> None:
        super().__init__(daemon=True)
        self.port = port
        self.px4 = autopilot == "px4"
        self.prearm_ok = prearm_ok
        self.gps_fix = gps_fix
        self.ack_commands = ack_commands
        self.extra_heartbeats = extra_heartbeats
        self.period = 1.0 / rate_hz
        self.climb_rate = climb_rate
        self.descent_rate = descent_rate
        # Misbehaviour knobs, keyed by MAV_CMD id:
        self.drop_acks = dict(drop_acks or {})  # swallow the first N ACKs
        self.temp_rejects = dict(temp_rejects or {})  # answer TEMPORARILY_REJECTED N times
        self.in_progress = dict(in_progress or {})  # IN_PROGRESS for N s (inf = forever)
        self.late_prearm = late_prearm  # send FAILED before the PreArm text, like ArduPilot
        self.gimbal_acks = gimbal_acks  # a gimbal ACKs every command with FAILED first
        self.no_interval_ack = no_interval_ack
        self.refuse_interval = refuse_interval
        self.ack_delay = ack_delay  # send each ACK this many seconds late
        self.cruise_speed = cruise_speed  # horizontal m/s
        self.ignore_position_targets = ignore_position_targets  # drop them silently
        self.drop_position_targets = drop_position_targets  # lose the first N targets
        self.echo_frame = echo_frame  # frame of POSITION_TARGET_GLOBAL_INT replies
        self._delayed_acks: list[tuple[float, int, int]] = []
        self.confirmations: list[tuple[int, int]] = []
        self._pending: list[tuple[float, int, int]] = []  # (finish_at, command, result)
        self._delayed_text: list[tuple[float, str]] = []

        self.armed = False
        self.custom_mode = px4_custom_mode(PX4_POSCTL) if self.px4 else APM_MODES["STABILIZE"]
        self.has_home = has_home
        self.home_lat = HOME_LAT
        self.home_lon = HOME_LON
        self.home_amsl = 100.0
        self.rel_alt = 0.0
        self.target_alt: float | None = None
        self.lat = HOME_LAT
        self.lon = HOME_LON
        self.target_lat: float | None = None
        self.target_lon: float | None = None
        self.vel_north = 0.0
        self.vel_east = 0.0
        self.position_targets_received = 0
        self.params = dict(params or {})  # parameter table; unknown names get no answer
        self.drop_param_echoes = drop_param_echoes  # swallow the first N PARAM_VALUE answers
        self.param_limits = dict(param_limits or {})  # name -> (min, max): stored value is clamped
        # name -> (old value, "before" | "after"): a second GCS makes the vehicle
        # re-broadcast an old value just before or just after the real echo.
        self.stale_param_values = dict(stale_param_values or {})
        # name -> value: a gimbal (component 154) answers with a parameter of the same name.
        self.foreign_param_values = dict(foreign_param_values or {})
        self.param_sets_received = 0
        self.param_reads_received = 0
        self.heartbeats_enabled = True
        self.gcs_heartbeats_received = 0
        self.commands_received: list[int] = []

        self._halt = threading.Event()
        self.conn = _UdpLink(port)
        self._gcs = mavlink.MAVLink(self.conn, srcSystem=255, srcComponent=190)
        self._gimbal = mavlink.MAVLink(self.conn, srcSystem=1, srcComponent=154)

    # ------------------------------------------------------------ lifecycle

    def stop(self) -> None:
        self._halt.set()
        self.join(timeout=2)
        self.conn.close()

    def run(self) -> None:
        last = time.monotonic()
        while not self._halt.is_set():
            now = time.monotonic()
            self._physics(now - last)
            last = now
            try:
                self._send_telemetry()
                self._read_incoming()
                self._service_pending()
            except OSError:
                if self._halt.is_set():
                    break
            time.sleep(self.period)

    # -------------------------------------------------------------- helpers

    @property
    def mode_is_landing(self) -> bool:
        if self.px4:
            return self.custom_mode in (
                px4_custom_mode(PX4_AUTO, PX4_SUB_LAND),
                px4_custom_mode(PX4_AUTO, PX4_SUB_RTL),
            )
        return self.custom_mode in (APM_MODES["LAND"], APM_MODES["RTL"])

    def statustext(self, text: str) -> None:
        self.conn.mav.statustext_send(mavlink.MAV_SEVERITY_CRITICAL, text.encode())

    def send_distance_sensor(self, distance_cm: int = 125) -> None:
        self.conn.mav.distance_sensor_send(0, 10, 4000, distance_cm, 0, 0, 0, 255)

    def send_rc_channels(self, chan5_raw: int = 1800) -> None:
        self.conn.mav.rc_channels_send(
            0,
            8,
            1500,
            1500,
            1000,
            1500,
            chan5_raw,
            1500,
            1500,
            1500,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            255,
        )

    def send_home_position(
        self,
        lat: float | None = None,
        lon: float | None = None,
        alt_msl: float | None = None,
    ) -> None:
        if lat is not None:
            self.home_lat = lat
        if lon is not None:
            self.home_lon = lon
        if alt_msl is not None:
            self.home_amsl = alt_msl
        self.conn.mav.home_position_send(
            round(self.home_lat * 1e7),
            round(self.home_lon * 1e7),
            int(self.home_amsl * 1000),
            0.0,
            0.0,
            0.0,
            [1.0, 0.0, 0.0, 0.0],
            0.0,
            0.0,
            0.0,
        )

    def _ack(self, command: int, result: int) -> None:
        if self.ack_delay:
            self._delayed_acks.append((time.monotonic() + self.ack_delay, command, result))
        else:
            self.conn.mav.command_ack_send(command, result)

    def _service_pending(self) -> None:
        now = time.monotonic()
        for item in list(self._pending):
            finish_at, command, result = item
            if now >= finish_at:
                self._pending.remove(item)
                self._ack(command, result)
            else:
                self._ack(command, mavlink.MAV_RESULT_IN_PROGRESS)
        for item in list(self._delayed_acks):
            if now >= item[0]:
                self._delayed_acks.remove(item)
                self.conn.mav.command_ack_send(item[1], item[2])
        for item in list(self._delayed_text):
            if now >= item[0]:
                self._delayed_text.remove(item)
                self.statustext(item[1])

    def _physics(self, dt: float) -> None:
        if not self.armed:
            return
        if self.mode_is_landing:
            self.target_alt = None
            self.rel_alt = max(0.0, self.rel_alt - self.descent_rate * dt)
            if self.rel_alt == 0.0:
                self.armed = False
                self.statustext("Disarming motors")
            return
        if self.target_alt is not None:
            if self.rel_alt < self.target_alt:
                self.rel_alt = min(self.target_alt, self.rel_alt + self.climb_rate * dt)
            else:
                self.rel_alt = max(self.target_alt, self.rel_alt - self.descent_rate * dt)
            taking_off = self.custom_mode == px4_custom_mode(PX4_AUTO, PX4_SUB_TAKEOFF)
            if self.px4 and taking_off and self.rel_alt >= self.target_alt:
                self.custom_mode = px4_custom_mode(PX4_AUTO, PX4_SUB_LOITER)
        self.vel_north = self.vel_east = 0.0
        if self.target_lat is not None and self.target_lon is not None:
            north = math.radians(self.target_lat - self.lat) * EARTH_RADIUS
            east = (
                math.radians(self.target_lon - self.lon)
                * EARTH_RADIUS
                * math.cos(math.radians(self.lat))
            )
            dist = math.hypot(north, east)
            if dist > 1e-3:
                step = min(dist, self.cruise_speed * dt)
                self.lat += math.degrees(north / dist * step / EARTH_RADIUS)
                self.lon += math.degrees(
                    east / dist * step / (EARTH_RADIUS * math.cos(math.radians(self.lat)))
                )
                self.vel_north = north / dist * self.cruise_speed
                self.vel_east = east / dist * self.cruise_speed

    def _send_telemetry(self) -> None:
        mav = self.conn.mav
        if self.extra_heartbeats:
            # Noise that flypi must ignore: another GCS and a gimbal.
            self._gcs.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self._gimbal.heartbeat_send(
                mavlink.MAV_TYPE_GIMBAL, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
            )
        if self.heartbeats_enabled:
            base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if self.armed:
                base |= mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            mav.heartbeat_send(
                mavlink.MAV_TYPE_QUADROTOR,
                mavlink.MAV_AUTOPILOT_PX4 if self.px4 else mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base,
                self.custom_mode,
                mavlink.MAV_STATE_ACTIVE if self.armed else mavlink.MAV_STATE_STANDBY,
            )
        prearm = 0 if self.px4 else mavlink.MAV_SYS_STATUS_PREARM_CHECK
        health = prearm if self.prearm_ok else 0
        mav.sys_status_send(prearm, prearm, health, 500, 12600, 1050, 87, 0, 0, 0, 0, 0, 0)
        lat_i, lon_i = round(self.lat * 1e7), round(self.lon * 1e7)
        mav.gps_raw_int_send(0, self.gps_fix, lat_i, lon_i, 584000, 80, 120, 0, 0, 12)
        mav.global_position_int_send(
            0,
            lat_i,
            lon_i,
            int((self.home_amsl + self.rel_alt) * 1000),
            int(self.rel_alt * 1000),
            int(self.vel_north * 100),
            int(self.vel_east * 100),
            0,
            9000,
        )
        mav.attitude_send(0, 0.01, -0.02, 1.5708, 0, 0, 0)
        mav.vfr_hud_send(0.0, 0.0, 90, 30, self.home_amsl + self.rel_alt, 0.0)

    def _read_incoming(self) -> None:
        while True:
            msg = self.conn.recv_match(blocking=False)
            if msg is None:
                return
            mtype = msg.get_type()
            if mtype == "HEARTBEAT" and msg.type == mavlink.MAV_TYPE_GCS:
                self.gcs_heartbeats_received += 1
            elif mtype in ("COMMAND_LONG", "COMMAND_INT") and msg.target_system == 1:
                self._on_command(msg)
            elif mtype == "SET_POSITION_TARGET_GLOBAL_INT" and msg.target_system == 1:
                self._on_position_target(msg)
            elif mtype == "PARAM_REQUEST_READ" and msg.target_system == 1:
                self._on_param_read(msg)
            elif mtype == "PARAM_SET" and msg.target_system == 1:
                self._on_param_set(msg)

    @staticmethod
    def _param_name(raw: Any) -> str:
        if isinstance(raw, bytes):
            raw = raw.split(b"\0")[0].decode("ascii")
        return str(raw).split("\0")[0]

    def _send_param_value(self, name: str) -> None:
        foreign = self.foreign_param_values.get(name)
        if foreign is not None:
            self._param_value_from(self._gimbal, name, foreign)
        if self.drop_param_echoes > 0:
            self.drop_param_echoes -= 1
            return
        stale = self.stale_param_values.get(name)
        if stale is not None and stale[1] == "before":
            self._param_value_from(self.conn.mav, name, stale[0])
            time.sleep(0.05)  # far enough apart that a waiter sees the stale one first
        self._param_value_from(self.conn.mav, name, self.params[name])
        if stale is not None and stale[1] == "after":
            self._param_value_from(self.conn.mav, name, stale[0])

    def _param_value_from(self, mav: Any, name: str, value: float) -> None:
        mav.param_value_send(
            name.encode("ascii"),
            value,
            mavlink.MAV_PARAM_TYPE_REAL32,
            len(self.params),
            list(self.params).index(name),
        )

    def _on_param_read(self, msg) -> None:
        self.param_reads_received += 1
        name = self._param_name(msg.param_id)
        if msg.param_index != -1:
            names = list(self.params)
            if not 0 <= msg.param_index < len(names):
                return
            name = names[msg.param_index]
        if name in self.params:  # ArduPilot stays silent about unknown names
            self._send_param_value(name)

    def _on_param_set(self, msg) -> None:
        self.param_sets_received += 1
        name = self._param_name(msg.param_id)
        if name not in self.params:
            return
        value = float(msg.param_value)
        if name in self.param_limits:
            low, high = self.param_limits[name]
            value = min(max(value, low), high)
        self.params[name] = struct.unpack("<f", struct.pack("<f", value))[0]
        self._send_param_value(name)

    def _on_position_target(self, msg) -> None:
        self.position_targets_received += 1
        if self.px4 or self.ignore_position_targets:
            return
        if self.drop_position_targets > 0:
            self.drop_position_targets -= 1
            return
        # ArduCopter only takes position targets in GUIDED, armed.
        if not self.armed or self.custom_mode != APM_MODES["GUIDED"]:
            return
        assert msg.coordinate_frame == mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        self.target_lat = msg.lat_int / 1e7
        self.target_lon = msg.lon_int / 1e7
        self.target_alt = msg.alt

    def _send_position_target(self) -> None:
        alt = self.target_alt or 0.0
        if self.echo_frame in (mavlink.MAV_FRAME_GLOBAL, mavlink.MAV_FRAME_GLOBAL_INT):
            alt += self.home_amsl
        self.conn.mav.position_target_global_int_send(
            0,
            self.echo_frame,
            0,
            round((self.target_lat or 0.0) * 1e7),
            round((self.target_lon or 0.0) * 1e7),
            alt,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        )

    def _on_command(self, msg) -> None:
        cmd = msg.command
        self.commands_received.append(cmd)
        self.confirmations.append((cmd, getattr(msg, "confirmation", 0)))
        if self.gimbal_acks:
            self._gimbal.command_ack_send(cmd, mavlink.MAV_RESULT_FAILED)
        if cmd == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL and self.no_interval_ack:
            return
        if self.drop_acks.get(cmd, 0) > 0:
            self.drop_acks[cmd] -= 1
            return
        if self.temp_rejects.get(cmd, 0) > 0:
            self.temp_rejects[cmd] -= 1
            self._ack(cmd, mavlink.MAV_RESULT_TEMPORARILY_REJECTED)
            return
        if cmd in self.in_progress:
            if any(p[1] == cmd for p in self._pending):
                return  # already running: a resend must not restart it
            result = self._handle_command(msg)
            self._ack(cmd, mavlink.MAV_RESULT_IN_PROGRESS)
            self._pending.append((time.monotonic() + self.in_progress[cmd], cmd, result))
            return
        result = self._handle_command(msg)
        if self.ack_commands:
            self._ack(cmd, result)

    def _handle_command(self, msg) -> int:
        cmd = msg.command
        ok, failed = mavlink.MAV_RESULT_ACCEPTED, mavlink.MAV_RESULT_FAILED
        if cmd == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL:
            return mavlink.MAV_RESULT_UNSUPPORTED if self.refuse_interval else ok
        if cmd == mavlink.MAV_CMD_REQUEST_MESSAGE:
            if int(msg.param1) == mavlink.MAVLINK_MSG_ID_HOME_POSITION:
                if not self.has_home:
                    return failed
                self.send_home_position()
                return ok
            if int(msg.param1) != mavlink.MAVLINK_MSG_ID_POSITION_TARGET_GLOBAL_INT:
                return mavlink.MAV_RESULT_UNSUPPORTED
            # Like ArduCopter: only a GUIDED vehicle with a target can report it.
            if self.px4 or self.target_lat is None or self.custom_mode != APM_MODES["GUIDED"]:
                return failed
            self._send_position_target()
            return ok
        if cmd == mavlink.MAV_CMD_DO_CHANGE_SPEED:
            if self.px4 or msg.param2 <= 0:
                return failed
            self.cruise_speed = msg.param2
            return ok
        if cmd == mavlink.MAV_CMD_DO_REPOSITION:
            if not self.px4 or msg.get_type() != "COMMAND_INT" or not self.armed:
                return mavlink.MAV_RESULT_UNSUPPORTED if not self.px4 else failed
            assert msg.frame == mavlink.MAV_FRAME_GLOBAL
            if msg.param1 > 0:
                self.cruise_speed = msg.param1
            self.target_lat = msg.x / 1e7
            self.target_lon = msg.y / 1e7
            self.target_alt = msg.z - self.home_amsl
            self.custom_mode = px4_custom_mode(PX4_AUTO, PX4_SUB_LOITER)
            return ok
        if cmd == mavlink.MAV_CMD_DO_SET_MODE:
            if self.px4:
                self.custom_mode = px4_custom_mode(int(msg.param2), int(msg.param3))
                return ok
            if int(msg.param2) in APM_MODES.values():
                self.custom_mode = int(msg.param2)
                return ok
            return mavlink.MAV_RESULT_DENIED
        if cmd == mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            forced = int(msg.param2) == 21196
            if msg.param1 == 1:
                if not forced and not self.prearm_ok:
                    text = "PreArm: Battery below minimum arming voltage"
                    if self.late_prearm:
                        self._delayed_text.append((time.monotonic() + 0.2, text))
                    else:
                        self.statustext(text)
                    return failed
                if not forced and self.gps_fix < 3:
                    self.statustext("PreArm: Need 3D Fix")
                    return failed
                self.armed = True
                self.has_home = True
                self.send_home_position(self.lat, self.lon, self.home_amsl)
                return ok
            if self.rel_alt > 0.1 and not forced:
                return failed
            self.armed = False
            return ok
        if cmd == mavlink.MAV_CMD_NAV_TAKEOFF:
            if not self.armed:
                return failed
            if self.px4:
                self.target_alt = msg.param7 - self.home_amsl
                self.custom_mode = px4_custom_mode(PX4_AUTO, PX4_SUB_TAKEOFF)
                return ok
            if self.custom_mode != APM_MODES["GUIDED"]:
                return failed
            self.target_alt = msg.param7
            return ok
        return mavlink.MAV_RESULT_UNSUPPORTED
