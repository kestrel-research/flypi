# Changelog

All notable changes to flypi are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and flypi uses
[Semantic Versioning](https://semver.org/).

## [Unreleased]

### Added
- `Drone.get_param(name)` and `Drone.set_param(name, value)`, and the `ParamError` exception.
  `set_param()` is confirmed: it waits for the vehicle to echo the stored value and sends again
  if the echo is lost. A rounded or refused value, or no answer, raises `ParamError`.
  Only the autopilot component's `PARAM_VALUE` counts, and stale echoes do not cause false errors.
  ArduPilot is fully supported; PX4 works for float parameters only.
- `Drone.on_message(msg_type, callback)`: registers a thread-safe listener for any MAVLink
  message from the vehicle (or `"*"` for all messages) and returns an idempotent `remove()`
  callable. Callback exceptions are caught and logged without stopping the link thread, and
  callbacks taking longer than 50 ms log a warning.
- `Drone.home` and `HomePosition`: exposes the vehicle's home (launch) position (`lat`, `lon`,
  `alt_msl`), requested via `MAV_CMD_REQUEST_MESSAGE` (`HOME_POSITION`) during `wait_ready()`
  and updated whenever a new `HOME_POSITION` message arrives.
- `Telemetry.to_dict()`: the snapshot as a nested, JSON-serialisable dict for logging or
  sending over a socket. Derived properties such as `gps.has_3d_fix` are not included.
- `Position.distance_to(lat, lon)`: horizontal distance in metres from a position to a point,
  or `None` if the position has no `lat`/`lon` yet. The haversine helper now lives in
  `flypi._geo` and is shared with `Drone.goto()`.
- `examples/log_telemetry.py`: logs telemetry to a CSV file (one row per interval,
  `--out`/`--rate` options) until Ctrl+C.
- `examples/rc_switch.py`: triggers an action from an RC switch via
  `on_message("RC_CHANNELS", ...)`; the callback only queues the switch edge
  and the main thread acts on it (`--channel`/`--threshold` options).

### Changed
- `Drone.on_message()` now rejects unknown MAVLink message names with a `ValueError`
  (suggesting the closest known name when there is one) instead of registering a listener
  that could never fire. `"*"` and known names, in any case, are still accepted.

### Fixed
- `Telemetry.to_dict()` now reports NaN and infinite readings as `None` so the result can be encoded as strict JSON.
- Status text whose length is an exact multiple of 50 characters is now published: its last
  chunk is a full chunk, so nothing marked the end and the text stayed buffered until its id
  was reused. Pending text is keyed per component, so a gimbal or companion computer message
  cannot end the autopilot's text, anything quiet for a second is published, and a rejected
  command publishes what is still arriving so the reason reaches the error message.
- Discard incomplete status text when a chunk is missing or a new message reuses its ID.
- Close the connection when a message listener calls `Drone.close()`.
- Take telemetry from the autopilot component only: a gimbal, camera or companion computer
  on the same system sends some of the same messages, and its values no longer replace the
  vehicle's in `telemetry` (`ATTITUDE`, `GLOBAL_POSITION_INT`, `VFR_HUD`, `SYS_STATUS`,
  `GPS_RAW_INT`, `POSITION_TARGET_GLOBAL_INT`, `HOME_POSITION` and `PARAM_VALUE`). The
  messages still reach `on_message()` listeners, and `STATUSTEXT` is still taken from every
  component.
- Windows: UDP `ConnectionResetError` no longer breaks `connect()` or the link thread.

## [0.2.0] - 2026-11-28

### Added
- `Drone.goto(lat, lon, altitude=None, *, groundspeed=None, wait=True, tolerance=1.0,
  timeout=120.0)`: fly to a global position (altitude above home) and wait until the
  vehicle is within `tolerance` metres.
  - ArduPilot: switches to `GUIDED`, sends `SET_POSITION_TARGET_GLOBAL_INT`, then
    confirms the target by reading it back with `MAV_CMD_REQUEST_MESSAGE`
    (`POSITION_TARGET_GLOBAL_INT`). Lost targets are resent; an ignored target raises
    `CommandRejected` with result `NOT_APPLIED` and an explanation.
  - PX4 (experimental): uses the acknowledged `MAV_CMD_DO_REPOSITION` (`COMMAND_INT`).
  - `groundspeed` is sent as `MAV_CMD_DO_CHANGE_SPEED` on ArduPilot (and stays in
    effect) or as the reposition speed on PX4.
  - Raises `FlightInterrupted` if the vehicle disarms or changes mode before arriving.
- `Drone.goto_relative(north=0, east=0, up=0, ...)`: fly a distance in metres from
  the current position.
- `CommandRejected` takes an optional keyword-only `detail`, appended to the message.
- `examples/goto.py`.

## [0.1.1] - 2026-11-26

Reliability release. No breaking changes: everything that worked in 0.1.0 works the
same way, and a few failure cases now raise clearer errors sooner.

### Added
- `flypi.FlightInterrupted` (a `FlypiError`): raised when the vehicle disarms during
  `takeoff()`, leaves `GUIDED` during an ArduPilot takeoff, or leaves `LAND`/`RTL`
  before landing. Before, these waited out the full timeout. It has a `.mode` attribute.
- `Drone.unconfirmed_streams`: telemetry streams the vehicle refused or did not confirm.
- Type checking with `mypy --strict` in CI.

### Fixed
- Commands answered `IN_PROGRESS` are no longer resent once the wait times out,
  because resending could restart them. They now wait for the final ACK, capped at 60 s.
- `MAV_RESULT_TEMPORARILY_REJECTED` is retried with a short back-off instead of
  failing at once.
- A `COMMAND_ACK` from another component on the same system (e.g. a gimbal), or one
  addressed to another ground station, is no longer taken as the autopilot's answer.
- Two threads sending the same command can no longer see each other's ACK.
- `CommandRejected` now includes `PreArm:`/`Arm:` reasons that arrive just *after* the
  rejection (ArduPilot queues them), plus recent pre-arm reasons from the last 60 s.
- Long STATUSTEXT messages split into MAVLink 2 chunks are reassembled.
- A message flypi cannot parse no longer kills the link thread. If the thread does
  stop, waits raise `ConnectionLost` saying so.
- Socket errors while sending are raised as `ConnectionLost`, not a bare `OSError`.
- Telemetry stream requests (`MAV_CMD_SET_MESSAGE_INTERVAL`) are now confirmed.
  Refusals are logged rather than ignored, and a vehicle that never answers them
  delays `connect()` by about 2 s at most.

### Changed
- `CommandTimeout`, `ConnectionLost` and `WaitTimeout` messages now say what to check
  and include the vehicle's recent messages.

## [0.1.0] - 2026-11-24

### Added
- `flypi.connect()` for UDP, TCP and serial MAVLink links. It waits for the
  autopilot heartbeat and ignores GCS, gimbal and camera heartbeats.
- `Drone` with a background link thread: live telemetry and a 1 Hz GCS heartbeat.
- Immutable `Telemetry` snapshots: position, velocity, attitude, battery, GPS,
  mode, armed state and heartbeat age.
- `wait_ready()`, `set_mode()`, `arm()`, `disarm()`, `takeoff()`, `land()`,
  `return_to_launch()` and `wait_until()`.
- Acknowledged commands with retries, and clear errors (`CommandRejected` includes
  the autopilot's own `PreArm:` messages).
- ArduPilot support, plus experimental PX4 support.

[0.2.0]: https://github.com/kestrel-research/flypi/compare/v0.1.1...v0.2.0
[0.1.1]: https://github.com/kestrel-research/flypi/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/kestrel-research/flypi/releases/tag/v0.1.0
