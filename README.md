# flypi

**Fly ArduPilot and PX4 drones from a Raspberry Pi with a few lines of Python.**
<p align="center">
  <img src="docs/flypi-demo.gif" alt="flypi demo: install, connect, take off, fly and land in ArduPilot SITL" width="760">
</p>

[![CI](https://github.com/kestrel-research/flypi/actions/workflows/ci.yml/badge.svg)](https://github.com/kestrel-research/flypi/actions/workflows/ci.yml)
[![PyPI](https://img.shields.io/pypi/v/flypi.svg)](https://pypi.org/project/flypi/)
[![Python](https://img.shields.io/pypi/pyversions/flypi.svg)](https://pypi.org/project/flypi/)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.1234567.svg)](https://doi.org/10.5281/zenodo.24578430)
📄 **Paper:** [flypi: Confirmed-Command Control of MAVLink Drones from Python Companion Computers, and Three Pitfalls Found by Fault Injection](https://doi.org/10.5281/zenodo.24578430)

flypi is a small, modern, high-level MAVLink library for companion computers.
It is built on [pymavlink](https://github.com/ArduPilot/pymavlink), has no other
dependencies, and installs cleanly on a Raspberry Pi.

```python
import flypi

with flypi.connect("udp:127.0.0.1:14550") as drone:
    drone.wait_ready()  # pre-arm checks pass + 3D GPS fix
    drone.arm()
    drone.takeoff(5)  # metres above home; waits until it gets there
    print(drone.telemetry.position)
    drone.land()  # waits until landed and disarmed
```

> **Status: alpha (v0.3.0).** The API may still change before 1.0.
> ArduPilot Copter is the primary target. PX4 support is experimental.

## Install

```bash
pip install flypi
```

Python 3.10 or newer. Works on Raspberry Pi OS (Bookworm and later), Linux, macOS and Windows.

## Connecting

`flypi.connect()` takes a [pymavlink connection string](https://mavlink.io/en/mavgen_python/#connection_string):

| Setup | Address |
|---|---|
| ArduPilot SITL via MAVProxy, or PX4 SITL | `"udp:127.0.0.1:14550"` (default) |
| ArduPilot SITL directly | `"tcp:127.0.0.1:5760"` |
| Pi UART (GPIO 14/15) wired to the flight controller | `"/dev/serial0"` with `baud=921600` (match your `SERIALx_BAUD`) |
| Flight controller over USB | `"/dev/ttyACM0"` |

```python
drone = flypi.connect("/dev/serial0", baud=921600, timeout=30)
```

flypi waits for the autopilot's heartbeat. It ignores heartbeats from ground
stations, gimbals and cameras. If nothing is heard within `timeout`, you get a
`flypi.ConnectionTimeout` that tells you what to check.

## Why flypi

- **Every command is confirmed.** flypi waits for the autopilot's `COMMAND_ACK`,
  retries when an ACK is lost, never resends a command the vehicle reports as
  `IN_PROGRESS`, and backs off on `TEMPORARILY_REJECTED`. A command that silently
  did nothing is a classic cause of crashes; with flypi it is always an exception.
- **Errors tell you why.** A refused arm includes the autopilot's own `PreArm:`
  reasons, even when they arrive after the refusal (ArduPilot often sends them a
  moment later).
- **No hanging.** If heartbeats stop, any wait or command raises
  `flypi.ConnectionLost` within `heartbeat_timeout` seconds (5 s by default).
- **Takeovers are noticed.** If a failsafe, the RC pilot or another ground station
  changes mode during `takeoff()` or `land()`, you get `flypi.FlightInterrupted`
  at once, not a timeout minutes later.
- **Light and easy to adopt.** Fully typed (checked with `mypy --strict`),
  thread-safe immutable telemetry snapshots, one dependency (pymavlink), and
  Apache-2.0 licensed. It fits on a Raspberry Pi and through a legal review.

## What you can do in v0.2

| Call | What it does |
|---|---|
| `drone.telemetry` | Immutable snapshot: `armed`, `mode`, `position`, `velocity`, `attitude`, `battery`, `gps`, `heartbeat_age` |
| `drone.home` | Vehicle's home position (`lat`, `lon`, `alt_msl`), or `None` until reported |
| `drone.wait_ready(require_gps=True)` | Wait until the vehicle is ready to arm |
| `drone.set_mode("LOITER")` | Change flight mode and confirm it |
| `drone.arm()` / `drone.disarm()` | Arm or disarm and confirm it |
| `drone.takeoff(altitude)` | Vertical takeoff to `altitude` metres above home |
| `drone.goto(lat, lon, altitude)` | Fly to a position (confirmed with the autopilot), wait until there |
| `drone.goto_relative(north=, east=, up=)` | Fly a distance in metres from where the vehicle is |
| `drone.land()` | Land at the current position, wait for disarm |
| `drone.return_to_launch()` | Switch to RTL |
| `drone.wait_until(cond, timeout)` | Wait for any telemetry condition |
| `drone.on_message(msg_type, cb)` | Listen for any MAVLink message (or `"*"` for all); returns `remove()` |
| `drone.status_messages` | Recent messages from the autopilot (e.g. `PreArm:` reasons) |
| `drone.available_modes` | Mode names this vehicle accepts |

Every command checks the vehicle's acknowledgement. When the autopilot refuses
something, flypi raises an error that includes the autopilot's own explanation:

```text
flypi.errors.CommandRejected: MAV_CMD_COMPONENT_ARM_DISARM was rejected by the
vehicle (MAV_RESULT_FAILED). Recent vehicle messages: PreArm: Need 3D Fix
```

All errors inherit from `flypi.FlypiError`:

| Error | Meaning |
|---|---|
| `ConnectionTimeout` | No autopilot heartbeat while connecting |
| `ConnectionLost` | Heartbeats stopped while flypi was waiting on the vehicle |
| `CommandRejected` | The autopilot refused a command (`.result`, `.status_messages`) |
| `CommandTimeout` | The autopilot never acknowledged a command, even after retries |
| `FlightInterrupted` | A failsafe, the pilot or another GCS took over mid-manoeuvre (`.mode`) |
| `WaitTimeout` | A condition was not reached in time |
| `ModeError` | That mode name does not exist on this vehicle |
| `NotArmedError` | The action needs the vehicle to be armed |

```python
try:
    drone.takeoff(10)
except flypi.FlightInterrupted as e:
    print(f"Something else took over (now in {e.mode}): {e}")
except flypi.ConnectionLost:
    print("Link lost; the autopilot's own failsafe is now in charge")
```

### Telemetry example

```python
t = drone.telemetry
print(t.mode, t.armed)
print(f"{t.position.lat:.6f}, {t.position.lon:.6f} @ {t.position.alt_rel:.1f} m")
print(f"Battery {t.battery.voltage:.1f} V ({t.battery.remaining}%)")
print(f"GPS fix {t.gps.fix_type}, {t.gps.satellites} satellites")
```

Values the vehicle has not reported yet are `None`.

`drone.home` exposes the vehicle's home (launch) position (`lat`, `lon`, `alt_msl`), or `None` until reported (it is requested automatically during `wait_ready()` and updated whenever a new `HOME_POSITION` arrives):

```python
home = drone.home
if home and drone.telemetry.position.distance_to(home.lat, home.lon) > 50:
    drone.return_to_launch()
```

To log or send a snapshot, `t.to_dict()` returns a nested dict that `json.dumps` accepts.

To keep a copy of a flight for later, `examples/log_telemetry.py` connects (it never arms the vehicle) and writes one CSV row per interval to `flight.csv` until Ctrl+C.

To check vehicle status and ArduPilot failsafe parameters before flying without arming, run `examples/preflight_check.py`.

### Custom MAVLink messages

To read MAVLink messages that flypi does not parse into `Telemetry` (such as
`RANGEFINDER`, `DISTANCE_SENSOR`, `RC_CHANNELS`, or `BATTERY_STATUS`), register
a listener with `drone.on_message()`. Pass `"*"` to receive every message from
the vehicle:

```python
def on_rangefinder(msg):
    print(f"Range: {msg.distance:.2f} m")


remove = drone.on_message("RANGEFINDER", on_rangefinder)
...
remove()  # stop listening
```

Callbacks run on flypi's link thread, so keep them short (a slow callback
delays telemetry and heartbeats and logs a warning above 50 ms; exceptions are
caught and logged). Do not call flypi commands or waits (such as `set_mode()`,
`land()`, or `wait_until()`) from inside a callback — they raise `RuntimeError`
immediately instead of deadlocking the link; set a flag or push to a queue and
act on it from your main thread. Calling `drone.close()` from inside a callback
is safe, though. On ArduPilot, `connect()` requests
`MAV_DATA_STREAM_ALL` at 4 Hz so messages like `RC_CHANNELS` and `RANGEFINDER`
usually arrive automatically; on PX4, or for messages outside the standard
streams, a listener only fires if the vehicle is already streaming that
message.

`examples/rc_switch.py` shows the pattern end to end: the callback only reads
an RC channel and queues the switch edge, and the main thread acts on it
(switching to LOITER, without arming).

### Going somewhere

```python
drone.takeoff(10)
drone.goto(-35.36290, 149.16550, 15)  # lat, lon, metres above home
drone.goto_relative(north=20, east=-10)  # 20 m north, 10 m west
drone.goto(-35.36326, 149.16523, groundspeed=3)  # slower; altitude unchanged
```

`goto()` blocks until the vehicle is within `tolerance` metres (default 1 m) of
the target. Pass `wait=False` to return straight away.

MAVLink has no acknowledgement for position targets, so most libraries just
send one and hope. flypi confirms it:

* **ArduPilot**: flypi switches to `GUIDED`, sends the target, then asks the
  autopilot to report the target it is flying to. A lost target is resent; one
  the autopilot ignored raises `CommandRejected` (result `NOT_APPLIED`) within a
  few seconds, instead of the script waiting out its timeout.
* **PX4** (experimental): flypi uses `MAV_CMD_DO_REPOSITION`, which PX4
  acknowledges, and the vehicle flies it in Hold (`LOITER`).

If a failsafe, the RC pilot or another ground station changes mode on the way,
`goto()` raises `FlightInterrupted`.

### Parameters

```python
if drone.get_param("FS_GCS_ENABLE") == 0:
    print("The GCS failsafe is off")
drone.set_param("RTL_ALT", 2000)  # cm on ArduCopter; waits for the vehicle to confirm
```

`get_param()` returns the value as a float. `set_param()` is confirmed like the
other commands: the vehicle answers a write with the value it stored, flypi
compares it with what you sent, and sends again if the answer was lost. If the
vehicle rounded or refused the value, or never answered, both raise
`ParamError` (its `actual` attribute holds the last value the vehicle reported).
MAVLink carries parameters as 32-bit floats, so whole numbers above 2**24
(16,777,216) lose precision. Only the autopilot's answers count: parameters of a
gimbal or camera on the same vehicle are ignored, and a stale answer another
ground station triggered does not make a successful write fail.
ArduPilot stays silent about names it does not have, so a typo also ends in
`ParamError` after about three seconds.

MAVLink carries every parameter as a float. ArduPilot casts integer parameters,
so reading and writing them works. PX4 stores integer parameters byte-wise, so
only its float parameters work for now.

## Coming from DroneKit

DroneKit-Python fails to import on Python 3.10 and newer (it uses
`collections.MutableMapping`, which Python 3.10 removed), and current Raspberry Pi
OS releases ship newer Pythons than that. flypi is a small, typed replacement for
the most common DroneKit flight scripts:

| DroneKit | flypi |
|---|---|
| `connect(addr, wait_ready=True)` | `flypi.connect(addr)`, then `drone.wait_ready()` |
| `vehicle.mode = VehicleMode("GUIDED")` + polling | `drone.set_mode("GUIDED")` (confirmed) |
| `vehicle.armed = True` + `while not vehicle.armed` | `drone.arm()` (confirmed, with `PreArm:` reasons on failure) |
| `vehicle.is_armable` | `drone.is_armable` |
| `vehicle.simple_takeoff(alt)` + altitude loop | `drone.takeoff(alt)` (waits until it gets there) |
| `vehicle.simple_goto(LocationGlobalRelative(lat, lon, alt))` + distance loop | `drone.goto(lat, lon, alt)` (confirmed, waits until it gets there) |
| `simple_goto(..., groundspeed=5)` | `drone.goto(..., groundspeed=5)` |
| `get_distance_metres(a, b)` helper | `drone.telemetry.position.distance_to(lat, lon)` |
| `get_location_metres(...)` helper + `simple_goto` | `drone.goto_relative(north=..., east=...)` |
| `vehicle.location.global_relative_frame.alt` | `drone.telemetry.position.alt_rel` |
| `vehicle.battery`, `vehicle.gps_0` | `drone.telemetry.battery`, `drone.telemetry.gps` |
| `vehicle.attitude` (radians) | `drone.telemetry.attitude` (**degrees**) |
| `add_attribute_listener` / polling loops | `drone.wait_until(condition, timeout)` |
| `@vehicle.on_message("NAME")` | `remove = drone.on_message("NAME", callback)` |
| `vehicle.parameters["NAME"]` | `drone.get_param("NAME")` |
| `vehicle.parameters["NAME"] = value` | `drone.set_param("NAME", value)` (confirmed) |
| `vehicle.close()` | `drone.close()` or `with flypi.connect(...) as drone:` |

Not in flypi yet: velocity control and missions (see the roadmap).

## Try it in simulation first

Always test in software-in-the-loop (SITL) simulation before flying real hardware.

**ArduPilot SITL** (see the [ArduPilot SITL docs](https://ardupilot.org/dev/docs/setting-up-sitl-on-linux.html)):

```bash
sim_vehicle.py -v ArduCopter --console --map
# in another terminal
python examples/first_flight.py
```

**PX4 SITL** (see the [PX4 simulation docs](https://docs.px4.io/main/en/simulation/)):

```bash
make px4_sitl gz_x500
python examples/first_flight.py
```

## How it works

Each connection runs one background thread. The thread reads every MAVLink
message from the vehicle to keep telemetry current, and sends a 1 Hz
ground-station heartbeat so the autopilot knows a controller is attached. Your
code calls ordinary blocking methods. No `asyncio` is needed.

flypi asks the vehicle for the telemetry streams it needs and confirms each
request. Streams the vehicle refused or did not confirm are listed in
`drone.unconfirmed_streams` (and logged); flypi keeps working with whatever the
vehicle sends by default.

Because flypi heartbeats as a ground station, an autopilot with a GCS failsafe
enabled (`FS_GCS_ENABLE` on ArduPilot) will treat your script stopping
mid-flight as a lost ground station and run its failsafe action. That is
usually what you want on a companion computer.

## Safety

Drones can seriously injure people and damage property. Test in SITL first, then
with propellers removed. Fly only where it is safe and legal, follow your local
aviation rules, and always keep a manual RC override ready. flypi is provided
"as is", without warranty. See the [LICENSE](LICENSE).

## Development

```bash
git clone https://github.com/kestrel-research/flypi
cd flypi
pip install -e ".[dev]"
pytest
ruff check .
mypy
```

The test suite runs flypi end to end over real UDP sockets against a small
MAVLink vehicle emulator (`tests/fake_vehicle.py`), so it needs no simulator.

## Roadmap

- Velocity control in GUIDED/OFFBOARD
- Missions: upload, start, monitor
- Camera capture helpers for the Raspberry Pi camera
- A companion research library (simulation, RL and navigation) built on flypi

## License

Apache-2.0 © Kestrel Research contributors. Part of
[Kestrel Research](https://github.com/kestrel-research).
