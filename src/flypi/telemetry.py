"""Telemetry snapshots.

``Drone.telemetry`` returns a :class:`Telemetry` object: an immutable snapshot
of the latest values received from the vehicle. Values the vehicle has not
reported yet are ``None``.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any

from ._geo import distance_m


@dataclass(frozen=True)
class Position:
    """Global position.

    Attributes:
        lat: Latitude in degrees.
        lon: Longitude in degrees.
        alt_msl: Altitude above mean sea level, in metres.
        alt_rel: Altitude above the home position, in metres.
        heading: Heading in degrees (0-360, 0 = north).
    """

    lat: float | None = None
    lon: float | None = None
    alt_msl: float | None = None
    alt_rel: float | None = None
    heading: float | None = None

    def distance_to(self, lat: float, lon: float) -> float | None:
        """Horizontal distance in metres from this position to ``lat``, ``lon``.

        Returns ``None`` if this position has no ``lat``/``lon`` yet.

        Example:
            >>> drone.telemetry.position.distance_to(-35.3629, 149.1655)  # doctest: +SKIP
            12.4
        """
        if self.lat is None or self.lon is None:
            return None
        return distance_m(self.lat, self.lon, lat, lon)


@dataclass(frozen=True)
class HomePosition:
    """The vehicle's home (launch) position, reported via ``HOME_POSITION``.

    Attributes:
        lat: Latitude in degrees.
        lon: Longitude in degrees.
        alt_msl: Altitude above mean sea level, in metres.
    """

    lat: float
    lon: float
    alt_msl: float

    def distance_to(self, lat: float, lon: float) -> float:
        """Horizontal distance in metres from home to ``lat``, ``lon``."""
        return distance_m(self.lat, self.lon, lat, lon)


@dataclass(frozen=True)
class Velocity:
    """Velocity in the local North-East-Down frame, in m/s.

    Attributes:
        north: Speed north, in m/s (GLOBAL_POSITION_INT).
        east: Speed east, in m/s (GLOBAL_POSITION_INT).
        down: Speed down, in m/s (GLOBAL_POSITION_INT). Positive means descending.
        groundspeed: Horizontal speed over the ground, in m/s (VFR_HUD).
        airspeed: Airspeed, in m/s (VFR_HUD).
        climb_rate: Climb rate, in m/s (VFR_HUD). Positive means climbing, the opposite
            sign to ``down``.
    """

    north: float | None = None
    east: float | None = None
    down: float | None = None
    groundspeed: float | None = None
    airspeed: float | None = None
    climb_rate: float | None = None


@dataclass(frozen=True)
class Attitude:
    """Vehicle attitude in degrees.

    Attributes:
        roll: Roll in degrees. Positive means the right wing is down.
        pitch: Pitch in degrees. Positive means the nose is up.
        yaw: Heading of the nose in degrees, 0 to 360, 0 = north. The autopilot sends
            it in radians between -pi and pi; it is wrapped to 0 to 360.
    """

    roll: float | None = None
    pitch: float | None = None
    yaw: float | None = None


@dataclass(frozen=True)
class Battery:
    """Main battery state.

    Attributes:
        voltage: Battery voltage in volts.
        current: Battery current in amps.
        remaining: Estimated remaining charge in percent (0-100).
    """

    voltage: float | None = None
    current: float | None = None
    remaining: int | None = None


@dataclass(frozen=True)
class GPS:
    """GPS receiver state.

    Attributes:
        fix_type: 0-1 = no fix, 2 = 2D, 3 = 3D, 4+ = DGPS/RTK.
        satellites: Number of visible satellites.
        hdop: Horizontal dilution of precision (lower is better).
    """

    fix_type: int | None = None
    satellites: int | None = None
    hdop: float | None = None

    @property
    def has_3d_fix(self) -> bool:
        return self.fix_type is not None and self.fix_type >= 3


def _json_dict(fields: list[tuple[str, Any]]) -> dict[str, Any]:
    return {
        key: None if isinstance(value, float) and not math.isfinite(value) else value
        for key, value in fields
    }


@dataclass(frozen=True)
class Telemetry:
    """A snapshot of everything flypi knows about the vehicle."""

    armed: bool = False
    mode: str | None = None
    autopilot: str = "Unknown"
    vehicle_type: str = "Unknown"
    system_status: str | None = None
    heartbeat_age: float | None = None
    position: Position = field(default_factory=Position)
    velocity: Velocity = field(default_factory=Velocity)
    attitude: Attitude = field(default_factory=Attitude)
    battery: Battery = field(default_factory=Battery)
    gps: GPS = field(default_factory=GPS)

    def to_dict(self) -> dict[str, Any]:
        """Return the snapshot as a nested dict that ``json.dumps`` can serialise.

        Keys are the field names of ``Telemetry`` and of ``position``, ``velocity``,
        ``attitude``, ``battery`` and ``gps``. Values the vehicle has not reported yet
        are ``None``, as are NaN and positive or negative infinity. Derived properties
        such as ``gps.has_3d_fix`` are not included.

        Example:
            >>> json.dumps(drone.telemetry.to_dict())  # doctest: +SKIP
            '{"armed": false, "mode": "STABILIZE", ...}'
        """
        return asdict(self, dict_factory=_json_dict)
