"""Print a read-only pre-flight check report. Safe to run: it never arms the vehicle.

python examples/preflight_check.py                    # SITL on udp:127.0.0.1:14550
python examples/preflight_check.py /dev/serial0       # Pi wired to a flight controller
"""

import sys

import flypi

ADDRESS = sys.argv[1] if len(sys.argv) > 1 else flypi.DEFAULT_ADDRESS

FAILSAFE_PARAMS = (
    ("FS_GCS_ENABLE", "ground-station failsafe disabled"),
    ("FS_THR_ENABLE", "radio failsafe disabled"),
    ("BATT_FS_LOW_ACT", "no action on low battery"),
)


def main() -> int:
    warnings = 0

    with flypi.connect(ADDRESS) as drone:
        drone.wait_ready()
        t = drone.telemetry
        pos, bat, gps = t.position, t.battery, t.gps

        print(f"Vehicle:  {drone.autopilot} / {drone.vehicle_type} / mode={t.mode or '?'}")
        print(f"Battery:  {bat.voltage} V ({bat.remaining}%)")
        print(f"GPS:      fix={gps.fix_type}, sats={gps.satellites}")

        home = drone.home
        if home is None:
            print("Home:     not set yet")
        else:
            dist = pos.distance_to(home.lat, home.lon)
            where = "position unknown" if dist is None else f"distance={dist:.1f} m"
            print(f"Home:     lat={home.lat} lon={home.lon} ({where})")

        print("Failsafes:")
        for name, reason in FAILSAFE_PARAMS:
            try:
                value = drone.get_param(name)
            except flypi.ParamError:
                print(f"  {name}: not available")
                continue

            if value == 0:
                print(f"  WARNING: {name}={value:g} ({reason})")
                warnings += 1
            else:
                print(f"  OK: {name}={value:g}")

    if warnings:
        print(f"\nPre-flight check finished with {warnings} warning(s).")
        return 1

    print("\nPre-flight check passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
