"""Log telemetry to a CSV file until Ctrl+C. Safe to run: it never arms the vehicle.

python examples/log_telemetry.py                    # SITL on udp:127.0.0.1:14550
python examples/log_telemetry.py /dev/serial0       # Pi wired to a flight controller

One row is written every interval (twice a second by default) and the file is
flushed after each row, so you can read the log while it runs. Values the
vehicle has not reported yet are written as empty cells.

    python examples/log_telemetry.py --out flight.csv --rate 5
"""

import argparse
import csv
import datetime
import math
import sys
import time

import flypi

COLUMNS = [
    "timestamp",
    "mode",
    "armed",
    "lat",
    "lon",
    "alt_rel",
    "groundspeed",
    "roll",
    "pitch",
    "yaw",
    "battery_voltage",
    "battery_remaining",
    "gps_fix_type",
    "satellites",
]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "address",
        nargs="?",
        default=flypi.DEFAULT_ADDRESS,
        help=f"MAVLink connection string (default: {flypi.DEFAULT_ADDRESS})",
    )
    parser.add_argument(
        "--out", default="flight.csv", help="CSV file to write (default: flight.csv)"
    )
    parser.add_argument("--rate", type=float, default=2, help="rows per second (default: 2)")
    args = parser.parse_args()
    if not (math.isfinite(args.rate) and args.rate > 0):
        parser.error("--rate must be a finite number greater than 0")

    interval = 1.0 / args.rate
    # Connect before opening the file, so a failed connection does not
    # truncate an existing log.
    with (
        flypi.connect(args.address) as drone,
        open(args.out, "w", newline="", encoding="utf-8") as f,
    ):
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        print(f"Connected: {drone}  (Ctrl+C to stop)")
        print(f"Logging to {args.out} at {args.rate:g} rows/s")

        next_row = time.monotonic()
        was_connected = True
        try:
            while True:
                if drone.is_connected:
                    if not was_connected:
                        print("Link restored; telemetry is live again.", file=sys.stderr)
                    was_connected = True
                elif was_connected:
                    print(
                        "Warning: link lost; rows may repeat stale telemetry until it returns.",
                        file=sys.stderr,
                    )
                    was_connected = False

                t = drone.telemetry
                timestamp = datetime.datetime.now().astimezone().isoformat(timespec="milliseconds")
                # csv.writer writes None as an empty cell.
                writer.writerow(
                    [
                        timestamp,
                        t.mode,
                        t.armed,
                        t.position.lat,
                        t.position.lon,
                        t.position.alt_rel,
                        t.velocity.groundspeed,
                        t.attitude.roll,
                        t.attitude.pitch,
                        t.attitude.yaw,
                        t.battery.voltage,
                        t.battery.remaining,
                        t.gps.fix_type,
                        t.gps.satellites,
                    ]
                )
                f.flush()

                # Skip missed slots instead of bursting to catch up.
                next_row = max(next_row + interval, time.monotonic())
                time.sleep(max(0.0, next_row - time.monotonic()))
        except KeyboardInterrupt:
            pass

    print(f"Stopped; {args.out} is ready to open in a spreadsheet.")


if __name__ == "__main__":
    main()
