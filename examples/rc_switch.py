"""Trigger an action when the pilot flips an RC switch. Never arms the vehicle.

python examples/rc_switch.py                    # SITL on udp:127.0.0.1:14550
python examples/rc_switch.py --channel 7 --threshold 1700

Why the queue? ``on_message()`` callbacks run on flypi's link thread, and
flypi commands (``set_mode()``, ``land()``, ...) cannot be called from inside
a callback: they raise ``RuntimeError``. So the callback below does the
minimum - read the channel value and put an event on a ``queue.Queue`` - and
the main thread waits on the queue and acts there.

Only the *change* is reported, not the level: holding the switch up fires
once, and it must come back down before it can fire again. The action is
harmless on purpose (print, then switch to LOITER without arming), so the
example is safe to run on the bench.

Test it with ArduPilot SITL: in MAVProxy, ``rc 7 2000`` moves channel 7 up
and ``rc 7 1000`` moves it back down.
"""

import argparse
import queue

import flypi


class SwitchWatcher:
    """Turn a stream of channel values into up/down edge events.

    ``update()`` returns ``True`` when the switch crosses above the
    threshold, ``False`` when it crosses back to or below it, and ``None``
    when nothing changed. The first value only sets the starting state, so
    starting the example with the switch already up does not fire.
    """

    def __init__(self, threshold: int) -> None:
        self.threshold = threshold
        self._is_up: bool | None = None

    def update(self, value: int) -> bool | None:
        is_up = value > self.threshold
        if self._is_up is None or is_up == self._is_up:
            self._is_up = is_up
            return None
        self._is_up = is_up
        return is_up


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "address",
        nargs="?",
        default=flypi.DEFAULT_ADDRESS,
        help=f"MAVLink connection string (default: {flypi.DEFAULT_ADDRESS})",
    )
    parser.add_argument("--channel", type=int, default=7, help="RC channel to watch (default: 7)")
    parser.add_argument(
        "--threshold",
        type=int,
        default=1700,
        help="microseconds above which the switch counts as up (default: 1700)",
    )
    args = parser.parse_args()
    if not 1 <= args.channel <= 18:
        parser.error("--channel must be between 1 and 18")
    if not 0 < args.threshold < 3000:
        parser.error("--threshold must be between 1 and 2999 microseconds")

    field = f"chan{args.channel}_raw"
    watcher = SwitchWatcher(args.threshold)
    events: queue.Queue[tuple[bool, int]] = queue.Queue()

    def on_rc_channels(msg: object) -> None:
        # Callback: read the value and queue the edge, nothing more.
        # No flypi command may be called from here.
        value = getattr(msg, field, 0)
        if not 800 <= value <= 2200:  # 0 or 65535 (UINT16_MAX): channel not reported or unused
            return
        edge = watcher.update(value)
        if edge is not None:
            events.put((edge, value))

    with flypi.connect(args.address) as drone:
        remove = drone.on_message("RC_CHANNELS", on_rc_channels)
        print(
            f"Connected: {drone}  (watching channel {args.channel}, "
            f"threshold {args.threshold} us; Ctrl+C to stop)"
        )
        try:
            while drone.is_connected:
                try:
                    # A timeout keeps Ctrl+C working on Windows and lets us notice a lost link.
                    is_up, value = events.get(timeout=0.5)
                except queue.Empty:
                    continue
                if is_up:
                    print(f"Switch up ({value} us): switching to LOITER")
                    try:
                        drone.set_mode("LOITER")
                    except flypi.FlypiError as exc:
                        print(f"  Could not switch to LOITER: {exc}")
                else:
                    print(f"Switch down ({value} us)")
            else:
                print("Connection to the vehicle lost.")
        except KeyboardInterrupt:
            pass
        finally:
            remove()

    print("Stopped.")


if __name__ == "__main__":
    main()
