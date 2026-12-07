#!/usr/bin/env python3
"""Tank drive: (left %, right %) -> the drive motors, plus a CLI to check them.

Two interchangeable drives with the same set()/stop()/close() interface,
picked by open_drive() from the shared flags:

  (default)    `ESP32Drive` (esp32.py): the ESP32-S3 motor controller on the
               Pi's USB, which drives the four motors on two MDD10A boards.
  --dry-run    `DryRunDrive`: only prints, so chase.py runs on a laptop with
               no hardware (and no pyserial).

Before running anything autonomous, check directions with the wheels off the
ground -- "forward" must roll every wheel forward, "turn" must spin right:

    python drive.py forward 30 --seconds 1
    python drive.py turn 30 --seconds 1
    python drive.py forward 30 --invert-right   # flip one side
    python drive.py forward 5 --min-duty 20     # open-loop floor: 5% -> 24% duty
    python drive.py stop        # send one stop frame
"""

from __future__ import annotations

import argparse
import signal
import sys
import time

from esp32 import min_duty_pct, motor_list, watchdog_seconds


class DryRunDrive:
    """Prints wheel commands instead of sending them. Same interface as ESP32Drive."""

    def __init__(self) -> None:
        self._last: tuple[float, float] | None = None

    def set(self, left_pct: float, right_pct: float) -> None:
        cmd = (round(left_pct, 1), round(right_pct, 1))
        if cmd != self._last:
            print(f"[dry-run] L={cmd[0]:+6.1f}%  R={cmd[1]:+6.1f}%")
            self._last = cmd

    def stop(self) -> None:
        self.set(0.0, 0.0)

    def close(self) -> None:
        self.stop()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def exit_on_sigterm() -> None:
    """Make SIGTERM (`kill`, systemd stop) raise SystemExit, so `with` blocks and
    atexit handlers run and the motors stop. Call from a script's main thread."""
    signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(128 + signum))


def add_drive_args(parser: argparse.ArgumentParser) -> None:
    """Drive flags shared by drive.py and chase.py."""
    esp = parser.add_argument_group("drive (ESP32-S3 motor controller over USB)")
    esp.add_argument("--dry-run", action="store_true",
                     help="print wheel commands instead of driving any motors")
    esp.add_argument("--port", metavar="DEV",
                     help="the ESP32's USB serial device (default: auto-detect USB ID 303A:1001)")
    esp.add_argument("--left-motors", type=motor_list, default=(1, 2), metavar="M,M",
                     help="ESP32 motor numbers on the left side (default: 1,2 = MDD10A board 1)")
    esp.add_argument("--right-motors", type=motor_list, default=(3, 4), metavar="M,M",
                     help="ESP32 motor numbers on the right side (default: 3,4 = MDD10A board 2)")
    esp.add_argument("--invert-left", action="store_true", help="reverse the left side")
    esp.add_argument("--invert-right", action="store_true", help="reverse the right side")
    esp.add_argument("--min-duty", type=min_duty_pct, default=0.0, metavar="PCT",
                     help="duty %% for the smallest nonzero command; 1..100%% maps onto "
                          "min-duty..100%% so slow moves don't stall on friction (default: 0)")
    esp.add_argument("--watchdog-s", type=watchdog_seconds, default=1.0,
                     help="stop the motors if no drive command arrives for this long (default: 1.0)")


def open_drive(args: argparse.Namespace):
    """Build the drive the flags ask for: DryRunDrive or ESP32Drive."""
    if args.dry_run:
        return DryRunDrive()
    from esp32 import ESP32Error, open_esp32
    try:
        return open_esp32(args)
    except (ESP32Error, ValueError) as exc:
        raise SystemExit(str(exc)) from None


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("action", choices=("forward", "turn", "stop"),
                    help="forward: both sides +pct; turn: spin right in place (left +pct, "
                         "right -pct); stop: just stop the motors")
    ap.add_argument("pct", type=float, nargs="?", help="speed in percent; negative reverses")
    ap.add_argument("--seconds", type=float, default=1.0)
    add_drive_args(ap)
    args = ap.parse_args()
    if args.action != "stop" and args.pct is None:
        ap.error(f"{args.action} needs a speed, e.g. `{args.action} 30`")

    exit_on_sigterm()
    with open_drive(args) as drive:
        if args.action == "stop":
            print("Motors stopped.")  # opening sends a stop frame, so does close()
            return
        left, right = (args.pct, args.pct) if args.action == "forward" else (args.pct, -args.pct)
        # Keep re-sending: the drive's watchdog stops motors that stop hearing from us.
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            drive.set(left, right)
            time.sleep(0.1)


if __name__ == "__main__":
    main()
