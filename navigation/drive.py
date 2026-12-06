#!/usr/bin/env python3
"""Tank drive: (left %, right %) -> the drive motors, plus a CLI to check them.

Two interchangeable drives with the same set()/stop()/close() interface,
picked by open_drive() from the shared flags:

  (default)    `MDD10ADrive` (mdd10a.py): two Cytron MDD10A boards, one per
               side, on the Pi's PWM + DIR GPIO pins.
  --dry-run    `DryRunDrive`: only prints, so chase.py runs on a laptop with
               no hardware (and no gpiozero).

Before running anything autonomous, check directions with the wheels off the
ground -- "forward" must roll every wheel forward, "turn" must spin right:

    python drive.py forward 30 --seconds 1
    python drive.py turn 30 --seconds 1
    python drive.py forward 30 --invert-right   # flip one side
    python drive.py forward 5 --min-duty 20     # open-loop floor: 5% -> 24% duty
    python drive.py stop        # stop motors left running by a `kill -9`
"""

from __future__ import annotations

import argparse
import signal
import sys
import time

from mdd10a import dir_gpio, min_duty_pct, pwm_gpio


class DryRunDrive:
    """Prints wheel commands instead of sending them. Same interface as MDD10ADrive."""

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
    mdd = parser.add_argument_group("drive (two MDD10A boards on Pi GPIO)")
    mdd.add_argument("--dry-run", action="store_true",
                     help="print wheel commands instead of driving any motors")
    mdd.add_argument("--left-pwm", type=pwm_gpio, default=18, metavar="GPIO",
                     help="left side PWM, a hardware-PWM GPIO (default: 18, pin 12)")
    mdd.add_argument("--left-dir", type=dir_gpio, default=23, metavar="GPIO",
                     help="left side DIR (default: 23, pin 16)")
    mdd.add_argument("--right-pwm", type=pwm_gpio, default=12, metavar="GPIO",
                     help="right side PWM, a hardware-PWM GPIO (default: 12, pin 32)")
    mdd.add_argument("--right-dir", type=dir_gpio, default=16, metavar="GPIO",
                     help="right side DIR (default: 16, pin 36)")
    mdd.add_argument("--invert-left", action="store_true", help="reverse the left side")
    mdd.add_argument("--invert-right", action="store_true", help="reverse the right side")
    mdd.add_argument("--min-duty", type=min_duty_pct, default=0.0, metavar="PCT",
                     help="duty %% for the smallest nonzero command; 1..100%% maps onto "
                          "min-duty..100%% so slow moves don't stall on friction (default: 0)")
    mdd.add_argument("--pwm-hz", type=float, default=20_000,
                     help="PWM frequency; the MDD10A takes up to 20 kHz (default: 20000)")
    mdd.add_argument("--pwm-chip", type=int, default=0,
                     help="N in /sys/class/pwm/pwmchipN for RP1 PWM0 (default: 0)")
    mdd.add_argument("--watchdog-s", type=float, default=1.0,
                     help="stop the motors if no drive command arrives for this long; "
                          "0 disables (default: 1.0)")


def open_drive(args: argparse.Namespace):
    """Build the drive the flags ask for: DryRunDrive or MDD10ADrive."""
    if args.dry_run:
        return DryRunDrive()
    from mdd10a import MDD10AError, open_mdd10a
    try:
        return open_mdd10a(args)
    except (MDD10AError, ValueError) as exc:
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
            print("Motors stopped.")  # opening zeroes them, close() brakes
            return
        left, right = (args.pct, args.pct) if args.action == "forward" else (args.pct, -args.pct)
        # Keep re-sending: the MDD10A watchdog stops motors that stop hearing from us.
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            drive.set(left, right)
            time.sleep(0.1)


if __name__ == "__main__":
    main()
