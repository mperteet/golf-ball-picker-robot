#!/usr/bin/env python3
"""Tank drive: (left %, right %) -> the drive motors, plus a CLI to check them.

Three interchangeable drives with the same set()/stop()/close() interface,
picked by open_drive() from the shared flags:

  --driver mdd10a (default)  `MDD10ADrive` (mdd10a.py): two Cytron MDD10A boards,
                             one per side, on the Pi's PWM + DIR GPIO pins.
  --driver vex               `TankDrive`: VEX V5 motors over the Pi-to-Brain
                             serial link, one SPIN per motor. Ports are given
                             VEX-style: negative = mounted mirrored, reversed.
  --dry-run                  `DryRunDrive`: only prints, so chase.py runs on a
                             laptop with no hardware (and no pyserial/gpiozero).

Before running anything autonomous, check directions with the wheels off the
ground -- "forward" must roll every wheel forward, "turn" must spin right:

    python drive.py forward 30 --seconds 1
    python drive.py turn 30 --seconds 1
    python drive.py forward 30 --invert-right           # MDD10A: flip one side
    python drive.py forward 30 --driver vex --left 1,2 --right -3,-4
    python drive.py stop        # MDD10A: stop motors left running by a `kill -9`
"""

from __future__ import annotations

import argparse
import os
import signal
import sys
import time

from mdd10a import dir_gpio, pwm_gpio

_VEX_PI_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rpi-vex-protocol", "pi")


def parse_ports(text: str) -> list[int]:
    """argparse `type=`: '1,2' or '-3,-4' -> [1, 2] / [-3, -4]. Sign = reversed."""
    try:
        ports = [int(p) for p in text.replace(" ", "").split(",") if p]
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected comma-separated ports like 1,2 or -3,-4, got {text!r}")
    if not ports or any(not 1 <= abs(p) <= 21 for p in ports):
        raise argparse.ArgumentTypeError(f"ports must be 1-21 (negative = reversed), got {text!r}")
    return ports


class TankDrive:
    """Left/right wheel percentages -> SPIN commands on a VexBrain."""

    def __init__(self, brain, left_ports: list[int], right_ports: list[int]) -> None:
        overlap = {abs(p) for p in left_ports} & {abs(p) for p in right_ports}
        if overlap:
            raise ValueError(f"port(s) {sorted(overlap)} assigned to both sides")
        self.brain = brain
        self.left_ports = list(left_ports)
        self.right_ports = list(right_ports)
        self._last: tuple[float, float] | None = None

    def set(self, left_pct: float, right_pct: float) -> None:
        cmd = (round(left_pct, 1), round(right_pct, 1))
        # Re-sending an unchanged speed is pointless: motors keep spinning, and
        # VexBrain's heartbeat already feeds the Brain's 500 ms watchdog.
        if cmd == self._last:
            return
        if cmd == (0.0, 0.0):
            self.stop()
            return
        for ports, pct in ((self.left_ports, cmd[0]), (self.right_ports, cmd[1])):
            for p in ports:
                self.brain.spin(abs(p), pct if p > 0 else -pct)
        self._last = cmd  # only after every motor accepted it

    def stop(self) -> None:
        self.brain.stop("ALL", "BRAKE")
        self._last = (0.0, 0.0)

    def close(self) -> None:
        try:
            self.stop()
        finally:
            self.brain.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class DryRunDrive:
    """Prints wheel commands instead of sending them. Same interface as TankDrive."""

    def __init__(self, left_ports: list[int] | None = None, right_ports: list[int] | None = None) -> None:
        self.left_ports, self.right_ports = left_ports, right_ports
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
    group = parser.add_argument_group("drive")
    group.add_argument("--driver", choices=("mdd10a", "vex"), default="mdd10a",
                       help="mdd10a: MDD10A boards on Pi GPIO; vex: VEX motors via the Brain "
                            "(default: mdd10a)")
    group.add_argument("--dry-run", action="store_true",
                       help="print wheel commands instead of driving any motors")

    mdd = parser.add_argument_group("MDD10A drive (--driver mdd10a)")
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
    mdd.add_argument("--pwm-hz", type=float, default=20_000,
                     help="PWM frequency; the MDD10A takes up to 20 kHz (default: 20000)")
    mdd.add_argument("--pwm-chip", type=int, default=0,
                     help="N in /sys/class/pwm/pwmchipN for RP1 PWM0 (default: 0)")
    mdd.add_argument("--watchdog-s", type=float, default=1.0,
                     help="stop the motors if no drive command arrives for this long; "
                          "0 disables (default: 1.0)")

    vex = parser.add_argument_group("VEX drive (--driver vex)")
    vex.add_argument("--left", type=parse_ports, default=[1, 2], metavar="PORTS",
                     help="left drive motor ports, negative = reversed (default: 1,2)")
    vex.add_argument("--right", type=parse_ports, default=[-3, -4], metavar="PORTS",
                     help="right drive motor ports, negative = reversed (default: -3,-4)")
    vex.add_argument("--port", default=None,
                     help="Brain serial device (default: auto-detect the user port)")


def open_drive(args: argparse.Namespace):
    """Build the drive the flags ask for: DryRunDrive, MDD10ADrive or TankDrive."""
    if args.dry_run:
        return DryRunDrive(args.left, args.right)
    if args.driver == "mdd10a":
        from mdd10a import MDD10AError, open_mdd10a
        try:
            return open_mdd10a(args)
        except (MDD10AError, ValueError) as exc:
            raise SystemExit(str(exc)) from None
    # Lazy: only a real Brain needs pyserial, so --dry-run works on a bare laptop.
    sys.path.insert(0, _VEX_PI_DIR)
    try:
        from vex_motor import VexBrain, VexError
    except ImportError as exc:
        raise SystemExit(
            f"{exc}\nTalking to the Brain needs pyserial "
            "(`sudo apt install python3-serial` on the Pi, or `pip install pyserial`). "
            "Use --dry-run to test without one."
        ) from None
    try:
        brain = VexBrain(args.port)
    except VexError as exc:
        raise SystemExit(str(exc)) from None
    print(f"Connected to VEX Brain on {brain.port}")
    return TankDrive(brain, args.left, args.right)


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
