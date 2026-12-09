"""The intake motor: a VEX V5 motor (port 10 by default) on the VEX Brain.

The drive is on the ESP32 (esp32.py), but the intake is still a VEX motor, run
by the Brain over its USB port with rpi-vex-protocol (brain/main.py on the
Brain, pi/vex_motor.py here). chase.py turns it on and off every frame from
DriveCommand.intake.

Three interchangeable intakes with the same set(on)/stop()/close() interface,
picked by open_intake() from the shared flags:

  (default)     `VexIntake`: SPIN/STOP commands to the Brain.
  --dry-run     `DryRunIntake`: only prints.
  --no-intake   `NullIntake`: does nothing, for driving without the Brain.

Safety, the same guarantees as ESP32Drive: the Brain stops every motor if it
hears nothing for 500 ms. VexBrain's own heartbeat thread would keep it fed even
if chase.py hung, so it's turned off here (heartbeat_s=None) and VexIntake's
sender thread is the heartbeat instead. Every `period_s` it re-sends the SPIN
(or a PING while off), and it turns the intake off once set() has gone quiet for
`watchdog_s`. close(), interpreter exit (atexit) and SIGTERM (via
drive.exit_on_sigterm()) stop every Brain motor.

The default is --intake-pct -60: reversed, which pulls balls in on this robot,
at 60 % so it doesn't fling them. Check it before running chase.py:

    python3 ../rpi-vex-protocol/pi/vex_motor.py spin 10 -60 --seconds 2
"""

from __future__ import annotations

import argparse
import atexit
import os
import sys
import threading
import time

_VEX_PI_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rpi-vex-protocol", "pi")
ERROR_REPORT_S = 2.0  # print a failing link at most this often
DEFAULT_INTAKE_PCT = -60.0  # negative = reversed: that's "in" on this robot


def vex_port(text: str) -> int:
    """argparse `type=`: a V5 smart port, 1-21."""
    try:
        port = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected a port number 1-21, got {text!r}") from None
    if not 1 <= port <= 21:
        raise argparse.ArgumentTypeError(f"V5 ports are 1-21, got {port}")
    return port


def intake_pct(text: str) -> float:
    """argparse `type=`: signed intake speed, -100..100 %, nonzero; negative = reversed."""
    try:
        pct = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected a percent, got {text!r}") from None
    if pct == 0 or not -100 <= pct <= 100:
        raise argparse.ArgumentTypeError(f"--intake-pct must be -100..100 and not 0, got {pct:g}")
    return pct


class VexIntake:
    """On/off intake on one VEX motor, kept alive (and timed out) by a sender thread.

    `brain` is anything with spin(port, pct), stop(port, mode), ping() and
    close(), e.g. a vex_motor.VexBrain made with heartbeat_s=None.
    """

    def __init__(self, brain, port: int = 10, pct: float = 100.0, invert: bool = False,
                 watchdog_s: float = 1.0, period_s: float = 0.2, clock=time.monotonic,
                 start_thread: bool = True) -> None:
        if watchdog_s <= 0:
            raise ValueError(f"watchdog_s must be > 0, got {watchdog_s}")
        self.brain, self.port = brain, port
        self.spin_pct = -pct if invert else pct
        self.watchdog_s, self.period_s = watchdog_s, period_s
        self._clock = clock
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._closed = False
        self._want = False
        self._sent: bool | None = None   # what the Brain was last told; None = unknown
        self._last_feed = clock()
        self._last_report: float | None = None
        atexit.register(self.close)
        self._thread = None
        if start_thread:
            self._thread = threading.Thread(target=self._send_loop, name="vex-intake", daemon=True)
            self._thread.start()

    def set(self, on: bool) -> None:
        with self._lock:
            if self._closed:
                raise RuntimeError("intake is closed")
            # Fed on every call, changed or not: nothing else keeps the watchdog happy.
            self._last_feed = self._clock()
            changed = bool(on) != self._want
            self._want = bool(on)
        if changed:
            self._wake.set()  # send now rather than at the next tick

    def stop(self) -> None:
        if not self._closed:
            self.set(False)

    def _tick(self, now: float) -> bool:
        """One beat: time out a stale "on", then tell the Brain the current state.
        Returns True if the watchdog fired."""
        with self._lock:
            if self._closed:
                return False
            fired = self._want and now - self._last_feed > self.watchdog_s
            if fired:
                stale = now - self._last_feed
                self._want = False
            want = self._want
        if fired:
            print(f"[intake] watchdog: no command for {stale:.2f} s; intake stopped")
        try:
            if want:
                self.brain.spin(self.port, self.spin_pct)  # re-sent every beat: the heartbeat
                self._sent = True
            elif self._sent is not False:
                self.brain.stop(self.port, "COAST")
                self._sent = False
            else:
                self.brain.ping()
        except Exception as exc:  # VexError, serial.SerialException: keep the thread alive
            self._sent = None  # unknown now, so the next "off" beat re-sends STOP
            if self._last_report is None or now - self._last_report >= ERROR_REPORT_S:
                print(f"[intake] VEX Brain link error: {exc}")
                self._last_report = now
        return fired

    def _send_loop(self) -> None:
        while not self._closed:
            self._wake.clear()  # before the tick, so a set() during it wakes the next wait
            self._tick(self._clock())
            self._wake.wait(self.period_s)

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
        self._wake.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=2.0)
        try:
            self.brain.close()  # sends STOP ALL
        except Exception as exc:
            print(f"[intake] couldn't stop the VEX motors ({exc}); "
                  "the Brain's watchdog stops them within 0.5 s anyway")
        atexit.unregister(self.close)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class DryRunIntake:
    """Prints intake changes instead of sending them. Same interface as VexIntake."""

    def __init__(self) -> None:
        self._last: bool | None = None

    def set(self, on: bool) -> None:
        if bool(on) != self._last:
            print(f"[dry-run] intake {'ON' if on else 'OFF'}")
            self._last = bool(on)

    def stop(self) -> None:
        self.set(False)

    def close(self) -> None:
        self.stop()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class NullIntake:
    """--no-intake: chase without the VEX Brain plugged in."""

    def set(self, on: bool) -> None:
        pass

    def stop(self) -> None:
        pass

    def close(self) -> None:
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        pass


def add_intake_args(parser: argparse.ArgumentParser) -> None:
    """Intake flags for chase.py. --dry-run and --watchdog-s come from the drive flags."""
    group = parser.add_argument_group("intake (VEX V5 motor on the Brain, over USB)")
    group.add_argument("--no-intake", action="store_true",
                       help="don't use the intake (no VEX Brain needed)")
    group.add_argument("--vex-port", metavar="DEV",
                       help="the Brain's USB user serial device (default: auto-detect)")
    group.add_argument("--intake-port", type=vex_port, default=10, metavar="N",
                       help="V5 smart port of the intake motor (default: 10)")
    group.add_argument("--intake-pct", type=intake_pct, default=DEFAULT_INTAKE_PCT, metavar="PCT",
                       help="intake speed in %% of the motor's cartridge, negative = reversed "
                            f"(default: {DEFAULT_INTAKE_PCT:g}, which pulls balls in)")
    group.add_argument("--invert-intake", action="store_true",
                       help="spin the intake the other way")


def open_intake(args: argparse.Namespace):
    """Build the intake the flags ask for: NullIntake, DryRunIntake or VexIntake."""
    if args.no_intake:
        return NullIntake()
    if args.dry_run:
        return DryRunIntake()
    # Lazy: only a real Brain needs pyserial, so --dry-run works on a bare laptop.
    sys.path.insert(0, _VEX_PI_DIR)
    try:
        from vex_motor import VexBrain, VexError
    except ImportError as exc:
        raise SystemExit(
            f"{exc}\nThe VEX intake needs pyserial (`sudo apt install python3-serial` on the Pi). "
            "Use --dry-run or --no-intake to run without it."
        ) from None
    try:
        brain = VexBrain(args.vex_port, heartbeat_s=None)
    except (VexError, OSError) as exc:  # serial.SerialException is an OSError
        raise SystemExit(f"VEX Brain: {exc}\nIs brain/main.py running on it? "
                         "Use --no-intake to drive without the intake.") from None
    print(f"VEX intake on {brain.port}: motor port {args.intake_port} at "
          f"{-args.intake_pct if args.invert_intake else args.intake_pct:+g}%")
    return VexIntake(brain, args.intake_port, args.intake_pct, args.invert_intake, args.watchdog_s)
