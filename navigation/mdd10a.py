"""Tank drive on two Cytron MDD10A boards, driven straight from the Pi 5's GPIO.

Each MDD10A drives one side of the robot. Its two channels are jumpered together
(PWM1+PWM2, DIR1+DIR2), so a side is one PWM line plus one DIR line:

    side   PWM (hardware)          GND     DIR
    left   GPIO18, pin 12 (ch 2)   pin 14  GPIO23, pin 16
    right  GPIO12, pin 32 (ch 0)   pin 34  GPIO16, pin 36

Sign-magnitude drive: DIR picks the direction, PWM duty is the speed (0 = brake).
PWM is the Pi 5's hardware PWM through /sys/class/pwm (needs the config.txt
overlay, see navigation/README.md); DIR pins go through gpiozero, which ships
with Raspberry Pi OS and is imported lazily so the laptop and the tests never
need it.

Safety -- the VEX Brain's 500 ms watchdog does not cover these motors, and Linux
hardware PWM KEEPS RUNNING after the process that set it dies. So this module:
  * zeroes the PWM as soon as it opens (clears a duty left by an earlier crash),
  * stops on close(), on interpreter exit (atexit), and on SIGTERM if the
    script calls drive.exit_on_sigterm(),
  * runs a watchdog thread that zeroes both sides if set()/stop() hasn't been
    called for `watchdog_s` (a hung control loop).
A `kill -9` still leaves the motors running: `python drive.py stop` stops them.
"""

from __future__ import annotations

import argparse
import atexit
import os
import threading
import time

# RP1 PWM0: the only header GPIOs with hardware PWM on a Pi 5, and their channel.
PI5_PWM_CHANNELS = {12: 0, 13: 1, 18: 2, 19: 3}

_SETUP_HINT = "See 'One-time Pi setup' in navigation/README.md."


class MDD10AError(RuntimeError):
    pass


def pwm_gpio(text: str) -> int:
    """argparse `type=`: a GPIO number that has hardware PWM on the Pi 5."""
    try:
        gpio = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected a GPIO number, got {text!r}")
    if gpio not in PI5_PWM_CHANNELS:
        raise argparse.ArgumentTypeError(
            f"GPIO{gpio} has no hardware PWM; use one of {sorted(PI5_PWM_CHANNELS)}")
    return gpio


def dir_gpio(text: str) -> int:
    """argparse `type=`: any header GPIO (2-27) for a DIR line."""
    try:
        gpio = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected a GPIO number, got {text!r}")
    if not 2 <= gpio <= 27:
        raise argparse.ArgumentTypeError(f"DIR must be a header GPIO 2-27, got {gpio}")
    return gpio


def min_duty_pct(text: str) -> float:
    """argparse `type=`: the duty % for the smallest nonzero command, 0 <= x < 100."""
    try:
        pct = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected a percent, got {text!r}")
    if not 0 <= pct < 100:
        raise argparse.ArgumentTypeError(f"--min-duty must be 0 to <100, got {pct:g}")
    return pct


def check_pins(left_pwm: int, left_dir: int, right_pwm: int, right_dir: int) -> None:
    pins = [left_pwm, left_dir, right_pwm, right_dir]
    if len(set(pins)) != len(pins):
        raise ValueError(f"each GPIO can only be used once, got {pins}")


class SysfsPwm:
    """One hardware PWM channel via /sys/class/pwm/pwmchipN/pwmM."""

    def __init__(self, chip: int, channel: int, hz: float = 20_000,
                 root: str = "/sys/class/pwm", settle_s: float = 1.0) -> None:
        self.chip_dir = os.path.join(root, f"pwmchip{chip}")
        if not os.path.isdir(self.chip_dir):
            raise MDD10AError(f"{self.chip_dir} not found: is the PWM overlay enabled "
                              f"and --pwm-chip right? {_SETUP_HINT}")
        self.dir = os.path.join(self.chip_dir, f"pwm{channel}")
        self.settle_s = settle_s
        if not os.path.isdir(self.dir):
            try:
                self._write(os.path.join(self.chip_dir, "export"), channel)
            except OSError as exc:
                raise MDD10AError(f"can't export PWM channel {channel} on {self.chip_dir} "
                                  f"({exc}). Busy (e.g. the fan's chip) or no permission? "
                                  f"{_SETUP_HINT}") from None
        self.period_ns = round(1e9 / hz)
        self._duty_ns: int | None = None
        # duty_cycle may never exceed period, so zero it before touching the period.
        self.duty(0.0)
        self._write_attr("period", self.period_ns)
        self._write_attr("enable", 1)

    @staticmethod
    def _write(path: str, value) -> None:
        with open(path, "w") as f:
            f.write(str(value))

    def _write_attr(self, name: str, value) -> None:
        # Right after export, udev is still chgrp'ing the new node to `gpio`.
        deadline = time.monotonic() + self.settle_s
        while True:
            try:
                return self._write(os.path.join(self.dir, name), value)
            except (PermissionError, FileNotFoundError) as exc:
                if time.monotonic() >= deadline:
                    raise MDD10AError(f"can't write {self.dir}/{name} ({exc}). "
                                      f"Is the user in the gpio group? {_SETUP_HINT}") from None
                time.sleep(0.05)

    def duty(self, frac: float) -> None:
        ns = round(self.period_ns * max(0.0, min(1.0, frac)))
        if ns != self._duty_ns:
            self._write_attr("duty_cycle", ns)
            self._duty_ns = ns

    def close(self) -> None:
        # Leave the channel exported: unexport + re-export races udev next time.
        try:
            self.duty(0.0)
        finally:
            self._write_attr("enable", 0)


class SideChannel:
    """One side of the robot: a PWM (`.duty(0..1)`) plus a DIR pin (`.value`).

    The drive is open-loop (duty = voltage), so low duties stall on friction.
    `min_duty` (0..1) is the duty for the smallest nonzero command: |pct| 0..100
    maps onto min_duty..1. Zero stays zero (brake).
    """

    def __init__(self, pwm, dir_pin, invert: bool = False, min_duty: float = 0.0) -> None:
        if not 0 <= min_duty < 1:
            raise ValueError(f"min_duty must be 0 to <1, got {min_duty}")
        self.pwm, self.dir_pin, self.invert = pwm, dir_pin, invert
        self.min_duty = min_duty
        self._reverse: bool | None = None

    def set(self, pct: float) -> None:
        pct = max(-100.0, min(100.0, float(pct)))
        if pct == 0:
            self.pwm.duty(0.0)
            return
        reverse = (pct < 0) != self.invert
        if reverse != self._reverse:
            self.pwm.duty(0.0)  # never flip DIR with the motor still powered
            self.dir_pin.value = reverse
            self._reverse = reverse
        self.pwm.duty(self.min_duty + (1.0 - self.min_duty) * abs(pct) / 100.0)

    def close(self) -> None:
        try:
            self.pwm.duty(0.0)
            self.pwm.close()
        finally:
            self.dir_pin.close()


class MDD10ADrive:
    """Left/right wheel percentages -> two MDD10A sides, behind set()/stop()/close()."""

    def __init__(self, left: SideChannel, right: SideChannel, watchdog_s: float = 1.0,
                 clock=time.monotonic, start_watchdog: bool = True) -> None:
        self.left, self.right = left, right
        self.watchdog_s = watchdog_s
        self._clock = clock
        self._lock = threading.Lock()
        self._closed = False
        self._moving = False
        with self._lock:
            self._zero()
        self._last_feed = clock()
        atexit.register(self.close)
        if start_watchdog and watchdog_s > 0:
            threading.Thread(target=self._watchdog_loop, name="mdd10a-watchdog", daemon=True).start()

    def _zero(self) -> None:
        try:
            self.left.set(0.0)
        finally:
            self.right.set(0.0)
        self._moving = False

    def set(self, left_pct: float, right_pct: float) -> None:
        with self._lock:
            if self._closed:
                raise RuntimeError("drive is closed")
            # Fed on every call, changed or not: nothing else keeps the watchdog happy.
            self._last_feed = self._clock()
            self.left.set(left_pct)
            self.right.set(right_pct)
            self._moving = left_pct != 0 or right_pct != 0

    def stop(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._last_feed = self._clock()
            self._zero()

    def _check(self, now: float) -> bool:
        """Zero the motors if they're moving on a command older than watchdog_s."""
        with self._lock:
            if self._closed or not self._moving or now - self._last_feed <= self.watchdog_s:
                return False
            self._zero()
        print(f"[mdd10a] watchdog: no drive command for {now - self._last_feed:.2f} s; motors stopped")
        return True

    def _watchdog_loop(self) -> None:
        while not self._closed:
            time.sleep(0.05)
            self._check(self._clock())

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            try:
                self._zero()
            finally:
                try:
                    self.left.close()
                finally:
                    self.right.close()
        atexit.unregister(self.close)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def open_mdd10a(args: argparse.Namespace) -> MDD10ADrive:
    """Build an MDD10ADrive on the real pins from drive.py's flags."""
    check_pins(args.left_pwm, args.left_dir, args.right_pwm, args.right_dir)
    try:
        from gpiozero import DigitalOutputDevice
    except ImportError as exc:
        raise SystemExit(
            f"{exc}\nThe MDD10A drive needs gpiozero for the DIR pins: it ships with "
            "Raspberry Pi OS (`sudo apt install python3-gpiozero`), and the venv sees it "
            "through --system-site-packages. Use --dry-run to test without one."
        ) from None

    opened = []
    try:
        sides = []
        for pwm_pin, dir_pin, invert in ((args.left_pwm, args.left_dir, args.invert_left),
                                         (args.right_pwm, args.right_dir, args.invert_right)):
            pwm = SysfsPwm(args.pwm_chip, PI5_PWM_CHANNELS[pwm_pin], args.pwm_hz)
            opened.append(pwm)
            direction = DigitalOutputDevice(dir_pin, initial_value=False)
            opened.append(direction)
            sides.append(SideChannel(pwm, direction, invert, args.min_duty / 100.0))
    except BaseException:
        for dev in reversed(opened):
            try:
                if isinstance(dev, SysfsPwm):
                    dev.duty(0.0)
                dev.close()
            except Exception:
                pass
        raise
    print(f"MDD10A drive on pwmchip{args.pwm_chip} at {args.pwm_hz:g} Hz: "
          f"left PWM GPIO{args.left_pwm} DIR GPIO{args.left_dir}, "
          f"right PWM GPIO{args.right_pwm} DIR GPIO{args.right_dir}, "
          f"min duty {args.min_duty:g}%")
    return MDD10ADrive(sides[0], sides[1], watchdog_s=args.watchdog_s)
