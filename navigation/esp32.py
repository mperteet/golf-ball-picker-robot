"""Tank drive through the ESP32-S3 motor controller, over the Pi's USB.

The four drive motors sit on two Cytron MDD10A boards, but the Pi no longer
drives their pins. An ESP32-S3 running Brent's esp32-pwm firmware
(https://git.sparksoftdesign.com/brent/esp32-pwm) owns the PWM and DIR lines
and takes motor commands over its native USB serial port (USB ID 303A:1001,
the connector labelled USB/OTG, not UART):

    motor   MDD10A    channel   PWM      DIR
    1       board 1   M1        GPIO4    GPIO5
    2       board 1   M2        GPIO6    GPIO7
    3       board 2   M1        GPIO8    GPIO9
    4       board 2   M2        GPIO10   GPIO11

Each MDD10A still drives one side with its channels jumpered (PWM1+PWM2,
DIR1+DIR2), exactly as when the Pi drove it. Wire only the M1 pair of each
board (GPIO4/5 to board 1, GPIO8/9 to board 2) and leave GPIO6/7 and GPIO10/11
unconnected: on jumpered inputs, a second ESP32 output would fight the first.
This driver sends every motor on a side the same byte anyway, so motors 2 and 4
mirror 1 and 3. Which motors make up each side is a flag (`--left-motors`,
`--right-motors`); a whole side is flipped with `--invert-left`/`--invert-right`.

Wire format, one frame per command, always 8 bytes on the wire:
  * 4 motor bytes, motor 1 first: bit 7 = reverse, bits 6-0 = duty 0..127;
  * CRC-16/CCITT-FALSE of those 4 bytes, high byte first;
  * COBS-encoded, then a 0x00 delimiter.
The firmware runs 20 kHz sign-magnitude PWM and itself holds a motor at zero
duty for 250 ms before flipping its DIR line.

Safety -- the firmware zeroes every motor if it gets no valid frame for 1 s, so
a dead process (even `kill -9`) or a pulled cable stops the robot. That cuts
both ways: the firmware expects a frame every 100 ms, so a sender thread here
repeats the latest command at 10 Hz. On its own that would keep a hung control
loop's last command alive, so the same thread also zeroes the motors when
set()/stop() hasn't been called for `watchdog_s`. close(), interpreter exit
(atexit) and SIGTERM (drive.exit_on_sigterm()) send a stop frame.

pyserial is imported lazily (the Pi has it from apt as python3-serial), so the
laptop and the tests never need it.
"""

from __future__ import annotations

import argparse
import atexit
import threading
import time
from binascii import crc_hqx

MOTOR_COUNT = 4
DUTY_MAX = 127
REVERSE_BIT = 0x80
FRAME_INTERVAL_S = 0.1  # the firmware wants 10 Hz and gives up after 1 s
ESPRESSIF_VID, USB_SERIAL_JTAG_PID = 0x303A, 0x1001


class ESP32Error(RuntimeError):
    pass


def encode_frame(motor_bytes: bytes) -> bytes:
    """4 motor bytes -> the 8-byte COBS frame the firmware decodes."""
    if len(motor_bytes) != MOTOR_COUNT:
        raise ValueError(f"need {MOTOR_COUNT} motor bytes, got {len(motor_bytes)}")
    payload = bytes(motor_bytes) + crc_hqx(bytes(motor_bytes), 0xFFFF).to_bytes(2, "big")
    return b"".join(bytes([len(block) + 1]) + block for block in payload.split(b"\x00")) + b"\x00"


STOP_FRAME = encode_frame(bytes(MOTOR_COUNT))


def motor_byte(pct: float, invert: bool = False, min_duty: float = 0.0) -> int:
    """Wheel % (-100..100) -> one motor byte.

    The drive is open-loop (duty = voltage), so low duties stall on friction.
    `min_duty` (0..1) is the duty for the smallest nonzero command: |pct| 0..100
    maps onto min_duty..1. Zero stays zero (brake).
    """
    if not 0 <= min_duty < 1:
        raise ValueError(f"min_duty must be 0 to <1, got {min_duty}")
    pct = max(-100.0, min(100.0, float(pct)))
    if pct == 0:
        return 0
    duty = round((min_duty + (1.0 - min_duty) * abs(pct) / 100.0) * DUTY_MAX)
    reverse = (pct < 0) != invert
    return duty | (REVERSE_BIT if reverse and duty else 0)


def motor_list(text: str) -> tuple[int, ...]:
    """argparse `type=`: comma-separated motor numbers 1-4, e.g. "1,2"; "" for none."""
    try:
        motors = tuple(int(m) for m in text.split(",") if m.strip())
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected motor numbers like 1,2, got {text!r}")
    bad = [m for m in motors if not 1 <= m <= MOTOR_COUNT]
    if bad:
        raise argparse.ArgumentTypeError(f"motors are numbered 1-{MOTOR_COUNT}, got {bad}")
    if len(set(motors)) != len(motors):
        raise argparse.ArgumentTypeError(f"motor listed twice in {text!r}")
    return motors


def min_duty_pct(text: str) -> float:
    """argparse `type=`: the duty % for the smallest nonzero command, 0 <= x < 100."""
    try:
        pct = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected a percent, got {text!r}")
    if not 0 <= pct < 100:
        raise argparse.ArgumentTypeError(f"--min-duty must be 0 to <100, got {pct:g}")
    return pct


def watchdog_seconds(text: str) -> float:
    """argparse `type=`: > 0. Zero would let the sender thread replay a hung loop's
    last command forever, since it keeps the firmware's own timeout fed."""
    try:
        s = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected seconds, got {text!r}")
    if s <= 0:
        raise argparse.ArgumentTypeError(f"--watchdog-s must be > 0, got {s:g}")
    return s


def find_esp32_port() -> str:
    """The one Espressif USB Serial/JTAG port (303A:1001) plugged into the Pi."""
    from serial.tools import list_ports
    ports = list_ports.comports()
    matches = sorted(p.device for p in ports
                     if p.vid == ESPRESSIF_VID and p.pid == USB_SERIAL_JTAG_PID)
    if len(matches) == 1:
        return matches[0]
    seen = ", ".join(sorted(p.device for p in ports)) or "none"
    if not matches:
        raise ESP32Error("No ESP32-S3 (USB ID 303A:1001) found. Is it plugged in by its "
                         f"USB/OTG connector (not UART)? Serial ports seen: {seen}")
    raise ESP32Error(f"Several ESP32-S3 ports found ({', '.join(matches)}); pick one with --port")


class ESP32Drive:
    """Left/right wheel percentages -> motor frames on the ESP32's USB serial link.

    `link` is anything with write(bytes) -> int and close(), e.g. a serial.Serial.
    """

    def __init__(self, link, left=(1, 2), right=(3, 4), invert_left: bool = False,
                 invert_right: bool = False, min_duty: float = 0.0, watchdog_s: float = 1.0,
                 clock=time.monotonic, start_sender: bool = True) -> None:
        left, right = tuple(left), tuple(right)
        if set(left) & set(right):
            raise ValueError(f"a motor can't be on both sides: left {left}, right {right}")
        if not 0 <= min_duty < 1:
            raise ValueError(f"min_duty must be 0 to <1, got {min_duty}")
        if watchdog_s <= 0:
            raise ValueError(f"watchdog_s must be > 0, got {watchdog_s}")
        self.link, self.left, self.right = link, left, right
        self.invert_left, self.invert_right = invert_left, invert_right
        self.min_duty, self.watchdog_s = min_duty, watchdog_s
        self._clock = clock
        self._lock = threading.Lock()
        self._done = threading.Event()
        self._closed = False
        self._error: Exception | None = None
        self.frame = STOP_FRAME
        with self._lock:
            self._write(STOP_FRAME)  # take control from the web page right away
        self._last_feed = clock()
        atexit.register(self.close)
        self._sender = None
        if start_sender:
            self._sender = threading.Thread(target=self._send_loop, name="esp32-sender", daemon=True)
            self._sender.start()

    def motor_bytes(self, left_pct: float, right_pct: float) -> bytes:
        out = bytearray(MOTOR_COUNT)
        for motors, pct, invert in ((self.left, left_pct, self.invert_left),
                                    (self.right, right_pct, self.invert_right)):
            byte = motor_byte(pct, invert, self.min_duty)  # one command per side
            for m in motors:
                out[m - 1] = byte
        return bytes(out)

    def _write(self, frame: bytes) -> None:
        if self.link.write(frame) != len(frame):
            raise ESP32Error("incomplete motor frame written to the ESP32")

    def _send(self, frame: bytes) -> None:
        """Write a frame now; a failure is kept and raised from the next set()."""
        self.frame = frame
        try:
            self._write(frame)
        except Exception as exc:  # serial.SerialException is an OSError subclass
            self._error = exc

    def set(self, left_pct: float, right_pct: float) -> None:
        with self._lock:
            if self._closed:
                raise RuntimeError("drive is closed")
            if self._error is not None:
                raise ESP32Error(f"USB link to the ESP32 failed: {self._error}")
            # Fed on every call, changed or not: nothing else keeps the watchdog happy.
            self._last_feed = self._clock()
            frame = encode_frame(self.motor_bytes(left_pct, right_pct))
            if frame != self.frame:
                self._send(frame)  # don't wait for the next 10 Hz tick

    def stop(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._last_feed = self._clock()
            self._send(STOP_FRAME)

    def _tick(self, now: float) -> bool:
        """One 10 Hz beat: zero a stale command, then resend the current frame.
        Returns True if the watchdog fired."""
        fired = False
        with self._lock:
            if self._closed or self._error is not None:
                return False
            if self.frame != STOP_FRAME and now - self._last_feed > self.watchdog_s:
                fired = True
                stale = now - self._last_feed
            self._send(STOP_FRAME if fired else self.frame)
        if fired:
            print(f"[esp32] watchdog: no drive command for {stale:.2f} s; motors stopped")
        return fired

    def _send_loop(self) -> None:
        tick = time.monotonic()
        while not self._done.is_set():
            self._tick(self._clock())
            tick += FRAME_INTERVAL_S
            now = time.monotonic()
            if tick <= now:
                tick = now + FRAME_INTERVAL_S
            self._done.wait(tick - now)

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self._done.set()
            try:
                self._write(STOP_FRAME)
            except Exception as exc:
                print(f"[esp32] couldn't send the stop frame ({exc}); "
                      "the firmware stops the motors within 1 s anyway")
            finally:
                self.link.close()
        if self._sender is not None and self._sender is not threading.current_thread():
            self._sender.join(timeout=1.0)
        atexit.unregister(self.close)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def open_link(serial_cls, port: str):
    """Open the ESP32's USB serial port without resetting the chip.

    On this port DTR/RTS feed the ESP32-S3's reset logic, and RTS high with DTR
    low resets it. Linux raises both on open, which is harmless. But pyserial
    applies pre-set DTR/RTS values after open DTR first, so presetting both low
    passes through RTS high + DTR low and reboots the chip on every open (seen as
    `rst:0x15 (USB_UART_CHIP_RESET)`); while it boots nothing reads the port and
    writes time out. So open with pyserial's defaults (both high, what Linux
    already set), then drop RTS before DTR.
    """
    link = serial_cls(baudrate=115200, write_timeout=0.2, exclusive=True)
    link.port = port
    link.open()
    try:
        link.rts = False
        link.dtr = False
    except BaseException:
        link.close()
        raise
    return link


def open_esp32(args: argparse.Namespace) -> ESP32Drive:
    """Open the ESP32's USB serial port and build an ESP32Drive from drive.py's flags."""
    try:
        import serial
    except ImportError as exc:
        raise SystemExit(
            f"{exc}\nThe ESP32 drive needs pyserial: it ships with Raspberry Pi OS "
            "(`sudo apt install python3-serial`), and the venv sees it through "
            "--system-site-packages. Use --dry-run to test without one."
        ) from None

    port = args.port or find_esp32_port()
    try:
        link = open_link(serial.Serial, port)
    except serial.SerialException as exc:
        raise ESP32Error(f"can't open {port} ({exc}). Is a serial monitor or another "
                         "drive script using it, and is the user in the dialout group?") from None
    try:
        drive = ESP32Drive(link, args.left_motors, args.right_motors, args.invert_left,
                           args.invert_right, args.min_duty / 100.0, args.watchdog_s)
    except BaseException:
        link.close()
        raise
    print(f"ESP32 drive on {port}: left motors {list(args.left_motors)}, right motors "
          f"{list(args.right_motors)}, inverted {[s for s, on in (('left', args.invert_left), ('right', args.invert_right)) if on] or 'none'}, "
          f"min duty {args.min_duty:g}%")
    return drive
