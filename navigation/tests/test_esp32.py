import argparse

import pytest

from drive import DryRunDrive, add_drive_args, open_drive
from esp32 import (STOP_FRAME, ESP32Drive, ESP32Error, encode_frame, min_duty_pct,
                   motor_byte, motor_list, watchdog_seconds)


class FakeLink:
    def __init__(self, fail=False):
        self.frames, self.closed, self.fail = [], False, fail

    def write(self, data):
        if self.fail:
            raise OSError("cable pulled")
        self.frames.append(bytes(data))
        return len(data)

    def close(self):
        self.closed = True


def make_drive(clock=lambda: 0.0, **kw):
    link = FakeLink()
    return ESP32Drive(link, clock=clock, start_sender=False, **kw), link


def frame(*motor_bytes):
    return encode_frame(bytes(motor_bytes))


def test_frames_match_the_firmware_readme_vectors():
    assert encode_frame(bytes.fromhex("00000000")) == bytes.fromhex("010101010384c000")
    assert encode_frame(bytes.fromhex("0001c07f")) == bytes.fromhex("010601c07f2adc00")
    assert STOP_FRAME == bytes.fromhex("010101010384c000")
    with pytest.raises(ValueError):
        encode_frame(bytes(3))


def test_every_frame_is_eight_bytes_with_one_delimiter():
    for b in (0x00, 0x01, 0x7F, 0x80, 0xFF):
        f = frame(b, b, 0, b)
        assert len(f) == 8 and f.count(0) == 1 and f[-1] == 0


def test_motor_byte_sign_invert_clamp():
    assert motor_byte(0) == 0
    assert motor_byte(100) == 127
    assert motor_byte(50) == 64
    assert motor_byte(-50) == 0x80 | 64
    assert motor_byte(-150) == 0x80 | 127
    assert motor_byte(40, invert=True) == 0x80 | 51
    assert motor_byte(-40, invert=True) == 51
    assert motor_byte(0, invert=True) == 0
    assert motor_byte(-0.1) == 0  # rounds to zero duty: no stray reverse bit


def test_min_duty_maps_nonzero_commands_above_the_floor():
    assert motor_byte(0, min_duty=0.2) == 0
    assert motor_byte(1, min_duty=0.2) == round(0.208 * 127)
    assert motor_byte(100, min_duty=0.2) == 127
    assert motor_byte(-50, min_duty=0.2) == 0x80 | round(0.6 * 127)
    with pytest.raises(ValueError):
        motor_byte(10, min_duty=1.0)


def test_both_motors_on_a_side_always_get_the_same_byte():
    d, _ = make_drive()
    assert d.motor_bytes(100, -100) == bytes([127, 127, 0x80 | 127, 0x80 | 127])
    d, _ = make_drive(invert_right=True)
    assert d.motor_bytes(50, 50) == bytes([64, 64, 0x80 | 64, 0x80 | 64])
    d, _ = make_drive(invert_left=True, min_duty=0.2)
    b = d.motor_bytes(-30, 0)
    assert b[0] == b[1] != 0 and b[2] == b[3] == 0


def test_side_mapping():
    d, _ = make_drive(left=(3, 4), right=(1, 2))
    assert d.motor_bytes(100, 50) == bytes([64, 64, 127, 127])
    with pytest.raises(ValueError):
        make_drive(left=(1, 2), right=(2, 3))


def test_open_sends_stop_and_close_sends_stop_then_releases():
    d, link = make_drive()
    assert link.frames == [STOP_FRAME]
    d.set(30, 30)
    d.close()
    assert link.frames[-1] == STOP_FRAME and link.closed
    with pytest.raises(RuntimeError):
        d.set(10, 10)
    d.close()  # idempotent


def test_set_sends_on_change_and_tick_repeats():
    d, link = make_drive()
    d.set(30, 30)
    d.set(30, 30)
    moving = frame(38, 38, 38, 38)
    assert link.frames == [STOP_FRAME, moving]
    d._tick(0.1)
    assert link.frames[-1] == moving and len(link.frames) == 3


def test_stop_sends_zero():
    d, link = make_drive()
    d.set(30, -30)
    d.stop()
    assert link.frames[-1] == STOP_FRAME


def test_watchdog_fires_only_after_timeout():
    now = [0.0]
    d, link = make_drive(clock=lambda: now[0], watchdog_s=1.0)
    d.set(30, 30)
    assert not d._tick(0.9)
    assert link.frames[-1] != STOP_FRAME
    assert d._tick(1.1)
    assert link.frames[-1] == STOP_FRAME
    assert not d._tick(5.0)  # already stopped: just keeps sending zero
    assert link.frames[-1] == STOP_FRAME

    now[0] = 6.0
    d.set(20, 20)  # resumes normally
    assert link.frames[-1] == frame(25, 25, 25, 25)
    assert not d._tick(6.5)


def test_every_set_feeds_watchdog():
    now = [0.0]
    d, _ = make_drive(clock=lambda: now[0])
    for t in (0.0, 0.8, 1.6, 2.4):
        now[0] = t
        d.set(30, 30)  # unchanged command, still a feed
        assert not d._tick(t + 0.5)


def test_link_failure_surfaces_on_next_set():
    d, link = make_drive()
    link.fail = True
    d._tick(0.1)
    with pytest.raises(ESP32Error, match="cable pulled"):
        d.set(10, 10)
    d.close()  # still closes cleanly
    assert link.closed


def test_sender_thread_streams_at_10_hz():
    import time
    link = FakeLink()
    d = ESP32Drive(link)
    try:
        d.set(30, 30)
        time.sleep(0.35)
    finally:
        d.close()
    assert 4 <= len(link.frames) <= 8


def test_flag_validation():
    assert motor_list("1,2") == (1, 2) and motor_list("") == () and motor_list(" 4 ") == (4,)
    for bad in ("0", "5", "1,1", "x"):
        with pytest.raises(argparse.ArgumentTypeError):
            motor_list(bad)
    assert min_duty_pct("0") == 0.0 and min_duty_pct("25") == 25.0
    for bad in ("-1", "100", "x"):
        with pytest.raises(argparse.ArgumentTypeError):
            min_duty_pct(bad)
    assert watchdog_seconds("0.5") == 0.5
    for bad in ("0", "-1", "x"):
        with pytest.raises(argparse.ArgumentTypeError):
            watchdog_seconds(bad)


def parse_drive_args(argv):
    ap = argparse.ArgumentParser()
    add_drive_args(ap)
    return ap.parse_args(argv)


def test_defaults_are_board_1_left_board_2_right():
    args = parse_drive_args([])
    assert (args.left_motors, args.right_motors) == ((1, 2), (3, 4))
    assert not args.invert_left and not args.invert_right
    assert args.port is None and args.min_duty == 0.0 and args.watchdog_s == 1.0
    assert parse_drive_args(["--invert-right"]).invert_right


def test_dry_run_opens_no_hardware():
    assert isinstance(open_drive(parse_drive_args(["--dry-run"])), DryRunDrive)


def test_gpio_drive_flags_are_gone():
    for argv in (["--left-pwm", "18"], ["--invert", "3"], ["--pwm-chip", "0"]):
        with pytest.raises(SystemExit):
            parse_drive_args(argv)


class FakeSerial:
    """Records DTR/RTS changes the way the ESP32-S3 sees them once the port is open."""

    def __init__(self, **kw):
        self.kw, self.port, self.is_open = kw, None, False
        self._dtr = self._rts = True
        self.states = []

    def open(self):
        self.is_open = True
        self.states.append((self._dtr, self._rts))  # Linux raises both on open

    def close(self):
        self.is_open = False

    def _set(self, name, value):
        setattr(self, "_" + name, value)
        if self.is_open:
            self.states.append((self._dtr, self._rts))

    dtr = property(lambda self: self._dtr, lambda self, v: self._set("dtr", v))
    rts = property(lambda self: self._rts, lambda self, v: self._set("rts", v))


def test_open_link_never_passes_through_the_reset_state():
    from esp32 import open_link
    link = open_link(FakeSerial, "/dev/ttyACM0")
    assert link.port == "/dev/ttyACM0" and link.is_open
    assert link.kw["exclusive"] and link.kw["write_timeout"] > 0
    # RTS high with DTR low resets the ESP32-S3: (dtr, rts) == (False, True).
    assert (False, True) not in link.states
    assert link.states[-1] == (False, False)
