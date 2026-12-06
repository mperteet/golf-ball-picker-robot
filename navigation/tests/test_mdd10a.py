import argparse

import pytest

from drive import DryRunDrive, add_drive_args, open_drive
from mdd10a import (MDD10ADrive, MDD10AError, SideChannel, SysfsPwm, check_pins,
                    dir_gpio, min_duty_pct, pwm_gpio)


class Log(list):
    """Shared, ordered record of every pin write across fakes."""


class FakePwm:
    def __init__(self, log, name):
        self.log, self.name, self.frac, self.closed = log, name, None, False

    def duty(self, frac):
        self.frac = frac
        self.log.append((self.name, "duty", frac))

    def close(self):
        self.closed = True


class FakeDir:
    def __init__(self, log, name):
        self.log, self.name, self._value, self.closed = log, name, False, False

    @property
    def value(self):
        return self._value

    @value.setter
    def value(self, v):
        self._value = v
        self.log.append((self.name, "dir", v))

    def close(self):
        self.closed = True


def make_side(log, name, invert=False, min_duty=0.0):
    return SideChannel(FakePwm(log, name), FakeDir(log, name), invert, min_duty)


def make_drive(clock=lambda: 0.0, watchdog_s=1.0):
    log = Log()
    d = MDD10ADrive(make_side(log, "L"), make_side(log, "R"),
                    watchdog_s=watchdog_s, clock=clock, start_watchdog=False)
    return d, log


def test_sign_and_invert_map_to_dir_and_duty():
    log = Log()
    side = make_side(log, "L")
    side.set(30)
    assert (side.dir_pin.value, side.pwm.frac) == (False, 0.3)
    side.set(-150)  # clamped
    assert (side.dir_pin.value, side.pwm.frac) == (True, 1.0)

    inv = make_side(log, "R", invert=True)
    inv.set(40)
    assert (inv.dir_pin.value, inv.pwm.frac) == (True, 0.4)


def test_direction_flip_zeroes_duty_before_dir_changes():
    log = Log()
    side = make_side(log, "L")
    side.set(50)
    log.clear()
    side.set(-50)
    assert log == [("L", "duty", 0.0), ("L", "dir", True), ("L", "duty", 0.5)]


def test_same_direction_does_not_touch_dir():
    log = Log()
    side = make_side(log, "L")
    side.set(20)
    log.clear()
    side.set(40)
    assert log == [("L", "duty", 0.4)]


def test_init_zeroes_and_close_zeroes_then_releases():
    d, log = make_drive()
    assert ("L", "duty", 0.0) in log and ("R", "duty", 0.0) in log
    d.set(30, 30)
    d.close()
    assert d.left.pwm.frac == 0.0 and d.right.pwm.frac == 0.0
    assert d.left.pwm.closed and d.left.dir_pin.closed and d.right.pwm.closed
    with pytest.raises(RuntimeError):
        d.set(10, 10)
    d.close()  # idempotent


def test_stop_zeroes_both_sides():
    d, _ = make_drive()
    d.set(30, -30)
    d.stop()
    assert d.left.pwm.frac == 0.0 and d.right.pwm.frac == 0.0


def test_watchdog_fires_only_after_timeout():
    now = [0.0]
    d, _ = make_drive(clock=lambda: now[0], watchdog_s=1.0)
    d.set(30, 30)
    assert not d._check(0.9)
    assert d.left.pwm.frac == 0.3
    assert d._check(1.1)
    assert d.left.pwm.frac == 0.0 and d.right.pwm.frac == 0.0
    assert not d._check(5.0)  # already stopped: nothing to do

    now[0] = 6.0
    d.set(20, 20)  # resumes normally
    assert d.left.pwm.frac == 0.2
    assert not d._check(6.5)


def test_watchdog_quiet_while_stopped():
    d, _ = make_drive()
    assert not d._check(100.0)


def test_every_set_feeds_watchdog():
    now = [0.0]
    d, _ = make_drive(clock=lambda: now[0])
    for t in (0.0, 0.8, 1.6, 2.4):
        now[0] = t
        d.set(30, 30)  # unchanged command, still a feed
        assert not d._check(t + 0.5)


def test_pin_validation():
    assert pwm_gpio("12") == 12 and pwm_gpio("18") == 18
    for bad in ("5", "16", "x"):
        with pytest.raises(argparse.ArgumentTypeError):
            pwm_gpio(bad)
    assert dir_gpio("23") == 23
    for bad in ("0", "1", "28", "x"):
        with pytest.raises(argparse.ArgumentTypeError):
            dir_gpio(bad)
    check_pins(12, 16, 18, 23)
    with pytest.raises(ValueError):
        check_pins(12, 16, 18, 16)


def fake_chip(tmp_path, channel=0):
    chip = tmp_path / "pwmchip0"
    (chip / f"pwm{channel}").mkdir(parents=True)
    (chip / "export").write_text("")
    return chip


def test_sysfs_pwm_writes_period_duty_enable(tmp_path):
    chip = fake_chip(tmp_path, channel=2)
    pwm = SysfsPwm(0, 2, hz=20_000, root=str(tmp_path))
    ch = chip / "pwm2"
    assert ch.joinpath("period").read_text() == "50000"
    assert ch.joinpath("duty_cycle").read_text() == "0"
    assert ch.joinpath("enable").read_text() == "1"
    pwm.duty(0.3)
    assert ch.joinpath("duty_cycle").read_text() == "15000"
    pwm.duty(2.0)  # clamped
    assert ch.joinpath("duty_cycle").read_text() == "50000"
    pwm.close()
    assert ch.joinpath("duty_cycle").read_text() == "0"
    assert ch.joinpath("enable").read_text() == "0"


def test_sysfs_pwm_missing_chip_is_a_clear_error(tmp_path):
    with pytest.raises(MDD10AError, match="pwmchip3"):
        SysfsPwm(3, 0, root=str(tmp_path))


def test_sysfs_pwm_channel_that_never_appears_times_out(tmp_path):
    chip = tmp_path / "pwmchip0"
    chip.mkdir()
    (chip / "export").write_text("")
    with pytest.raises(MDD10AError, match="pwm1"):
        SysfsPwm(0, 1, root=str(tmp_path), settle_s=0.1)
    assert (chip / "export").read_text() == "1"


def parse_drive_args(argv):
    ap = argparse.ArgumentParser()
    add_drive_args(ap)
    return ap.parse_args(argv)


def test_defaults_are_the_wired_pins():
    args = parse_drive_args([])
    assert args.min_duty == 0.0
    assert (args.left_pwm, args.left_dir, args.right_pwm, args.right_dir) == (18, 23, 12, 16)


def test_dry_run_opens_no_hardware():
    assert isinstance(open_drive(parse_drive_args(["--dry-run"])), DryRunDrive)


def test_vex_drive_flags_are_gone():
    for argv in (["--driver", "vex"], ["--left", "1,2"], ["--port", "/dev/ttyACM1"]):
        with pytest.raises(SystemExit):
            parse_drive_args(argv)


def test_min_duty_maps_nonzero_commands_above_the_floor():
    side = make_side(Log(), "L", min_duty=0.2)
    side.set(0)
    assert side.pwm.frac == 0.0
    side.set(1)
    assert side.pwm.frac == pytest.approx(0.208)
    side.set(100)
    assert side.pwm.frac == pytest.approx(1.0)
    side.set(-50)
    assert (side.dir_pin.value, side.pwm.frac) == (True, pytest.approx(0.6))
    side.set(0)
    assert side.pwm.frac == 0.0
    with pytest.raises(ValueError):
        make_side(Log(), "L", min_duty=1.0)


def test_min_duty_flag_validation():
    assert min_duty_pct("0") == 0.0 and min_duty_pct("25") == 25.0
    for bad in ("-1", "100", "x"):
        with pytest.raises(argparse.ArgumentTypeError):
            min_duty_pct(bad)
    assert parse_drive_args(["--min-duty", "15"]).min_duty == 15.0
