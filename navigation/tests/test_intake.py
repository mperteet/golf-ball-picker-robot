import argparse
import time

import pytest

from drive import add_drive_args
from intake import (DryRunIntake, NullIntake, VexIntake, add_intake_args, intake_pct,
                    open_intake, vex_port)


class FakeBrain:
    def __init__(self, fail=False):
        self.calls, self.closed, self.fail = [], False, fail

    def _record(self, *call):
        if self.fail:
            raise OSError("cable pulled")
        self.calls.append(call)

    def spin(self, port, pct):
        self._record("spin", port, pct)

    def stop(self, port="ALL", mode="BRAKE"):
        self._record("stop", port, mode)

    def ping(self):
        self._record("ping")
        return True

    def close(self):
        self.closed = True
        self._record("stop", "ALL", "BRAKE")


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def make_intake(**kw):
    brain, clock = FakeBrain(), Clock()
    return VexIntake(brain, clock=clock, start_thread=False, **kw), brain, clock


def test_on_spins_the_intake_port_every_beat():
    intake, brain, clock = make_intake()
    intake.set(True)
    intake._tick(clock())
    intake._tick(clock())
    assert brain.calls == [("spin", 10, 100.0)] * 2


def test_invert_and_port_and_speed():
    intake, brain, clock = make_intake(port=7, pct=60, invert=True)
    intake.set(True)
    intake._tick(clock())
    assert brain.calls == [("spin", 7, -60)]


def test_off_sends_one_stop_then_pings():
    intake, brain, clock = make_intake()
    for _ in range(3):
        intake._tick(clock())
    assert brain.calls == [("stop", 10, "COAST"), ("ping",), ("ping",)]
    intake.set(True)
    intake._tick(clock())
    intake.set(False)
    intake._tick(clock())
    assert brain.calls[-2:] == [("spin", 10, 100.0), ("stop", 10, "COAST")]


def test_watchdog_stops_a_stale_on():
    intake, brain, clock = make_intake(watchdog_s=1.0)
    intake.set(True)
    clock.t = 0.9
    assert not intake._tick(clock())
    clock.t = 1.1
    assert intake._tick(clock())
    assert brain.calls[-1] == ("stop", 10, "COAST")
    # Feeding it again turns it back on.
    intake.set(True)
    intake._tick(clock())
    assert brain.calls[-1] == ("spin", 10, 100.0)


def test_link_errors_are_swallowed_and_stop_is_resent(capsys):
    intake, brain, clock = make_intake()
    intake.set(True)
    intake._tick(clock())
    brain.fail = True
    intake.set(False)
    intake._tick(clock())  # STOP fails: must not raise
    assert "link error" in capsys.readouterr().out
    brain.fail = False
    intake._tick(clock())
    assert brain.calls[-1] == ("stop", 10, "COAST")  # not a ping: the STOP never arrived


def test_close_stops_every_motor_and_closes_the_brain():
    intake, brain, clock = make_intake()
    intake.set(True)
    intake.close()
    assert brain.closed and brain.calls[-1] == ("stop", "ALL", "BRAKE")
    intake.close()  # idempotent
    intake.stop()   # no-op once closed
    with pytest.raises(RuntimeError):
        intake.set(True)


def test_thread_sends_promptly():
    brain = FakeBrain()
    with VexIntake(brain, period_s=5.0) as intake:
        intake.set(True)
        for _ in range(200):
            if ("spin", 10, 100.0) in brain.calls:
                break
            time.sleep(0.01)
        assert ("spin", 10, 100.0) in brain.calls  # woke up, didn't wait 5 s
    assert brain.closed


def test_dry_run_prints_changes_only(capsys):
    i = DryRunIntake()
    i.set(True)
    i.set(True)
    i.stop()
    i.close()
    assert capsys.readouterr().out.count("[dry-run] intake") == 2


def parse(*argv):
    ap = argparse.ArgumentParser()
    add_drive_args(ap)
    add_intake_args(ap)
    return ap.parse_args(list(argv))


def test_open_intake_picks_the_variant():
    assert isinstance(open_intake(parse("--no-intake")), NullIntake)
    assert isinstance(open_intake(parse("--dry-run")), DryRunIntake)
    args = parse()
    assert (args.intake_port, args.intake_pct, args.invert_intake) == (10, -60.0, False)


def test_flag_validation():
    assert vex_port("21") == 21
    assert intake_pct("50") == 50.0
    assert intake_pct("-60") == -60.0
    for bad in ("0", "22", "x"):
        with pytest.raises(argparse.ArgumentTypeError):
            vex_port(bad)
    for bad in ("0", "101", "-101", "x"):
        with pytest.raises(argparse.ArgumentTypeError):
            intake_pct(bad)
