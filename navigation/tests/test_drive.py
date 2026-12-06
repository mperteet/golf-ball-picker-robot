from drive import DryRunDrive


def test_dry_run_prints_changes_only(capsys):
    d = DryRunDrive()
    d.set(10, 10)
    d.set(10, 10)
    d.stop()
    assert capsys.readouterr().out.count("[dry-run]") == 2
