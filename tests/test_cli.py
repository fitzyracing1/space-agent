import json

import pytest

from space_agent.__main__ import cli


def run(tmp_path, *argv):
    return cli(["--home", str(tmp_path / "h"), *argv])


def test_ask_persists_state_between_runs(tmp_path, capsys):
    assert run(tmp_path, "ask", "move to the lab") == 0
    assert run(tmp_path, "ask", "take", "a", "photo") == 0
    run(tmp_path, "status")
    out = capsys.readouterr().out
    assert "photos 1" in out and "free-flying" in out


def test_ask_returns_nonzero_on_a_refusal(tmp_path, capsys):
    assert run(tmp_path, "ask", "move to the lab at 9 m/s") == 1
    assert "REFUSED" in capsys.readouterr().out


def test_ask_json(tmp_path, capsys):
    run(tmp_path, "ask", "--json", "status")
    assert json.loads(capsys.readouterr().out)[0]["outcome"] == "executed"


def test_calls_and_verify(tmp_path, capsys):
    run(tmp_path, "ask", "status")
    assert run(tmp_path, "verify") == 0 and "verified" in capsys.readouterr().out
    run(tmp_path, "calls", "-n", "5")
    assert "status" in capsys.readouterr().out


def test_ros_backend_is_off_unless_enabled(tmp_path, capsys):
    with pytest.raises(SystemExit) as e:
        run(tmp_path, "--backend", "ros", "ask", "status")
    assert e.value.code == 2 and "off by default" in capsys.readouterr().err


def test_demo_and_limits_touch_no_files(tmp_path, capsys):
    assert cli(["--home", str(tmp_path / "x"), "demo"]) == 0
    assert cli(["--home", str(tmp_path / "x"), "limits"]) == 0
    assert not (tmp_path / "x").exists()
    assert "SIMULATION ONLY" in capsys.readouterr().out
