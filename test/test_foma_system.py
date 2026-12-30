"""foma_system: finding the foma workspace on the Pi (no network)."""
import os
import subprocess
import sys
import types

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
import foma_system as fs  # noqa: E402


def _fake_run(stdout):
    def run(*a, **k):
        return types.SimpleNamespace(stdout=stdout, stderr="", returncode=0)
    return run


def test_workspace_found(monkeypatch):
    monkeypatch.setattr(subprocess, "run", _fake_run("WS /home/fov/catkin_ws\n"))
    monkeypatch.setattr(fs, "ssh", lambda *a, **k: (0, ""))
    assert fs.detect_pi_ws("fov@pi")
    assert fs.PI_WS == "/home/fov/catkin_ws"
    assert fs.PI_REPO == "/home/fov/catkin_ws/src/foma"


def test_repo_outside_usual_ws(monkeypatch):
    monkeypatch.setattr(subprocess, "run", _fake_run("REPO /home/fov/work/src/foma\n"))
    monkeypatch.setattr(fs, "ssh", lambda *a, **k: (0, ""))
    assert fs.detect_pi_ws("fov@pi")
    assert fs.PI_WS == "/home/fov/work"


def test_not_found(monkeypatch):
    monkeypatch.setattr(subprocess, "run", _fake_run(""))
    monkeypatch.setattr(fs, "ssh", lambda *a, **k: (0, ""))
    assert not fs.detect_pi_ws("fov@pi")
