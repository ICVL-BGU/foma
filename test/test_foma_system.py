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


def test_build_check_ignores_files_not_in_cmake(tmp_path, monkeypatch):
    """A .srv that CMakeLists.txt does not list is never generated, so it
    must not trigger catkin_make at every start. A listed one must."""
    ws = tmp_path / "ws"
    repo = ws / "src" / "foma"
    (repo / "srv").mkdir(parents=True)
    (repo / "msg").mkdir()
    (repo / "CMakeLists.txt").write_text("add_service_files(FILES\n  Float.srv\n)\n")
    (repo / "srv" / "EPDImage.srv").write_text("---\n")
    (repo / "srv" / "Float.srv").write_text("---\n")
    monkeypatch.setattr(fs, "WS", str(ws))
    monkeypatch.setattr(fs, "REPO", str(repo))
    script = fs.BUILD_CHECK.format(repo=repo, ws=ws)

    def remote():
        return subprocess.run(["bash", "-c", script], stdout=subprocess.PIPE,
                              universal_newlines=True).stdout.split()

    assert fs.build_needed_local() == ["Float.srv"]
    assert remote() == ["STALE", "Float"]
    gen = ws / "devel/lib/python3/dist-packages/foma/srv"
    gen.mkdir(parents=True)
    (gen / "_Float.py").write_text("")
    assert fs.build_needed_local() == []
    assert remote() == []


def test_pi_logs_copied(tmp_path, monkeypatch):
    """The files of the Pi's newest run (with sub-folders) reach the station."""
    run = tmp_path / "log" / "39b9dc1a-0527"
    (run / "sub").mkdir(parents=True)
    (run / "lidar_node-1.log").write_text("lidar\n")
    (run / "sub" / "a.log").write_text("a\n")
    real = subprocess.run

    def fake(cmd, **k):
        if cmd[0] == "ssh":
            return real(["bash", "-c", cmd[-1]], **k)
        return real(cmd, **k)
    monkeypatch.setattr(subprocess, "run", fake)
    monkeypatch.setattr(fs, "ssh", lambda *a, **k: (0, f"{run}\n"))
    dest = fs.fetch_pi_logs("fov@pi", str(tmp_path / "out"))
    assert open(os.path.join(dest, "lidar_node-1.log")).read() == "lidar\n"
    assert open(os.path.join(dest, "sub", "a.log")).read() == "a\n"


def test_pi_logs_failure_leaves_no_empty_folder(tmp_path, monkeypatch):
    monkeypatch.setattr(subprocess, "run", lambda *a, **k: types.SimpleNamespace(
        stdout=b"", stderr=b"Connection refused", returncode=255))
    monkeypatch.setattr(fs, "ssh", lambda *a, **k: (0, "/home/fov/.ros/log/x\n"))
    assert fs.fetch_pi_logs("fov@pi", str(tmp_path / "out")) is None
    assert not (tmp_path / "out").exists()
