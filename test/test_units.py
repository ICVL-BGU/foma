"""Unit tests that run the nodes against a fake ROS (no robot, no roscore).

Each test/unit/check_*.py installs fake rospy / message modules, imports
one node or module from src/ and drives it through scenarios, asserting
the behaviour. They run each in its own Python process so the fakes don't
leak between them.

    python3 -m pytest test/            (or: scripts/run_unit_tests.sh)
"""
import glob
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
CHECKS = sorted(glob.glob(os.path.join(HERE, "unit", "check_*.py")))


@pytest.mark.parametrize("path", CHECKS, ids=[os.path.basename(p)[6:-3] for p in CHECKS])
def test_check(path, tmp_path):
    env = dict(os.environ, FOMA_PROTOCOL_DIR=str(tmp_path), PYTHONDONTWRITEBYTECODE="1")
    r = subprocess.run([sys.executable, path], capture_output=True, text=True,
                       timeout=180, env=env, cwd=str(tmp_path))
    out = r.stdout + r.stderr
    assert r.returncode == 0, f"{os.path.basename(path)} failed:\n{out[-4000:]}"
