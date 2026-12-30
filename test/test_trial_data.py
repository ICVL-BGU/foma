#!/usr/bin/env python3
"""Tests for src/etc/trial_data.py (CSV -> HDF5 post-process).

Run:  python3 -m pytest test/test_trial_data.py -q
Needs numpy, h5py, pytest. No ROS.
"""
import csv
import math
import os
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src", "etc"))
import trial_data as td  # noqa: E402

h5py = pytest.importorskip("h5py")


def write_csv(path, header, rows, trailing_newline=True):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        for r in rows:
            w.writerow(r)
    if not trailing_newline:
        with open(path, "rb+") as f:
            f.seek(-2, os.SEEK_END)
            f.truncate()


def make_trial(d, n=50, lidar_n=20, seed=0, events=None):
    rng = np.random.default_rng(seed)
    os.makedirs(d, exist_ok=True)
    t0 = 1735560000.123456
    write_csv(os.path.join(d, "foma_location.csv"), ["time", "x_w", "y_w", "x_i", "y_i"],
              [[t0 + i * 0.1] + list(rng.normal(size=2)) + list(rng.integers(0, 1000, 2).astype(float))
               for i in range(n)])
    write_csv(os.path.join(d, "fish_location.csv"), ["time", "x", "y", "angle"],
              [[t0 + i * 0.1] + list(rng.normal(size=3)) for i in range(n)])
    write_csv(os.path.join(d, "foma_speed.csv"), ["time", "v", "h", "r"],
              [[t0 + i * 0.1, rng.normal(), 0.0, -0.0] for i in range(n)])
    lid = []
    for i in range(lidar_n):
        r = list(rng.uniform(100, 6000, 360))
        r[0] = float("inf"); r[1] = 0.0; r[2] = float("nan")
        lid.append([t0 + i * 0.01] + r)
    write_csv(os.path.join(d, "lidar_scans.csv"), ["time"], lid)
    ev = events if events is not None else [
        [t0, "trial_start", ""],
        [t0 + 1, "feeding", "hole 3"],
        [t0 + 2, "note", 'comma, "quote" and שלום\nnewline'],
        [t0 + 3, "feeding", ""],
    ]
    write_csv(os.path.join(d, "trial_events.csv"), ["timestamp", "event_type", "details"], ev)
    return d


def snapshot_rows(d):
    return {s: td.read_rows(d, s) for s in ("foma_location", "fish_location", "foma_speed", "lidar")}, td.read_events(d)


def rows_equal(a, b):
    if len(a) != len(b):
        return False
    for ra, rb in zip(a, b):
        if len(ra) != len(rb):
            return False
        for x, y in zip(ra, rb):
            if not (x == y or (isinstance(x, float) and math.isnan(x) and math.isnan(y))):
                return False
    return True


def assert_same(before, after):
    (rb, eb), (ra, ea) = before, after
    for k in rb:
        assert rows_equal(rb[k], ra[k]), k
    assert len(eb) == len(ea)
    for x, y in zip(eb, ea):
        assert x == y


# ---------------------------------------------------------------- basics

def test_roundtrip_exact_and_csvs_deleted(tmp_path):
    d = make_trial(str(tmp_path / "s" / "trial_1"))
    before = snapshot_rows(d)
    status, msg = td.convert_trial(d)
    assert status == "converted", msg
    assert td.csvs_in(d) == []
    assert os.listdir(d) == [td.H5_NAME]
    assert_same(before, snapshot_rows(d))


def test_keep_csv(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    assert td.convert_trial(d, delete_csv=False)[0] == "converted"
    assert len(td.csvs_in(d)) == 5
    assert td.verify(os.path.join(d, td.H5_NAME), d) == []


def test_dry_run_changes_nothing(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    before = sorted(os.listdir(d))
    assert td.convert_trial(d, dry_run=True)[0] == "dry-run"
    assert sorted(os.listdir(d)) == before


def test_float_precision_preserved(tmp_path):
    d = str(tmp_path / "t"); os.makedirs(d)
    vals = [0.1, 1e-300, 1.7976931348623157e308, -0.0, 1735560000.1234567, 5e-324, 123456789.98765432]
    write_csv(os.path.join(d, "foma_speed.csv"), ["time", "v", "h", "r"], [[v, v, v, v] for v in vals])
    before = td.read_rows(d, "foma_speed")
    assert td.convert_trial(d)[0] == "converted"
    after = td.read_rows(d, "foma_speed")
    assert before == after
    assert math.copysign(1, after[3][1]) == -1  # -0.0 sign kept


def test_int_strings_become_float_equal(tmp_path):
    d = str(tmp_path / "t"); os.makedirs(d)
    write_csv(os.path.join(d, "foma_location.csv"), ["time", "x_w", "y_w", "x_i", "y_i"], [[1, 2, 3, 400, 500]])
    assert td.convert_trial(d)[0] == "converted"
    assert td.read_rows(d, "foma_location") == [[1.0, 2.0, 3.0, 400.0, 500.0]]


def test_inf_nan_in_lidar(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    td.convert_trial(d)
    data = td.load(d)["lidar"]
    assert np.isinf(data["ranges"][:, 0]).all()
    assert np.isnan(data["ranges"][:, 2]).all()
    assert data["ranges"].shape == (20, 360)


def test_lidar_float32_when_lossless(tmp_path):
    d = str(tmp_path / "t"); os.makedirs(d)
    write_csv(os.path.join(d, "lidar_scans.csv"), ["time"], [[1.5] + [float(i) for i in range(360)]])
    td.convert_trial(d)
    with h5py.File(os.path.join(d, td.H5_NAME)) as f:
        assert f["lidar/ranges"].dtype == np.float32


def test_lidar_float64_when_needed(tmp_path):
    d = make_trial(str(tmp_path / "t"))  # random doubles
    td.convert_trial(d)
    with h5py.File(os.path.join(d, td.H5_NAME)) as f:
        assert f["lidar/ranges"].dtype == np.float64


# ---------------------------------------------------------------- odd files

def test_header_only_and_empty_files(tmp_path):
    d = str(tmp_path / "t"); os.makedirs(d)
    write_csv(os.path.join(d, "foma_speed.csv"), ["time", "v", "h", "r"], [])
    write_csv(os.path.join(d, "trial_events.csv"), ["timestamp", "event_type", "details"], [])
    open(os.path.join(d, "fish_location.csv"), "w").close()
    open(os.path.join(d, "lidar_scans.csv"), "w").close()
    status, msg = td.convert_trial(d)
    assert status == "converted", msg
    data = td.load(d)
    assert len(data["foma_speed"]["time"]) == 0
    assert td.read_events(d) == []
    assert td.read_rows(d, "lidar") == []
    assert td.read_rows(d, "fish_location") == []


def test_missing_streams(tmp_path):
    d = str(tmp_path / "t"); os.makedirs(d)
    write_csv(os.path.join(d, "trial_events.csv"), ["timestamp", "event_type", "details"], [[1.0, "feeding", ""]])
    assert td.convert_trial(d)[0] == "converted"
    with h5py.File(os.path.join(d, td.H5_NAME)) as f:
        assert list(f.keys()) == ["events"]
        assert "lidar" in f.attrs["missing_streams"]
    assert td.read_rows(d, "lidar") == []


def test_crash_truncated_last_line_kept_as_bad(tmp_path):
    d = str(tmp_path / "t"); os.makedirs(d)
    write_csv(os.path.join(d, "foma_speed.csv"), ["time", "v", "h", "r"],
              [[1.0, 0.5, 0.0, 0.0], [2.0, 0.5, 0.0, 0.12]], trailing_newline=False)
    # simulate cut mid-value: "2.0,0.5,0.0,0.1"
    with open(os.path.join(d, "foma_speed.csv"), "rb+") as f:
        f.seek(-1, os.SEEK_END); f.truncate()
    assert td.convert_trial(d)[0] == "converted"
    data = td.load(d)["foma_speed"]
    assert data["time"].tolist() == [1.0]
    assert data["bad_rows"] == ["2.0,0.5,0.0,0.1"]
    assert data["bad_row_numbers"].tolist() == [2]


def test_malformed_rows_never_dropped(tmp_path):
    d = str(tmp_path / "t"); os.makedirs(d)
    p = os.path.join(d, "fish_location.csv")
    with open(p, "w") as f:
        f.write("time,x,y,angle\r\n1,2,3,4\r\ngarbage\r\n5,6,7\r\n8,abc,9,10\r\n11,12,13,14\r\n")
    assert td.convert_trial(d)[0] == "converted"
    data = td.load(d)["fish_location"]
    assert data["time"].tolist() == [1.0, 11.0]
    assert data["bad_rows"] == ["garbage", "5,6,7", "8,abc,9,10"]
    assert data["bad_row_numbers"].tolist() == [2, 3, 4]


def test_lidar_short_row_bad(tmp_path):
    d = str(tmp_path / "t"); os.makedirs(d)
    rows = [[float(i)] + [1.0] * 360 for i in range(5)] + [[9.0] + [1.0] * 100]
    write_csv(os.path.join(d, "lidar_scans.csv"), ["time"], rows)
    td.convert_trial(d)
    data = td.load(d)["lidar"]
    assert data["ranges"].shape == (5, 360)
    assert len(data["bad_rows"]) == 1


def test_event_strings_exact(tmp_path):
    ev = [[1.0, "note", 'a,b "c"\nשלום \U0001F41F'], [2.0, "", ""], [3.0, "x" * 5000, " lead/trail "]]
    d = make_trial(str(tmp_path / "t"), events=ev)
    td.convert_trial(d)
    got = td.read_events(d)
    assert got == [tuple(e) for e in ev]


def test_unparsable_event_time_kept(tmp_path):
    d = str(tmp_path / "t"); os.makedirs(d)
    write_csv(os.path.join(d, "trial_events.csv"), ["timestamp", "event_type", "details"],
              [["oops", "feeding", ""], [1.0, "feeding", ""], [2.0, "x"]])
    td.convert_trial(d)
    d2 = td.load(d)["events"]
    assert d2["event_type"] == ["feeding"]
    assert len(d2["bad_rows"]) == 2


# ---------------------------------------------------------------- safety

def test_existing_h5_matching_then_delete(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    td.convert_trial(d, delete_csv=False)
    status, _ = td.convert_trial(d)
    assert status == "verified-existing"
    assert td.csvs_in(d) == []


def test_existing_h5_conflict_keeps_csvs(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    td.convert_trial(d, delete_csv=False)
    with open(os.path.join(d, "trial_events.csv"), "a") as f:
        f.write("99.0,feeding,late\r\n")
    status, msg = td.convert_trial(d)
    assert status == "conflict", msg
    assert len(td.csvs_in(d)) == 5


def test_recent_trial_skipped(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    assert td.convert_trial(d, min_age_s=300)[0] == "busy"
    assert len(td.csvs_in(d)) == 5
    old = time.time() - 1000
    for n in td.csvs_in(d):
        os.utime(os.path.join(d, n), (old, old))
    assert td.convert_trial(d, min_age_s=300)[0] == "converted"


def test_verify_failure_keeps_csvs(tmp_path, monkeypatch):
    d = make_trial(str(tmp_path / "t"))
    monkeypatch.setattr(td, "verify", lambda h, t: ["forced"])
    status, msg = td.convert_trial(d)
    assert status == "failed"
    assert len(td.csvs_in(d)) == 5
    assert not os.path.exists(os.path.join(d, td.H5_NAME))
    assert not [n for n in os.listdir(d) if ".tmp" in n]


def test_write_exception_keeps_csvs(tmp_path, monkeypatch):
    d = make_trial(str(tmp_path / "t"))
    def boom(*a, **k):
        raise OSError("disk full")
    monkeypatch.setattr(td, "_write", boom)
    status, msg = td.convert_trial(d)
    assert status == "failed" and "disk full" in msg
    assert len(td.csvs_in(d)) == 5


def test_verify_detects_tampering(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    td.convert_trial(d, delete_csv=False)
    h = os.path.join(d, td.H5_NAME)
    with h5py.File(h, "r+") as f:
        f["foma_speed/v"][3] = 12345.0
    assert any("foma_speed.v" in p for p in td.verify(h, d))


def test_verify_detects_lidar_tamper(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    td.convert_trial(d, delete_csv=False)
    h = os.path.join(d, td.H5_NAME)
    with h5py.File(h, "r+") as f:
        f["lidar/ranges"][0, 100] = 1.0
    assert any("lidar.ranges" in p for p in td.verify(h, d))


def test_verify_detects_event_tamper(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    td.convert_trial(d, delete_csv=False)
    h = os.path.join(d, td.H5_NAME)
    with h5py.File(h, "r+") as f:
        f["events/details"][1] = "hole 4"
    assert td.verify(h, d)


def test_idempotent_rerun(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    td.convert_trial(d)
    assert td.convert_trial(d)[0] == "nothing"


# ---------------------------------------------------------------- batch + CLI

def test_convert_all_tree(tmp_path):
    root = tmp_path / "trial_output"
    dirs = [make_trial(str(root / f"20261230_10{i}0-fishA" / f"trial_{j}"), seed=i * 10 + j)
            for i in range(2) for j in range(1, 4)]
    old = time.time() - 1000
    for d in dirs:
        for n in td.csvs_in(d):
            os.utime(os.path.join(d, n), (old, old))
    (root / "20261230_1000-fishA" / "trial_1" / "fish_video.mp4").write_bytes(b"x")
    snaps = {d: snapshot_rows(d) for d in dirs}
    counts = td.convert_all([str(root)], log=lambda *_: None)
    assert counts == {"converted": 6}
    for d in dirs:
        assert_same(snaps[d], snapshot_rows(d))
    assert (root / "20261230_1000-fishA" / "trial_1" / "fish_video.mp4").exists()


def test_cli_dry_run_and_convert(tmp_path, capsys):
    d = make_trial(str(tmp_path / "s" / "trial_1"))
    assert td.main(["convert", str(tmp_path), "--dry-run", "--min-age", "0"]) == 0
    assert len(td.csvs_in(d)) == 5
    log = tmp_path / "conv.log"
    stdout = sys.stdout
    try:
        assert td.main(["convert", str(tmp_path), "--min-age", "0", "--log", str(log)]) == 0
    finally:
        sys.stdout.close(); sys.stdout = stdout; sys.stderr = sys.__stderr__
    assert "[converted]" in log.read_text()
    assert td.csvs_in(d) == []


def test_export_csv_roundtrip(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    before = snapshot_rows(d)
    originals = {n: open(os.path.join(d, n), "rb").read() for n in td.csvs_in(d)}
    td.convert_trial(d)
    td.export_csv(d)
    assert_same(before, snapshot_rows_csv(d))
    for n, b in originals.items():
        assert open(os.path.join(d, n), "rb").read() == b, n  # byte-identical


def snapshot_rows_csv(d):
    os.rename(os.path.join(d, td.H5_NAME), os.path.join(d, "x.h5"))
    try:
        return snapshot_rows(d)
    finally:
        os.rename(os.path.join(d, "x.h5"), os.path.join(d, td.H5_NAME))


# ---------------------------------------------------------------- consumers

def test_sidebyside_reader_same_from_h5(tmp_path):
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src", "etc"))
    sbs = pytest.importorskip("sidebyside_worker")
    d = make_trial(str(tmp_path / "t"))
    before = {n: sbs._read_csv(os.path.join(d, n)) for n in ("fish_location.csv", "foma_speed.csv", "foma_location.csv")}
    td.convert_trial(d)
    for n, rows in before.items():
        assert rows_equal(rows, sbs._read_csv(os.path.join(d, n))), n


def test_feeding_count_same_from_h5(tmp_path):
    d = make_trial(str(tmp_path / "t"))
    n_before = sum(1 for _t, et, _d in td.read_events(d) if et == "feeding")
    td.convert_trial(d)
    assert n_before == 2
    assert sum(1 for _t, et, _d in td.read_events(d) if et == "feeding") == 2


def test_batch_worker_hook_converts_only_today(tmp_path):
    bw = pytest.importorskip("sidebyside_batch_worker")
    root = tmp_path / "trial_output"
    today = make_trial(str(root / "20261230_1000-fishA" / "trial_1"))
    other = make_trial(str(root / "20261229_1000-fishA" / "trial_1"))
    old = time.time() - 1000
    for d in (today, other):
        for n in td.csvs_in(d):
            os.utime(os.path.join(d, n), (old, old))
    assert bw.convert_to_hdf5(str(root), "20261230") == 0
    assert td.csvs_in(today) == [] and os.path.isfile(os.path.join(today, td.H5_NAME))
    assert len(td.csvs_in(other)) == 5
