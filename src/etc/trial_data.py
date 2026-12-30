#!/usr/bin/env python3
"""Trial data in one HDF5 file per trial.

During a trial the writer nodes still write plain CSV files (append + flush
per row, so a crash loses nothing). After the trial this module packs them
into ``trial_data.h5`` in the same folder, re-reads the file and checks every
value against the CSVs, and deletes the CSVs only if the check passes.

Command line (station, ROS not needed):

    # all trials under a folder (root, session or single trial), once:
    python3 trial_data.py convert ~/trial_output
    python3 trial_data.py convert ~/trial_output --dry-run      # report only
    python3 trial_data.py convert ~/trial_output --keep-csv     # don't delete

    python3 trial_data.py info  <trial folder or trial_data.h5>
    python3 trial_data.py export-csv <trial folder> [--out DIR] # CSVs back

Reading in Python:

    from etc import trial_data          # or: import trial_data
    d = trial_data.load("~/trial_output/<session>/trial_3")
    d["foma_location"]["time"], d["lidar"]["ranges"], d["events"]["event_type"]

File layout (format_version 1):

    /                      attrs: format, format_version, created, trial, session
    /foma_location/<col>   float64, one dataset per CSV column (time, x_w, ...)
    /fish_location/<col>
    /foma_speed/<col>
    /lidar/time            float64 (N,)
    /lidar/ranges          (N, 360) mm, float32 if lossless, else float64
    /events/time           float64; /events/event_type, /events/details: str
    each group:            attrs source_file, source_sha256, source_bytes,
                           source_rows, header (JSON), n_bad_rows
    <group>/bad_rows       rows that could not be parsed, as CSV text (kept,
                           never dropped); <group>/bad_row_numbers (1-based)

Needs numpy and h5py (``pip3 install --user h5py``).
"""
import argparse
import csv
import datetime
import hashlib
import io
import json
import os
import sys
import time

import numpy as np

FORMAT = "foma-trial-hdf5"
FORMAT_VERSION = 1
H5_NAME = "trial_data.h5"

# (group name, CSV file written by the writer nodes, kind)
STREAMS = (
    ("foma_location", "foma_location.csv", "numeric"),
    ("fish_location", "fish_location.csv", "numeric"),
    ("foma_speed", "foma_speed.csv", "numeric"),
    ("lidar", "lidar_scans.csv", "lidar"),
    ("events", "trial_events.csv", "events"),
)
CSV_NAMES = tuple(s[1] for s in STREAMS)
STREAM_BY_NAME = {s[0]: s for s in STREAMS}


def _h5py():
    try:
        import h5py
        return h5py
    except ImportError:
        raise RuntimeError("h5py is not installed: pip3 install --user h5py")


# --------------------------------------------------------------------------
# CSV parsing
# --------------------------------------------------------------------------

def _sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _row_text(row):
    buf = io.StringIO()
    csv.writer(buf, lineterminator="").writerow(row)
    return buf.getvalue()


def parse_csv(path, kind):
    """Parse one writer CSV. Never drops a row: rows that don't fit go to
    'bad' with their 1-based data-row number and CSV text."""
    with open(path, "rb") as f:
        raw = f.read()
    ends_with_newline = raw.endswith(b"\n") or len(raw) == 0
    text = raw.decode("utf-8", errors="replace")
    rows = list(csv.reader(io.StringIO(text, newline="")))
    header = rows[0] if rows else []
    data = rows[1:]
    out = {"header": header, "source_rows": len(data), "bad": [],
           "sha256": hashlib.sha256(raw).hexdigest(), "bytes": len(raw),
           "ends_with_newline": ends_with_newline}

    # a last line without a newline may have been cut mid-value by a crash
    last_incomplete = bool(data) and not ends_with_newline

    if kind == "events":
        t, et, det = [], [], []
        for i, r in enumerate(data, 1):
            ok = len(r) == 3 and not (last_incomplete and i == len(data))
            if ok:
                try:
                    tv = float(r[0])
                except ValueError:
                    ok = False
            if not ok:
                out["bad"].append((i, _row_text(r)))
                continue
            t.append(tv); et.append(r[1]); det.append(r[2])
        out["columns"] = {"time": np.array(t, dtype=np.float64),
                          "event_type": et, "details": det}
        return out

    if kind == "lidar":
        lengths = [len(r) for r in data]
        ncols = max(set(lengths), key=lengths.count) if lengths else 361
    else:
        ncols = len(header)
    good = []
    for i, r in enumerate(data, 1):
        ok = len(r) == ncols and ncols > 0 and not (last_incomplete and i == len(data))
        if ok:
            try:
                vals = [float(x) for x in r]
            except ValueError:
                ok = False
        if not ok:
            out["bad"].append((i, _row_text(r)))
            continue
        good.append(vals)
    arr = np.array(good, dtype=np.float64).reshape(len(good), max(ncols, 1) if good else ncols)
    if kind == "lidar":
        out["columns"] = {"time": arr[:, 0] if len(good) else np.zeros(0),
                          "ranges": arr[:, 1:] if len(good) else np.zeros((0, max(ncols - 1, 0)))}
    else:
        out["columns"] = {name: (arr[:, j] if len(good) else np.zeros(0))
                          for j, name in enumerate(header)}
        out["column_order"] = list(header)
    return out


# --------------------------------------------------------------------------
# writing + verification
# --------------------------------------------------------------------------

def _write(h5path, trial_dir, parsed):
    h5py = _h5py()
    comp = dict(compression="gzip", compression_opts=4, shuffle=True)
    with h5py.File(h5path, "w") as f:
        f.attrs["format"] = FORMAT
        f.attrs["format_version"] = FORMAT_VERSION
        f.attrs["created"] = datetime.datetime.now().isoformat(timespec="seconds")
        f.attrs["trial"] = os.path.basename(os.path.normpath(trial_dir))
        f.attrs["session"] = os.path.basename(os.path.dirname(os.path.normpath(trial_dir)))
        f.attrs["missing_streams"] = json.dumps([s[0] for s in STREAMS if s[0] not in parsed])
        str_t = h5py.string_dtype("utf-8")
        for name, p in parsed.items():
            kind = STREAM_BY_NAME[name][2]
            g = f.create_group(name)
            g.attrs["source_file"] = STREAM_BY_NAME[name][1]
            g.attrs["source_sha256"] = p["sha256"]
            g.attrs["source_bytes"] = p["bytes"]
            g.attrs["source_rows"] = p["source_rows"]
            g.attrs["header"] = json.dumps(p["header"])
            g.attrs["n_bad_rows"] = len(p["bad"])
            cols = p["columns"]
            n = len(cols["time"]) if "time" in cols else len(next(iter(cols.values()), []))
            if kind == "events":
                g.create_dataset("time", data=cols["time"], **comp)
                g.create_dataset("event_type", data=np.array(cols["event_type"], dtype=object), dtype=str_t)
                g.create_dataset("details", data=np.array(cols["details"], dtype=object), dtype=str_t)
            elif kind == "lidar":
                rng = cols["ranges"]
                r32 = rng.astype(np.float32)
                lossless = np.array_equal(r32.astype(np.float64), rng, equal_nan=True)
                g.create_dataset("time", data=cols["time"], **comp)
                g.create_dataset("ranges", data=r32 if lossless else rng,
                                 chunks=(min(max(n, 1), 1024), max(rng.shape[1], 1)) if n else None,
                                 **(comp if n else {}))
                g["ranges"].attrs["unit"] = "mm"
                g["ranges"].attrs["angle_deg"] = "column index = angle in degrees, 0 = robot forward"
            else:
                g.attrs["column_order"] = json.dumps(p["column_order"])
                for col, data in cols.items():
                    g.create_dataset(col, data=data, **comp)
            if p["bad"]:
                g.create_dataset("bad_row_numbers", data=np.array([b[0] for b in p["bad"]], dtype=np.int64))
                g.create_dataset("bad_rows", data=np.array([b[1] for b in p["bad"]], dtype=object), dtype=str_t)
        f.flush()
    with open(h5path, "rb+") as fh:
        os.fsync(fh.fileno())


def _as_str_list(ds):
    return [x.decode("utf-8") if isinstance(x, bytes) else str(x) for x in ds[()]]


def verify(h5path, trial_dir):
    """Re-read the HDF5 file and compare it with a fresh parse of every CSV
    still in trial_dir. Returns a list of problems (empty = identical)."""
    h5py = _h5py()
    problems = []
    with h5py.File(h5path, "r") as f:
        if f.attrs.get("format") != FORMAT:
            return ["not a FOMA trial file"]
        for name, fname, kind in STREAMS:
            path = os.path.join(trial_dir, fname)
            if not os.path.isfile(path):
                if name in f and os.path.isfile(path):
                    problems.append(f"{name}: CSV vanished")
                continue
            if name not in f:
                problems.append(f"{name}: missing from HDF5")
                continue
            p = parse_csv(path, kind)
            g = f[name]
            if g.attrs["source_sha256"] != p["sha256"]:
                problems.append(f"{name}: CSV changed during conversion")
                continue
            if json.loads(g.attrs["header"]) != p["header"]:
                problems.append(f"{name}: header differs")
            nb = int(g.attrs["n_bad_rows"])
            n_good = len(g["time"]) if "time" in g else 0
            if kind == "numeric":
                order = json.loads(g.attrs["column_order"])
                n_good = len(g[order[0]]) if order else 0
                for col in order:
                    if not np.array_equal(g[col][()], p["columns"][col], equal_nan=True):
                        problems.append(f"{name}.{col}: values differ")
            elif kind == "lidar":
                if not np.array_equal(g["time"][()], p["columns"]["time"], equal_nan=True):
                    problems.append(f"{name}.time: values differ")
                if not np.array_equal(g["ranges"][()].astype(np.float64), p["columns"]["ranges"], equal_nan=True):
                    problems.append(f"{name}.ranges: values differ")
            else:
                if not np.array_equal(g["time"][()], p["columns"]["time"], equal_nan=True):
                    problems.append(f"{name}.time: values differ")
                if _as_str_list(g["event_type"]) != p["columns"]["event_type"]:
                    problems.append(f"{name}.event_type: values differ")
                if _as_str_list(g["details"]) != p["columns"]["details"]:
                    problems.append(f"{name}.details: values differ")
            if n_good + nb != p["source_rows"]:
                problems.append(f"{name}: {n_good} good + {nb} bad rows != {p['source_rows']} CSV rows")
            if nb != len(p["bad"]) or (nb and _as_str_list(g["bad_rows"]) != [b[1] for b in p["bad"]]):
                problems.append(f"{name}: bad rows differ")
    return problems


# --------------------------------------------------------------------------
# convert one trial / many
# --------------------------------------------------------------------------

def csvs_in(trial_dir):
    return [n for n in CSV_NAMES if os.path.isfile(os.path.join(trial_dir, n))]


def convert_trial(trial_dir, delete_csv=True, dry_run=False, min_age_s=0, log=print):
    """Returns (status, message). status: converted | verified-existing |
    nothing | busy | conflict | failed | dry-run."""
    trial_dir = os.path.abspath(os.path.expanduser(trial_dir))
    present = csvs_in(trial_dir)
    final = os.path.join(trial_dir, H5_NAME)
    if not present:
        return ("nothing", "no CSVs")
    newest = max(os.path.getmtime(os.path.join(trial_dir, n)) for n in present)
    if min_age_s and time.time() - newest < min_age_s:
        return ("busy", f"CSVs written {time.time() - newest:.0f}s ago (trial may be running)")

    if os.path.exists(final):
        # an earlier run wrote the file; delete CSVs only if they still match it
        problems = verify(final, trial_dir)
        if problems:
            return ("conflict", f"{H5_NAME} exists and differs from the CSVs: " + "; ".join(problems))
        if dry_run:
            return ("dry-run", f"{H5_NAME} exists and matches; would delete {len(present)} CSVs")
        if delete_csv:
            for n in present:
                os.remove(os.path.join(trial_dir, n))
        return ("verified-existing", f"{H5_NAME} matches the CSVs" + ("; CSVs deleted" if delete_csv else ""))

    parsed = {}
    for name, fname, kind in STREAMS:
        path = os.path.join(trial_dir, fname)
        if os.path.isfile(path):
            parsed[name] = parse_csv(path, kind)
    bad_total = sum(len(p["bad"]) for p in parsed.values())
    summary = ", ".join(f"{n}={p['source_rows']}" for n, p in parsed.items())
    if dry_run:
        return ("dry-run", f"would convert ({summary}; unparsable rows kept: {bad_total})")

    tmp = final + f".tmp{os.getpid()}"
    try:
        _write(tmp, trial_dir, parsed)
        problems = verify(tmp, trial_dir)
        if problems:
            os.remove(tmp)
            return ("failed", "verification failed, CSVs kept: " + "; ".join(problems))
        os.replace(tmp, final)
        dfd = os.open(trial_dir, os.O_RDONLY)
        try:
            os.fsync(dfd)
        finally:
            os.close(dfd)
        # verify the file under its final name once more before deleting
        problems = verify(final, trial_dir)
        if problems:
            return ("failed", "post-rename verification failed, CSVs kept: " + "; ".join(problems))
        if delete_csv:
            for n in present:
                os.remove(os.path.join(trial_dir, n))
    except Exception as e:
        if os.path.exists(tmp):
            os.remove(tmp)
        return ("failed", f"{type(e).__name__}: {e} (CSVs kept)")
    note = f" ({bad_total} unparsable rows kept in bad_rows)" if bad_total else ""
    return ("converted", f"{summary}{note}" + ("; CSVs deleted" if delete_csv else "; CSVs kept"))


def find_trial_dirs(paths):
    seen = set()
    for p in paths:
        p = os.path.abspath(os.path.expanduser(p))
        for dirpath, _dirs, files in os.walk(p):
            if any(n in files for n in CSV_NAMES) and dirpath not in seen:
                seen.add(dirpath)
                yield dirpath


def convert_all(paths, delete_csv=True, dry_run=False, min_age_s=300, log=print):
    counts = {}
    for d in sorted(find_trial_dirs(paths)):
        status, msg = convert_trial(d, delete_csv=delete_csv, dry_run=dry_run, min_age_s=min_age_s)
        counts[status] = counts.get(status, 0) + 1
        log(f"[{status}] {d}: {msg}")
    log("summary: " + (", ".join(f"{k}={v}" for k, v in sorted(counts.items())) or "no trial folders with CSVs"))
    return counts


# --------------------------------------------------------------------------
# reading (HDF5 first, CSV fallback)
# --------------------------------------------------------------------------

def load(trial_dir):
    """All streams of a trial as numpy arrays / lists. Uses trial_data.h5 if
    present, otherwise the CSVs."""
    trial_dir = os.path.abspath(os.path.expanduser(trial_dir))
    final = os.path.join(trial_dir, H5_NAME)
    out = {}
    if os.path.isfile(final):
        h5py = _h5py()
        with h5py.File(final, "r") as f:
            for name, _fname, kind in STREAMS:
                if name not in f:
                    continue
                g = f[name]
                d = {}
                for k in g.keys():
                    if k in ("event_type", "details", "bad_rows"):
                        d[k] = _as_str_list(g[k])
                    else:
                        d[k] = g[k][()]
                if kind == "numeric":
                    d["column_order"] = json.loads(g.attrs["column_order"])
                out[name] = d
        return out
    for name, fname, kind in STREAMS:
        path = os.path.join(trial_dir, fname)
        if os.path.isfile(path):
            p = parse_csv(path, kind)
            d = dict(p["columns"])
            if p["bad"]:
                d["bad_row_numbers"] = np.array([b[0] for b in p["bad"]])
                d["bad_rows"] = [b[1] for b in p["bad"]]
            out[name] = d
    return out


def read_rows(trial_dir, stream):
    """Rows of a numeric/lidar stream as lists of floats, in CSV column
    order, header and unparsable rows left out (what the old CSV readers
    returned). Empty list if the stream doesn't exist."""
    d = load(trial_dir).get(stream)
    if not d:
        return []
    if STREAM_BY_NAME[stream][2] == "lidar":
        return [[t] + list(r) for t, r in zip(d["time"].tolist(), d["ranges"].tolist())]
    order = d.get("column_order") or [k for k in d if k not in ("bad_rows", "bad_row_numbers")]
    cols = [np.asarray(d[c]).tolist() for c in order]
    return [list(r) for r in zip(*cols)]


def read_events(trial_dir):
    """Events as a list of (time, event_type, details)."""
    d = load(trial_dir).get("events")
    if not d:
        return []
    return list(zip(np.asarray(d["time"]).tolist(), d["event_type"], d["details"]))


def export_csv(trial_dir, out_dir=None):
    """Write the CSVs back from trial_data.h5 (numbers are written the way
    the writer nodes write them, so files match unless values were ints)."""
    trial_dir = os.path.abspath(os.path.expanduser(trial_dir))
    out_dir = os.path.abspath(os.path.expanduser(out_dir or trial_dir))
    os.makedirs(out_dir, exist_ok=True)
    h5py = _h5py()
    written = []
    with h5py.File(os.path.join(trial_dir, H5_NAME), "r") as f:
        for name, fname, kind in STREAMS:
            if name not in f:
                continue
            g = f[name]
            path = os.path.join(out_dir, fname)
            if os.path.exists(path):
                raise FileExistsError(path)
            header = json.loads(g.attrs["header"])
            with open(path, "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(header)
                if kind == "events":
                    for r in zip(g["time"][()].tolist(), _as_str_list(g["event_type"]), _as_str_list(g["details"])):
                        w.writerow(r)
                elif kind == "lidar":
                    for t, r in zip(g["time"][()].tolist(), g["ranges"][()].astype(np.float64).tolist()):
                        w.writerow([t] + r)
                else:
                    order = json.loads(g.attrs["column_order"])
                    for r in zip(*[g[c][()].tolist() for c in order]):
                        w.writerow(r)
                if "bad_rows" in g:
                    for t in _as_str_list(g["bad_rows"]):
                        fh.write(t + "\r\n")
            written.append(path)
    return written


def info(path):
    h5py = _h5py()
    path = os.path.expanduser(path)
    if os.path.isdir(path):
        path = os.path.join(path, H5_NAME)
    with h5py.File(path, "r") as f:
        print(f"{path}")
        for k, v in f.attrs.items():
            print(f"  {k}: {v}")
        for name in f:
            g = f[name]
            print(f"  /{name}: {g.attrs['source_rows']} rows from {g.attrs['source_file']}, "
                  f"{g.attrs['n_bad_rows']} unparsable")
            for k in g:
                print(f"    {k}: shape {g[k].shape}, {g[k].dtype}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("convert", help="pack trial CSVs into trial_data.h5")
    c.add_argument("paths", nargs="+", help="trial, session or root folders")
    c.add_argument("--keep-csv", action="store_true", help="don't delete CSVs after verification")
    c.add_argument("--dry-run", action="store_true", help="only report what would happen")
    c.add_argument("--min-age", type=float, default=300,
                   help="skip trials whose CSVs changed in the last N seconds (default 300)")
    c.add_argument("--log", default=None, help="append output to this file")
    i = sub.add_parser("info", help="show what is in a trial_data.h5")
    i.add_argument("path")
    e = sub.add_parser("export-csv", help="write the CSVs back from trial_data.h5")
    e.add_argument("trial_dir")
    e.add_argument("--out", default=None)
    a = ap.parse_args(argv)

    if a.cmd == "convert":
        if a.log:
            sys.stdout = open(os.path.expanduser(a.log), "a", buffering=1)
            sys.stderr = sys.stdout
            print(f"--- {datetime.datetime.now().isoformat(timespec='seconds')} convert {a.paths}")
        counts = convert_all(a.paths, delete_csv=not a.keep_csv, dry_run=a.dry_run, min_age_s=a.min_age)
        return 1 if counts.get("failed") or counts.get("conflict") else 0
    if a.cmd == "info":
        info(a.path)
        return 0
    if a.cmd == "export-csv":
        for p in export_csv(a.trial_dir, a.out):
            print(p)
        return 0


if __name__ == "__main__":
    sys.exit(main())
