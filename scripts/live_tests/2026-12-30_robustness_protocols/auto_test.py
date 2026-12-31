#!/usr/bin/env python3
"""Automatic live test for the 2026-12 work (no person needed, except the
questions at the start):

- LIDAR: 100 Hz publishing, header stamps, freshness, lidar/status
- clocks: Pi vs station (go_home checks scan age across the network)
- motor_control: command watchdog, zero command, speed 0, LIDAR bypass
- quarter turns: accepted, achieved angle, cancel, out of range
- Go To / Go Home: result topic, cancel, turn refused while Go Home runs
- cameras and fish detection (detected flag)
- writers: all start/stop, fish "detected" column, start-while-writing,
  HDF5 pack + verify + CSV delete, export back
- feeder queue, feeder busy while emptying, lights (only if you agree)

Run on the station PC with the robot in the room, GUI open but no trial
running:

    python3 scripts/live_tests/2026-12-30_robustness_protocols/auto_test.py

Options: --yes (answer yes to everything), or test-name words to run only
those tests (e.g. `lidar writer`).
"""
import math
import os
import re
import statistics
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import foma_test_lib as L  # noqa: E402

L.ensure_ros_env()

import rospy  # noqa: E402
from geometry_msgs.msg import Vector3, TwistStamped  # noqa: E402
from sensor_msgs.msg import LaserScan, CompressedImage  # noqa: E402
from std_msgs.msg import Bool, String as StringMsg, Int16MultiArray  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
from foma.srv import Float, String, Write, GoTo  # noqa: E402
from foma.msg import FomaLocation, TrialEvent  # noqa: E402

sys.path.insert(0, os.path.join(L.REPO, "src"))
from etc import trial_data  # noqa: E402

R = L.TestRun("robustness_protocols", "auto")
R.ros_up()
L.init_node("foma_live_test_auto")

P = lambda name, default=None: rospy.get_param(name, default)  # noqa: E731
STALE_STATION = float(P("/LIDAR_STALE_S_STATION", 0.1))
TEST_ROOT = os.path.expanduser("~/trial_output/_live_test_" + time.strftime("%Y%m%d_%H%M%S"))

drive_ok = R.ask("Is the area around the robot clear, so it may drive slowly, "
                 "turn in place and run Go To / Go Home?", default=False)
feed_ok = R.ask("May the test feed twice (food goes into the tank)?", default=False)
empty_ok = R.ask("May the test EMPTY the feeder (all food drops out: hold a cup "
                 "under it, or skip)?", default=False)
lights_ok = R.ask("May the test switch the room lights off and on?", default=False)

speed_l = L.Listener("motor_control/speed", TwistStamped)
rot_res = L.Listener("rotate/result", StringMsg)
rot_act = L.Listener("rotate/active", Bool)
gh_res = L.Listener("go_home/result", StringMsg)
gh_en = L.Listener("go_home/enabled", Bool)
time.sleep(1.0)


def mag(m):
    t = m.twist
    return math.hypot(t.linear.x, t.linear.y) + abs(t.angular.z)


def need_drive():
    if not drive_ok:
        raise L.Skip("driving not allowed (answered no)")


def need_trial_idle():
    """Don't fight a running trial."""
    mode = L.Listener("control/mode", StringMsg)
    time.sleep(0.3)
    last = mode.last()
    mode.close()
    if last and last[1].data in ("trial", "joystick"):
        raise L.Skip(f"control/mode is {last[1].data}: stop the trial / joystick first")


# ------------------------------------------------------------------ setup
def t_params():
    out = []
    for name, want in (("/LIDAR_STALE_S", 0.03), ("/LIDAR_STALE_S_STATION", 0.1),
                       ("/TRIAL_UP_AUTO_RESET_S", 30)):
        v = P(name)
        L.expect(v is not None, f"{name} missing from the parameter server")
        out.append(f"{name}={v}")
        if abs(float(v) - want) > 1e-9:
            R.note(f"{name}={v} (default in the repo is {want})")
    fields = P("/csv_writer_fish_location/fields")
    L.expect(fields and "detected" in fields, f"fish fields have no 'detected': {fields}")
    out.append(f"fish fields={fields}")
    return ", ".join(out)


def t_nodes():
    m = R.missing(L.STATION_NODES + L.PI_NODES)
    L.expect(not m, f"missing nodes: {m}")
    return f"{len(L.STATION_NODES + L.PI_NODES)} nodes up"


def t_versions():
    local, pi = R.local_commit(), R.pi_commit()
    R.note(f"station: {local}")
    R.note(f"pi:      {pi}")
    L.expect("unknown" not in pi, "could not read the Pi's commit over SSH")
    lh = local.split()[1] if len(local.split()) > 1 else local
    L.expect(lh in pi, f"station and Pi run different commits (station {lh}): "
             "the robot is not running the code under test")
    if "uncommitted" in local:
        raise L.Warn("station has uncommitted changes")
    return f"same commit {lh}"


def t_clock():
    if not R.pi_ssh:
        raise L.Skip("no Pi SSH address")
    # One SSH session, many short round trips: the SSH login time is not
    # in the measurement. Use the samples with the shortest round trip.
    import subprocess
    p = subprocess.Popen(["ssh", "-o", "BatchMode=yes", R.pi_ssh,
                          "while read x; do date +%s.%N; done"],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    samples = []
    try:
        for _ in range(25):
            t1 = time.time()
            p.stdin.write("x\n")
            p.stdin.flush()
            out = p.stdout.readline().strip()
            t2 = time.time()
            L.expect(out, "SSH date failed")
            samples.append((t2 - t1, float(out) - (t1 + t2) / 2))
    finally:
        p.kill()
    samples.sort()
    offs = [o for _, o in samples[:8]]
    R.note(f"round trips {samples[0][0] * 1000:.0f}-{samples[7][0] * 1000:.0f} ms used")
    off = statistics.median(offs)
    L.expect(abs(off) < 0.05, f"Pi clock is {off * 1000:+.0f} ms off the station "
             f"(go_home allows {STALE_STATION * 1000:.0f} ms scan age): sync the clocks (chrony/NTP)")
    if abs(off) > 0.02:
        raise L.Warn(f"Pi clock {off * 1000:+.0f} ms off the station")
    return f"Pi clock offset {off * 1000:+.1f} ms (SSH round trip included)"


# ------------------------------------------------------------------ LIDAR
def t_lidar_status():
    m = L.Listener("lidar/status", StringMsg).wait_for(lambda m: True, 3.0, since=0)
    L.expect(m is not None, "nothing on lidar/status (latched): lidar_node too old or down")
    L.expect(m.data == "ok", f"lidar/status = {m.data!r}, want 'ok'")
    return "ok"


def t_lidar_rate():
    hz, items = L.rate("lidar/scans", LaserScan, 5.0)
    L.expect(items, "no scans in 5 s")
    stamps = [m.header.stamp.to_sec() for _, m in items]
    L.expect(all(s > 0 for s in stamps), "scan with header stamp 0")
    back = sum(1 for a, b in zip(stamps, stamps[1:]) if b < a)
    L.expect(back == 0, f"{back} scans with a stamp older than the one before")
    gaps = [b - a for (a, _), (b, _) in zip(items, items[1:])]
    worst = max(gaps) if gaps else 0
    same = sum(1 for a, b in zip(stamps, stamps[1:]) if b == a)
    R.note(f"rate {hz:.1f} Hz, largest arrival gap {worst * 1000:.0f} ms, "
           f"{same}/{len(stamps) - 1} repeats of the same stamp")
    L.expect(85 <= hz <= 115, f"rate {hz:.1f} Hz, want about 100")
    if worst > 0.1:
        raise L.Warn(f"{hz:.1f} Hz but one gap of {worst * 1000:.0f} ms (network?)")
    return f"{hz:.1f} Hz, stamps rising, max gap {worst * 1000:.0f} ms"


def t_lidar_age():
    _, items = L.rate("lidar/scans", LaserScan, 3.0)
    L.expect(items, "no scans")
    ages = sorted(a - m.header.stamp.to_sec() for a, m in items)
    med = statistics.median(ages)
    p95 = ages[int(len(ages) * 0.95) - 1]
    stale = sum(1 for x in ages if x > STALE_STATION) / len(ages)
    L.expect(med < STALE_STATION, f"median scan age {med * 1000:.0f} ms >= "
             f"LIDAR_STALE_S_STATION {STALE_STATION * 1000:.0f} ms: go_home would stop")
    if stale > 0.02:
        raise L.Warn(f"{stale:.0%} of scans older than {STALE_STATION * 1000:.0f} ms at arrival")
    return f"age at station: median {med * 1000:.0f} ms, p95 {p95 * 1000:.0f} ms (includes clock offset)"


def t_lidar_blocked():
    hz, _ = L.rate("lidar/blocked", Int16MultiArray, 2.0)
    L.expect(hz > 5, f"lidar/blocked at {hz:.1f} Hz")
    return f"{hz:.0f} Hz"


# ------------------------------------------------------------------ motor control
def t_speed_rate():
    t = time.time()
    time.sleep(3.0)
    n = len(speed_l.since(t))
    hz = n / 3.0
    L.expect(40 <= hz <= 60, f"motor_control/speed at {hz:.1f} Hz, want 50")
    return f"{hz:.1f} Hz"


def t_bypass():
    lst = L.Listener("motor_control/lidar_bypassed", Bool)
    try:
        L.call("motor_control/bypass_lidar", SetBool, True)
        m = lst.wait_for(lambda m: m.data is True, 2.0, since=0)
        L.expect(m is not None, "lidar_bypassed did not become True")
    finally:
        t_off = time.time()
        L.call("motor_control/bypass_lidar", SetBool, False)
    m = lst.wait_for(lambda m: m.data is False, 2.0, since=t_off - 0.05)
    lst.close()
    L.expect(m is not None, "lidar_bypassed did not go back to False")
    return "bypass on/off reported on motor_control/lidar_bypassed"


def drive(vec, seconds, hz=20):
    end = time.time() + seconds
    while time.time() < end:
        L.pub("motor_control/vector", Vector3, Vector3(*vec))
        time.sleep(1.0 / hz)


def first_zero_after(t, timeout):
    m = speed_l.wait_for(lambda m: mag(m) < 1e-6, timeout, since=t)
    return None if m is None else m.header.stamp.to_sec()


def t_drive_and_watchdog():
    need_drive()
    need_trial_idle()
    L.call("motor_control/set_mode", String, "idle")
    L.call("motor_control/set_speed", Float, 0.3)
    t = time.time()
    drive((0, 1, 0), 1.0)                          # forward, 1 s
    peak = max((mag(m) for _, m in speed_l.since(t)), default=0)
    t_stop = time.time()                           # stop sending: watchdog
    zero = first_zero_after(t_stop, 3.0)
    L.call("motor_control/set_speed", Float, 0.0)
    if peak < 1e-3:
        raise L.Warn("no motion output while commanding forward: LIDAR blocking "
                     "(wall within the safety distance?)")
    L.expect(zero is not None, "output never reached zero within 3 s after commands stopped")
    dt = zero - t_stop
    L.expect(dt < 2.0, f"stopped {dt:.2f} s after the last command (want < 2 s: 1 s fresh + ramp)")
    return f"peak output {peak:.2f}, stopped {dt:.2f} s after commands stopped"


def t_zero_command():
    need_drive()
    need_trial_idle()
    L.call("motor_control/set_speed", Float, 0.3)
    drive((0, 1, 0), 0.8)
    t = time.time()
    drive((0, 0, 0), 0.1)
    zero = first_zero_after(t, 2.0)
    L.call("motor_control/set_speed", Float, 0.0)
    L.expect(zero is not None, "no zero output within 2 s of a zero command")
    dt = zero - t
    L.expect(dt < 1.0, f"zero command took {dt:.2f} s (ramp should be ~0.67 s max)")
    return f"zero after {dt:.2f} s"


def t_speed_zero():
    need_drive()
    need_trial_idle()
    L.call("motor_control/set_speed", Float, 0.0)
    t = time.time()
    drive((0, 1, 0), 1.0)
    bad = [mag(m) for _, m in speed_l.since(t) if mag(m) > 1e-6]
    L.expect(not bad, f"speed 0 but output {max(bad, default=0):.3f} (heading hold must be off at 0)")
    return "speed 0: wheels output stayed 0 while commanding forward"


def parse_rot(text):
    m = re.match(r"(\w+): ([-+\d.]+) deg requested, ([-+\d.]+) achieved", text)
    return (m.group(1), float(m.group(2)), float(m.group(3))) if m else None


def turn(quarters, timeout=30):
    L.call("motor_control/set_speed", Float, 1.0)
    t = time.time()
    resp = L.call("rotate/quarter_turns", Float, float(quarters))
    L.expect(resp.result, f"quarter turn {quarters} refused: "
             f"{(rot_res.last() or (0, StringMsg('?')))[1].data}")
    m = rot_res.wait_for(lambda m: parse_rot(m.data) is not None, timeout, since=t)
    L.expect(m is not None, f"no rotate/result within {timeout}s")
    return parse_rot(m.data), m.data


def t_turn():
    need_drive()
    need_trial_idle()
    (st, req, ach), text = turn(1)
    R.note(text)
    L.expect(st == "success", f"result {text!r}")
    L.expect(abs(abs(ach) - 90) < 15, f"achieved {ach:+.1f} deg for a quarter turn")
    (st2, _, ach2), text2 = turn(-1)
    R.note(text2)
    L.expect(st2 == "success", f"turn back: {text2!r}")
    return f"+1: {ach:+.1f} deg, -1: {ach2:+.1f} deg"


def t_turn_cancel():
    need_drive()
    need_trial_idle()
    L.call("motor_control/set_speed", Float, 1.0)
    t = time.time()
    L.expect(L.call("rotate/quarter_turns", Float, 2.0).result, "turn refused")
    time.sleep(0.8)
    L.call("rotate/quarter_turns", Float, 0.0)
    m = rot_res.wait_for(lambda m: m.data.startswith("cancelled"), 5.0, since=t)
    L.expect(m is not None, "no 'cancelled' result after quarter_turns 0")
    a = rot_act.wait_for(lambda m: m.data is False, 3.0, since=t)
    L.expect(a is not None, "rotate/active stayed True")
    zero = first_zero_after(time.time(), 2.0)
    L.expect(zero is not None, "wheels still commanded after cancel")
    return m.data


def t_turn_reject():
    t = time.time()
    r = L.call("rotate/quarter_turns", Float, 99.0)
    L.expect(not r.result, "99 quarter turns was accepted")
    m = rot_res.wait_for(lambda m: m.data.startswith("rejected"), 2.0, since=t)
    return m.data if m else "refused (no result text)"


# ------------------------------------------------------------------ go to / go home
def t_location():
    hz, items = L.rate("localization/location", FomaLocation, 3.0)
    L.expect(hz > 3, f"localization/location at {hz:.1f} Hz: is the robot visible to the room camera?")
    w = items[-1][1].world
    # The node repeats the last position while the robot is not detected
    # (world.z = 0), so the rate alone proves nothing.
    seen = sum(m.world.z > 0.5 for _, m in items) / len(items)
    where = f"({w.x:.2f}, {w.y:.2f}), detected in {seen:.0%} of frames"
    L.expect(seen >= 0.5, f"room camera does not see the robot: last known {where}")
    L.expect(0 <= w.x <= 1 and 0 <= w.y <= 1, f"position outside the room: {where}")
    return f"{hz:.1f} Hz, robot at {where}"


def wait_gh(kind, t, timeout):
    m = gh_res.wait_for(lambda m: m.data.startswith(kind), timeout, since=t)
    L.expect(m is not None, f"no {kind} result within {timeout}s")
    return m.data


def t_goto():
    need_drive()
    need_trial_idle()
    t = time.time()
    r = L.call("/go_home/go_to", GoTo, 0.5, 0.5, "")
    L.expect(r.success, f"go_to refused: {r.message}")
    text = wait_gh("go_to", t, 120)
    L.expect("success" in text.split()[1], text)
    return f"target ({r.x:.2f}, {r.y:.2f}): {text}"


def t_goto_cancel():
    need_drive()
    need_trial_idle()
    t = time.time()
    r = L.call("/go_home/go_to", GoTo, 0.3, 0.3, "")
    L.expect(r.success, f"go_to refused: {r.message}")
    time.sleep(2.0)
    L.call("/go_home/enable", SetBool, False)
    text = wait_gh("go_to", t, 10)
    L.expect("cancel" in text, f"want cancelled, got {text!r}")
    e = gh_en.wait_for(lambda m: m.data is False, 3.0, since=t)
    L.expect(e is not None, "go_home/enabled did not go False")
    return text


def t_turn_refused_during_go_home():
    need_drive()
    need_trial_idle()
    t = time.time()
    L.call("/go_home/enable", SetBool, True)
    time.sleep(1.0)
    r = L.call("rotate/quarter_turns", Float, 1.0)
    try:
        L.expect(not r.result, "quarter turn accepted while Go Home runs")
        m = rot_res.wait_for(lambda m: "go_home" in m.data, 2.0, since=t)
        return m.data if m else "refused"
    finally:
        L.call("/go_home/enable", SetBool, False)


def t_go_home():
    need_drive()
    need_trial_idle()
    t = time.time()
    L.call("/go_home/enable", SetBool, True)
    text = wait_gh("go_home", t, 180)
    L.expect("success" in text.split()[1], text)
    return text


# ------------------------------------------------------------------ cameras
def t_fish_camera():
    hz, _ = L.rate("fish_camera/image", CompressedImage, 4.0)
    L.expect(hz >= 15, f"fish_camera/image {hz:.1f} fps, want ~20")
    return f"{hz:.1f} fps"


def t_ceiling_camera():
    hz, _ = L.rate("ceiling_camera/image", CompressedImage, 4.0)
    L.expect(hz >= 8, f"ceiling_camera/image {hz:.1f} fps")
    return f"{hz:.1f} fps"


def t_fish_detection():
    hz, items = L.rate("fish_detection/state", TwistStamped, 4.0)
    L.expect(items, "nothing on fish_detection/state")
    det = sum(1 for _, m in items if m.twist.linear.z == 1)
    frac = det / len(items)
    if det == 0:
        raise L.Warn(f"{hz:.1f} Hz but no detection flagged (linear.z=1): is the fish visible?")
    return f"{hz:.1f} Hz, fish detected in {frac:.0%}"


# ------------------------------------------------------------------ writers / HDF5
WRITERS = ["csv_writer_foma_location", "csv_writer_fish_location", "csv_writer_foma_speed",
           "csv_writer_lidar", "room_recorder", "video_writer_foma", "video_writer_room_map",
           "event_writer"]


def writers(cmd, folder):
    bad = []
    for w in WRITERS:
        try:
            r = L.call(f"{w}/write", Write, cmd, folder, rospy.Time.now(), timeout=5)
            if not r.success:
                bad.append(w)
        except Exception as e:
            bad.append(f"{w} ({e})")
    return bad


def files(folder):
    return {f: os.path.getsize(os.path.join(folder, f)) for f in os.listdir(folder)} \
        if os.path.isdir(folder) else {}


def t_writers():
    need_trial_idle()
    folder = os.path.join(TEST_ROOT, "trial_1")
    os.makedirs(folder, exist_ok=True)
    bad = writers("start", folder)
    L.expect(not bad, f"start failed: {bad}")
    time.sleep(1.0)
    L.pub("trial_events", TrialEvent, TrialEvent(stamp=rospy.Time.now(),
                                                event_type="live_test", details="auto_test"))
    time.sleep(8.0)
    bad = writers("stop", folder)
    L.expect(not bad, f"stop failed: {bad}")
    time.sleep(3.0)
    f = files(folder)
    R.note(f"files: {f}")
    want = ["foma_location.csv", "fish_location.csv", "foma_speed.csv", "lidar_scans.csv",
            "trial_events.csv", "foma_video.mp4", "room_map.mp4"]
    missing = [w for w in want if f.get(w, 0) == 0]
    L.expect(not missing, f"missing or empty: {missing}")
    head = open(os.path.join(folder, "fish_location.csv")).readline().strip()
    L.expect("detected" in head, f"fish_location.csv header {head!r} has no 'detected'")
    rhead = open(os.path.join(folder, "foma_location.csv")).readline().strip()
    L.expect("detected" in rhead, f"foma_location.csv header {rhead!r} has no 'detected'")
    ev = open(os.path.join(folder, "trial_events.csv")).read()
    L.expect("live_test" in ev, "test event not in trial_events.csv")
    room = [k for k in f if k.startswith("room_video")]
    if not room or not any(f[k] > 0 for k in room):
        raise L.Warn("all CSV/video files OK, but no room_video*.mp4 (RTSP recorder)")
    return f"{len(f)} files, fish header {head!r}"


def t_writers_restart():
    """Start into a new folder while still writing: the first trial must be
    closed cleanly and the second must record."""
    need_trial_idle()
    a, b = os.path.join(TEST_ROOT, "trial_2"), os.path.join(TEST_ROOT, "trial_3")
    os.makedirs(a, exist_ok=True)
    os.makedirs(b, exist_ok=True)
    L.expect(not writers("start", a), "start a failed")
    time.sleep(4.0)
    L.expect(not writers("start", b), "start b (while writing a) failed")
    time.sleep(4.0)
    L.expect(not writers("stop", b), "stop failed")
    time.sleep(3.0)
    out = []
    for folder in (a, b):
        f = files(folder)
        empty = [k for k in ("foma_speed.csv", "foma_video.mp4", "trial_events.csv")
                 if f.get(k, 0) == 0]
        L.expect(not empty, f"{os.path.basename(folder)}: missing/empty {empty}")
        out.append(f"{os.path.basename(folder)} {len(f)} files")
    try:
        import cv2
        for folder in (a, b):
            cap = cv2.VideoCapture(os.path.join(folder, "foma_video.mp4"))
            n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
            ok, _ = cap.read()
            cap.release()
            L.expect(ok and n > 0, f"{os.path.basename(folder)}/foma_video.mp4 not readable")
            out.append(f"{os.path.basename(folder)} video {n} frames")
    except ImportError:
        out.append("cv2 missing: videos not opened")
    return ", ".join(out)


def t_hdf5():
    folder = os.path.join(TEST_ROOT, "trial_1")
    if not os.path.isdir(folder):
        R.note("no recording from the writers test (resumed run): recording one now")
        t_writers()
    rows_before = {}
    for name in ("foma_speed.csv", "fish_location.csv", "trial_events.csv"):
        p = os.path.join(folder, name)
        if os.path.exists(p):
            rows_before[name] = sum(1 for _ in open(p)) - 1
    log = []
    st, msg = trial_data.convert_trial(folder, delete_csv=True, min_age_s=0, log=log.append)
    for line in log:
        R.note(line)
    L.expect(st == "converted", f"convert: {st}: {msg}")
    h5 = os.path.join(folder, "trial_data.h5")
    L.expect(os.path.exists(h5), "no trial_data.h5")
    left = [f for f in os.listdir(folder) if f.endswith(".csv")]
    L.expect(not left, f"CSVs not deleted after verify: {left}")
    out = os.path.join(TEST_ROOT, "export")
    trial_data.export_csv(folder, out)
    for name, n in rows_before.items():
        p = os.path.join(out, name)
        L.expect(os.path.exists(p), f"export has no {name}")
        m = sum(1 for _ in open(p)) - 1
        L.expect(m == n, f"{name}: {n} rows before, {m} after export")
    return f"packed, verified, CSVs deleted, export rows match {rows_before}"


# ------------------------------------------------------------------ feeder / lights
def t_feeder_queue():
    if not feed_ok:
        raise L.Skip("feeding not allowed (answered no)")
    res = [None, None]
    times = [None, None]

    def one(i):
        t = time.time()
        res[i] = L.call("fish_feeder/feed", Trigger, timeout=5)
        times[i] = time.time() - t
    th = [threading.Thread(target=one, args=(i,)) for i in (0, 1)]
    for x in th:
        x.start()
        time.sleep(0.05)
    for x in th:
        x.join(60)
    L.expect(all(r is not None for r in res), "a feed call did not return")
    L.expect(all(r.success for r in res), f"feed failed: {[r.message for r in res]}")
    return f"two feeds both succeeded ({times[0]:.1f} s, {times[1]:.1f} s)"


def t_feeder_empty_refuses():
    if not empty_ok:
        raise L.Skip("emptying not allowed (answered no)")
    r = L.call("fish_feeder/empty", Trigger, timeout=5)
    L.expect(r.success, f"empty refused: {r.message}")
    time.sleep(0.3)
    f = L.call("fish_feeder/feed", Trigger, timeout=5)
    b = L.call("fish_feeder/reverse", Trigger, timeout=5)
    e = L.call("fish_feeder/empty", Trigger, timeout=5)
    R.note(f"during empty: feed={f.success} {f.message!r}, reverse={b.success} "
           f"{b.message!r}, empty again={e.success} {e.message!r}")
    L.expect(not f.success and "empty" in f.message.lower(), "feed was not refused while emptying")
    L.expect(not b.success, "reverse was not refused while emptying")
    L.expect(not e.success, "a second empty was accepted")
    time.sleep(15)                      # let the disc finish its turn
    return "feed, reverse and a second empty all refused while emptying"


def t_lights():
    if not lights_ok:
        raise L.Skip("lights not allowed (answered no)")
    r0 = L.call("light_dimmer/change", Float, 0.0)
    time.sleep(2.0)
    r1 = L.call("light_dimmer/change", Float, 255.0)
    L.expect(r0.result and r1.result, f"dimmer results off={r0.result} on={r1.result}")
    return "off and on accepted (check by eye that they really changed)"


def t_lights_reconnect():
    if not lights_ok:
        raise L.Skip("lights not allowed (answered no)")
    try:
        r = L.call("light_dimmer/reconnect", Trigger, timeout=3)
    except Exception:
        raise L.Skip("no light_dimmer/reconnect service: station code too old")
    L.expect(r.success, f"reopen failed: {r.message}")
    time.sleep(0.5)
    r0 = L.call("light_dimmer/change", Float, 0.0)
    time.sleep(2.0)
    r1 = L.call("light_dimmer/change", Float, 255.0)
    L.expect(r0.result and r1.result, f"after reopen: off={r0.result} on={r1.result}")
    return "port reopened (Arduino rebooted), off and on accepted (check by eye)"


def t_lidar_reconnect():
    st = L.Listener("lidar/status", StringMsg)
    t0 = time.time()
    try:
        r = L.call("lidar/reconnect", Trigger, timeout=3)
    except Exception:
        st.close()
        raise L.Skip("no lidar/reconnect service: Pi code too old")
    try:
        L.expect(r.success, f"refused: {r.message}")
        down = st.wait_for(lambda m: m.data == "reconnecting", 5.0, since=t0)
        L.expect(down is not None, "status never went to 'reconnecting'")
        t1 = time.time()
        up = st.wait_for(lambda m: m.data == "ok", 20.0, since=t1)
        L.expect(up is not None, "status not back to 'ok' within 20 s after the reset")
        took = time.time() - t0
    finally:
        st.close()
    _, items = L.rate("lidar/scans", LaserScan, 2.0)
    L.expect(items, "no scans after the reset")
    age = statistics.median(a - m.header.stamp.to_sec() for a, m in items)
    L.expect(age < STALE_STATION, f"scans stale after reset: median age {age * 1000:.0f} ms")
    return f"reset and reopened, ok again after {took:.1f} s, scan age {age * 1000:.0f} ms"


# ------------------------------------------------------------------ run
tests = [
    ("setup: parameters", t_params, 10),
    ("setup: all nodes up", t_nodes, 10),
    ("setup: same commit station/Pi", t_versions, 30),
    ("setup: Pi clock vs station", t_clock, 60),
    ("lidar: status topic ok", t_lidar_status, 10),
    ("lidar: 100 Hz, stamps rising", t_lidar_rate, 20),
    ("lidar: scan age at station", t_lidar_age, 20),
    ("lidar: blocked topic", t_lidar_blocked, 10),
    ("motor: speed topic 50 Hz", t_speed_rate, 10),
    ("motor: LIDAR bypass on/off", t_bypass, 15),
    ("motor: drive + command watchdog", t_drive_and_watchdog, 20),
    ("motor: zero command stops", t_zero_command, 20),
    ("motor: speed 0 keeps wheels still", t_speed_zero, 20),
    ("turn: quarter turn +1 / -1", t_turn, 80),
    ("turn: cancel with 0", t_turn_cancel, 30),
    ("turn: 99 quarters refused", t_turn_reject, 10),
    ("goto: localization rate", t_location, 10),
    ("goto: Go To (0.5, 0.5)", t_goto, 140),
    ("goto: Go To cancelled", t_goto_cancel, 30),
    ("goto: turn refused during Go Home", t_turn_refused_during_go_home, 20),
    ("goto: Go Home", t_go_home, 200),
    ("camera: fish camera fps", t_fish_camera, 15),
    ("camera: ceiling camera fps", t_ceiling_camera, 15),
    ("camera: fish detection flag", t_fish_detection, 15),
    ("writer: all writers + detected column", t_writers, 60),
    ("writer: start while writing", t_writers_restart, 60),
    ("writer: HDF5 pack/verify/export", t_hdf5, 120),
    ("feeder: two feeds queued", t_feeder_queue, 90),
    ("feeder: busy while emptying", t_feeder_empty_refuses, 60),
    ("lights: off/on", t_lights, 15),
    ("lights: port reopen then off/on", t_lights_reconnect, 20),
    ("lidar: reset + reconnect", t_lidar_reconnect, 40),
]

R.plan(tests)
try:
    for name, fn, timeout in tests:
        R.test(name, fn, timeout)
        R.make_safe(quiet=True)
finally:
    for lst in (speed_l, rot_res, rot_act, gh_res, gh_en):
        lst.close()
    if os.path.isdir(TEST_ROOT):
        R.say(f"Test recordings kept in {TEST_ROOT} (delete when done).")
    R.finish()
