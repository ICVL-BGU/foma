#!/usr/bin/env python3
"""Operator live test for the 2026-12 work: steps that need a person.
The script shows one instruction at a time and checks the result itself on
ROS topics where it can. Press Enter at a question to accept the default;
type 's' at a step to skip it.

Covers:
- protocol setup at Start: lights during setup, drive to start position,
  rotate, lights for the fish, fish gets control
- feed while the fish drives hands control back to the program
- time-up popup: Snooze, and automatic Reset after 30 s
- Reset starts the next trial with its own setup
- Pause during setup stops it; Continue runs it again
- gamepad X takes and gives back control
- single cyan arrow on the fish video (double-arrow fix)
- LIDAR unplug: lidar/status, GUI LIDAR row, reconnect
- room camera reconnect
- HDF5 packing of the session after the GUI closes

Run on the station PC with the robot in the room and the GUI open (no
trial running):

    python3 scripts/live_tests/2026-12-30_robustness_protocols/operator_test.py
"""
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import foma_test_lib as L  # noqa: E402

L.ensure_ros_env()

import rospy  # noqa: E402
from std_msgs.msg import Bool, String as StringMsg  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from foma.msg import TrialEvent  # noqa: E402

sys.path.insert(0, os.path.join(L.REPO, "src"))
from etc import trial_data  # noqa: E402

R = L.TestRun("robustness_protocols", "operator")
L.init_node("foma_live_test_operator")
R.ros_up()

events = L.Listener("trial_events", TrialEvent)
mode = L.Listener("control/mode", StringMsg)
gh_res = L.Listener("go_home/result", StringMsg)
gh_en = L.Listener("go_home/enabled", Bool)
rot_res = L.Listener("rotate/result", StringMsg)
lidar_status = L.Listener("lidar/status", StringMsg)
time.sleep(1.0)

AUTO_RESET = int(rospy.get_param("/TRIAL_UP_AUTO_RESET_S", 30))


class Step:
    """Show an instruction; the operator presses Enter when done (or 's')."""

    def __init__(self, text):
        R.say("")
        R.say("*" * 78)
        for line in text.strip().splitlines():
            R.say("  " + line.strip())
        R.say("*" * 78)

    @staticmethod
    def wait_enter(text="Press Enter when done, or s + Enter to skip:"):
        ans = "" if R.yes else R.prompt(text)
        if ans.lower().startswith("s"):
            raise L.Skip("skipped by the operator")


def instruct(text, wait=True):
    Step(text)
    if wait:
        Step.wait_enter()


def ev(kind, timeout, since, details=None):
    return events.wait_for(lambda m: m.event_type == kind and
                           (details is None or details in m.details), timeout, since)


def ev_list(since):
    return [(round(a - since, 1), m.event_type, m.details) for a, m in events.since(since)]


def bg_wait(fn):
    """Run a wait in the background while the operator acts: returns join()."""
    box = {}
    th = threading.Thread(target=lambda: box.setdefault("r", fn()), daemon=True)
    th.start()

    def join(timeout):
        th.join(timeout)
        return box.get("r")
    return join


# ------------------------------------------------------------------ tests
def t_protocol_setup():
    instruct("""
        In the GUI: Protocols -> New. Set:
          Name: live_test   Trial cap (s): 60
          Start position: center
          Rotate before the trial: ON, steps quarter, direction cw, count 1
          Lights during setup: off     Lights for the fish: on
        Save it (it becomes the active protocol).
        Put the robot somewhere away from the centre.""")
    t = time.time()
    instruct("""
        Press Start -> New Session, subject id: live_test.
        Then watch: lights off, robot drives to the centre, turns a quarter
        clockwise, lights on, the fish drives. Do not press anything else.""",
             wait=False)
    need = ["trial_start", "setup_start", "light_control", "reset_return",
            "reset_rotation", "fish_control_start"]
    got = ev("fish_control_start", 240, t)
    seq = ev_list(t)
    for line in seq:
        R.note(f"event {line}")
    L.expect(got is not None, "fish never got control within 240 s")
    kinds = [k for _, k, _ in seq]
    missing = [k for k in need if k not in kinds]
    L.expect(not missing, f"missing events: {missing}")
    order = [kinds.index(k) for k in need]
    L.expect(order == sorted(order), f"events out of order: {kinds}")
    lights = [d for _, k, d in seq if k == "light_control"]
    L.expect(any("state:off" in d for d in lights) and any("trial_state:on" in d for d in lights),
             f"light events {lights}")
    gh = [m.data for a, m in gh_res.since(t)]
    rr = [m.data for a, m in rot_res.since(t) if "achieved" in m.data]
    R.note(f"go_home results: {gh}; rotate results: {rr}")
    L.expect(any(g.startswith("go_home success") for g in gh), f"Go Home did not succeed: {gh}")
    L.expect(any(r.startswith("success") for r in rr), f"turn did not succeed: {rr}")
    m = mode.last()
    L.expect(m and m[1].data == "trial", f"control/mode {m[1].data if m else None}, want trial")
    if not R.ask("Did the lights go off during setup and on when the fish took over?"):
        raise AssertionError("operator: lights did not change as expected")
    return f"setup sequence OK in {seq[-1][0]:.0f} s"


def t_single_arrow():
    instruct("""
        Watch the fish video in the GUI for ~20 s while the fish drives.""")
    L.expect(R.ask("Is there only ONE cyan speed arrow at any time (never two)?"),
             "operator saw two arrows")
    return "one arrow"


def t_feed_ends_control():
    t = time.time()
    instruct("""
        While the fish drives: press Feed once (GUI or gamepad).""", wait=False)
    e = ev("fish_control_end", 60, t)
    L.expect(e is not None, "no fish_control_end event within 60 s of the request")
    m = mode.wait_for(lambda m: m.data == "idle", 3, since=t)
    L.expect(m is not None, "control/mode did not go idle")
    fed = ev("feeding", 1, t)
    return f"fish_control_end; mode idle{'; feeding logged' if fed else ''}"


def t_snooze():
    t = time.time()
    instruct(f"""
        Wait for the 'Trial Time Up' popup (protocol cap 60 s, may already
        be close). When it shows, press 'Snooze +1 min' within {AUTO_RESET} s.""",
             wait=False)
    up = ev("trial_time_up", 120, t)
    L.expect(up is not None, "no trial_time_up within 120 s")
    s = ev("trial_time_up_snooze", AUTO_RESET + 5, t)
    L.expect(s is not None, "no Snooze event")
    r = ev("trial_time_up_reset", AUTO_RESET + 10, time.time())
    L.expect(r is None, "trial was reset although Snooze was pressed")
    return s.details


def t_auto_reset():
    t = time.time()
    instruct(f"""
        Wait for the next 'Trial Time Up' popup (about 1 min).
        Do NOT press anything on it: it should reset by itself after {AUTO_RESET} s.
        When the notes dialog opens, press Skip.""", wait=False)
    up = ev("trial_time_up", 120, t)
    L.expect(up is not None, "no trial_time_up within 120 s")
    tu = time.time()
    r = ev("trial_time_up_reset", AUTO_RESET + 10, tu)
    L.expect(r is not None, f"no automatic reset within {AUTO_RESET + 10} s")
    dt = time.time() - tu
    stop = ev("trial_stop", 5, tu)
    L.expect(stop is not None, "no trial_stop after the automatic reset")
    nxt = ev("setup_start", 120, tu)
    L.expect(nxt is not None, "next trial's setup did not start (notes dialog still open?)")
    fish = ev("fish_control_start", 240, tu)
    L.expect(fish is not None, "next trial: fish never got control")
    return f"auto reset ~{dt:.0f} s after time-up; next trial set up and fish drives"


def t_reset_next_trial():
    t = time.time()
    instruct("""
        Press Reset now. When the notes dialog opens, press Skip.""", wait=False)
    stop = ev("trial_stop", 60, t)
    L.expect(stop is not None, "no trial_stop")
    start = ev("trial_start", 120, t)
    L.expect(start is not None, "no new trial_start after Reset")
    fish = ev("fish_control_start", 240, t)
    L.expect(fish is not None, "fish never got control in the new trial")
    return f"{stop.details} -> {start.details}"


def t_pause_during_setup():
    t = time.time()
    instruct("""
        Press Reset, press Skip on the notes dialog, and as soon as the robot
        starts driving to the centre, press Pause.""", wait=False)
    s = ev("setup_start", 120, t)
    L.expect(s is not None, "no setup_start")
    s_t = time.time() - 1.0
    c = ev("reset_sequence", 60, t, "cancelled")
    L.expect(c is not None, "setup not cancelled by Pause")
    e = gh_en.wait_for(lambda m: m.data is False, 5, since=t)
    L.expect(e is not None, "go_home/enabled stayed True after Pause")
    time.sleep(2)
    early = ev("fish_control_start", 0.1, s_t)
    L.expect(early is None, "fish got control although the setup was paused")
    t2 = time.time()
    instruct("Press Continue.", wait=False)
    s2 = ev("setup_start", 60, t2)
    L.expect(s2 is not None, "Continue did not run the setup again")
    fish2 = ev("fish_control_start", 240, t2)
    L.expect(fish2 is not None, "fish never got control after Continue")
    return "Pause cancelled the setup; Continue set up again and gave the fish control"


def t_joystick():
    t = time.time()
    instruct("""
        Press X on the gamepad (take control), drive a little, then press X
        again (give control back).""", wait=False)
    j = mode.wait_for(lambda m: m.data == "joystick", 60, since=t)
    L.expect(j is not None, "control/mode never became joystick")
    back = mode.wait_for(lambda m: m.data in ("trial", "manual", "idle"), 60, since=time.time())
    L.expect(back is not None, "control was not given back")
    return f"joystick -> {back.data}"


def t_lidar_unplug():
    t = time.time()
    instruct("""
        Unplug the LIDAR USB cable on the robot, wait 5 s, plug it back in.
        Meanwhile look at the GUI's LIDAR status row.""", wait=False)
    lost = lidar_status.wait_for(lambda m: m.data in ("sensor_lost", "reconnecting"), 90, since=t)
    L.expect(lost is not None, "lidar/status never left 'ok' while unplugged")
    tl = time.time()
    ok = lidar_status.wait_for(lambda m: m.data == "ok", 60, since=tl)
    seq = [m.data for _, m in lidar_status.since(t)]
    R.note(f"lidar/status sequence: {seq}")
    L.expect(ok is not None, "lidar/status did not return to 'ok' within 60 s of replugging")
    L.expect(R.ask("Did the GUI LIDAR row show the problem and then OK again?"),
             "operator: GUI LIDAR row wrong")
    return " -> ".join(seq)


def t_ceiling_reconnect():
    t = time.time()
    instruct("""
        Unplug the room camera's network (or power) cable for 10 s, then
        plug it back in. (Skip with s if that is not practical.)""", wait=False)
    lst = L.Listener("ceiling_camera/image", CompressedImage)
    try:
        gap_start = None
        end = time.time() + 180
        while time.time() < end:
            last = lst.last()
            now = time.time()
            if gap_start is None and (last is None or now - last[0] > 3) and now - t > 3:
                gap_start = now
                R.note("room camera frames stopped")
            if gap_start and last and last[0] > gap_start:
                return f"frames back {last[0] - gap_start:.0f} s after they stopped"
            time.sleep(0.5)
        L.expect(gap_start is not None, "frames never stopped (cable not unplugged?)")
        raise AssertionError("room camera did not come back within 180 s")
    finally:
        lst.close()


def t_hdf5_after_close():
    instruct("""
        End the session: Pause, then Close the GUI (Close starts the
        post-processing). Then wait about 2 minutes before pressing Enter.""")
    root = os.path.expanduser("~/trial_output")
    sessions = sorted((d for d in os.listdir(root) if d.endswith("-live_test")),
                      key=lambda d: os.path.getmtime(os.path.join(root, d)))
    L.expect(sessions, "no *-live_test session folder")
    sess = os.path.join(root, sessions[-1])
    trials = sorted(d for d in os.listdir(sess) if d.startswith("trial_"))
    report = []
    for tr in trials:
        folder = os.path.join(sess, tr)
        h5 = os.path.join(folder, "trial_data.h5")
        csvs = [f for f in os.listdir(folder) if f.endswith(".csv")]
        problems = trial_data.verify(h5, folder) if os.path.exists(h5) and csvs else []
        report.append(f"{tr}: h5={'yes' if os.path.exists(h5) else 'no'} csv_left={len(csvs)}"
                      + (f" problems={problems}" if problems else ""))
    for line in report:
        R.note(line)
    L.expect(all("h5=yes" in r for r in report), "some trials were not packed into trial_data.h5")
    if any("csv_left=0" not in r for r in report):
        raise L.Warn("packed, but CSVs remain in some trials (post-process waits 60 s; run again later?)")
    for f in ("protocol.json", "session_events.csv"):
        L.expect(os.path.exists(os.path.join(sess, f)), f"session has no {f}")
    return f"{len(trials)} trials packed; protocol.json and session_events.csv present"


tests = [
    ("protocol: setup at Start", t_protocol_setup, 400),
    ("gui: single speed arrow", t_single_arrow, 300),
    ("feed: ends fish control", t_feed_ends_control, 120),
    ("time-up: Snooze keeps the trial", t_snooze, 240),
    ("time-up: automatic Reset + next trial", t_auto_reset, 500),
    ("reset: starts the next trial", t_reset_next_trial, 400),
    ("pause: during setup, Continue redoes it", t_pause_during_setup, 500),
    ("joystick: X takes and gives back", t_joystick, 150),
    ("lidar: unplug and reconnect", t_lidar_unplug, 300),
    ("camera: room camera reconnect", t_ceiling_reconnect, 300),
    ("hdf5: session packed after Close", t_hdf5_after_close, 900),
]

try:
    for name, fn, timeout in tests:
        R.test(name, fn, timeout)
finally:
    for lst in (events, mode, gh_res, gh_en, rot_res, lidar_status):
        lst.close()
    R.finish()
