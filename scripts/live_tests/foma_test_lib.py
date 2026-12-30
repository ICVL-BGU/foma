#!/usr/bin/env python3
"""Shared helpers for FOMA live tests (see AGENTS.md, "Live test scripts").

Run the test scripts on the station PC, with the robot in the room. The
helpers here:

- re-run the script inside a sourced ROS environment if needed,
- check roscore and the nodes, and offer to start station.launch locally
  and foma.launch on the Pi over SSH (address from FOMA_PI_SSH or a prompt),
- run every test in its own try/timeout and log PASS / FAIL / WARN / SKIP,
- always leave the robot safe on exit, Ctrl-C or crash,
- write ~/foma_logs/tests/<date>_<topic>_<kind>.log with a summary at the end.
"""
import atexit
import datetime
import json
import os
import signal
import shlex
import subprocess
import sys
import threading
import time
import traceback

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
import foma_system  # noqa: E402

ROS_SETUP = ["/opt/ros/noetic/setup.bash", os.path.expanduser("~/ros_ws/devel/setup.bash")]
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
LOG_DIR = os.path.expanduser("~/foma_logs/tests")

STATION_NODES = ["/gui_node", "/ceiling_camera", "/fish_detection_node", "/localization_node",
                 "/light_dimmer_node", "/go_home_node", "/joystick_node", "/event_writer",
                 "/csv_writer_foma_location", "/csv_writer_fish_location",
                 "/csv_writer_foma_speed", "/csv_writer_lidar", "/room_recorder",
                 "/video_writer_foma", "/video_writer_room_map"]
PI_NODES = ["/lidar_node", "/motor_control_node", "/video_camera_node", "/feeder_node"]


# ---------------------------------------------------------------- ROS env
def ensure_ros_env():
    """If rospy can't be imported, re-run this script under bash with ROS
    sourced (once)."""
    try:
        import rospy  # noqa: F401
        return
    except ImportError:
        pass
    if os.environ.get("FOMA_TEST_REEXEC"):
        print("ERROR: rospy still not importable after sourcing ROS. "
              "Check that ROS Noetic and ~/ros_ws are built.")
        sys.exit(2)
    src = "; ".join(f"source {p}" for p in ROS_SETUP if os.path.exists(p))
    cmd = f"{src}; FOMA_TEST_REEXEC=1 exec python3 {' '.join(shlex.quote(a) for a in sys.argv)}"
    print("Sourcing ROS and starting again...")
    os.execvp("bash", ["bash", "-c", cmd])


# ---------------------------------------------------------------- results
class Skip(Exception):
    """Raise to mark a test SKIP with a reason."""


class Warn(Exception):
    """Raise to mark a test WARN (works, but something looks off)."""


class TestRun:
    def __init__(self, topic, kind, argv=None):
        argv = sys.argv[1:] if argv is None else argv
        self.yes = "--yes" in argv           # answer yes to every question
        self.only = [a for a in argv if not a.startswith("-")]  # test name filter
        self.kind = kind
        self.fresh = "--fresh" in argv       # ignore earlier progress
        os.makedirs(LOG_DIR, exist_ok=True)
        # Resume: tests that passed (or warned) on this same station commit
        # are not run again. --fresh runs everything.
        self.progress_path = os.path.join(LOG_DIR, f"{topic}_{kind}.progress.json")
        self.progress = {}
        if not self.fresh:
            try:
                with open(self.progress_path) as f:
                    self.progress = json.load(f)
            except Exception:
                self.progress = {}
        stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H%M")
        self.log_path = os.path.join(LOG_DIR, f"{stamp}_{topic}_{kind}.log")
        self._log = open(self.log_path, "w", buffering=1)
        self.results = []                    # (name, status, detail, seconds)
        self.started = []                    # Popen objects we started
        self.pi_started = False
        self.pi_ssh = None
        self.safe_hooks = []
        self.t0 = time.time()
        self.say(f"FOMA live test: {topic} ({kind})")
        self.say(f"Started {datetime.datetime.now():%Y-%m-%d %H:%M:%S}, log {self.log_path}")
        done = [n for n, v in self.progress.items() if v.get("status") in ("PASS", "WARN")]
        if done:
            self.say(f"Resuming: {len(done)} test(s) already passed earlier are skipped "
                     f"(run with --fresh to redo all). Progress: {self.progress_path}")
        atexit.register(self.finish)
        signal.signal(signal.SIGINT, self._on_signal)
        signal.signal(signal.SIGTERM, self._on_signal)

    # logging ---------------------------------------------------------------
    def say(self, text):
        line = f"[{time.time() - self.t0:7.1f}s] {text}" if hasattr(self, "t0") else text
        print(line, flush=True)
        try:
            self._log.write(line + "\n")
        except Exception:
            pass

    def note(self, text):
        """Extra detail into the log (also printed)."""
        self.say("    " + text)

    def ask(self, question, default=True):
        if self.yes:
            self.say(f"? {question} -> yes (--yes)")
            return True
        hint = "[Y/n]" if default else "[y/N]"
        try:
            ans = input(f"\n>>> {question} {hint} ").strip().lower()
        except EOFError:
            ans = ""
        result = default if not ans else ans.startswith("y")
        self.say(f"? {question} -> {'yes' if result else 'no'}")
        return result

    def prompt(self, text):
        try:
            ans = input(f"\n>>> {text} ").strip()
        except EOFError:
            ans = ""
        self.say(f"? {text} -> {ans!r}")
        return ans

    # running tests ---------------------------------------------------------
    def _save_progress(self):
        try:
            tmp = self.progress_path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(self.progress, f, indent=1)
            os.replace(tmp, self.progress_path)
        except Exception as e:
            self.note(f"could not save progress: {e}")

    def plan(self, tests):
        """Give the full list [(name, fn, timeout, ...)] for progress and ETA."""
        self._plan = [(t[0], t[2]) for t in tests
                      if not self.only or any(o in t[0] for o in self.only)]

    def _expected(self, name, timeout):
        """Expected seconds: last measured run, else half the timeout."""
        old = self.progress.get(name, {})
        return float(old.get("seconds") or timeout * 0.5)

    def _eta(self, name):
        plan = getattr(self, "_plan", [])
        names = [n for n, _ in plan]
        if name not in names:
            return "", 0.0
        i = names.index(name)
        left = sum(self._expected(n, t) for n, t in plan[i + 1:]
                   if not self._done_before(n))
        return f"[{i + 1}/{len(plan)}]", left

    def _done_before(self, name):
        old = self.progress.get(name)
        return bool(old and old.get("status") in ("PASS", "WARN")
                    and old.get("commit") == self.local_commit())

    def test(self, name, fn, timeout=60.0, always=False):
        """Run fn() in a thread. Return value (str) = PASS detail. Raises:
        AssertionError -> FAIL, Skip -> SKIP, Warn -> WARN, anything else
        -> FAIL with the traceback. Over timeout -> FAIL."""
        if self.only and not any(o in name for o in self.only):
            return None
        old = self.progress.get(name)
        if (not always and old and old.get("status") in ("PASS", "WARN")
                and old.get("commit") == self.local_commit()):
            self.results.append((name, old["status"], f"(earlier run {old.get('when')}) {old.get('detail', '')}", 0.0))
            self.say(f"DONE  {name}  already {old['status']} at {old.get('when')}, skipped")
            return old["status"]
        idx, left = self._eta(name)
        exp = self._expected(name, timeout)
        self.say(f"--- {idx} {name}  (usually ~{exp:.0f}s, max {timeout:.0f}s; "
                 f"after this ~{left / 60:.1f} min left)")
        box = {}

        def run():
            try:
                box["detail"] = fn()
                box["status"] = "PASS"
            except Skip as e:
                box["status"], box["detail"] = "SKIP", str(e)
            except Warn as e:
                box["status"], box["detail"] = "WARN", str(e)
            except AssertionError as e:
                box["status"], box["detail"] = "FAIL", str(e) or "assertion failed"
            except Exception as e:
                box["status"] = "FAIL"
                box["detail"] = f"{type(e).__name__}: {e}"
                box["tb"] = traceback.format_exc()

        t = time.time()
        th = threading.Thread(target=run, daemon=True)
        th.start()
        while th.is_alive() and time.time() - t < timeout:
            th.join(min(5.0, max(0.1, timeout - (time.time() - t))))
            if th.is_alive() and self.kind != "operator":   # never over a prompt
                el = time.time() - t
                msg = f"    ... {name}: {el:.0f}s (usually ~{exp:.0f}s, gives up at {timeout:.0f}s)"
                if sys.stdout.isatty():
                    print(f"\r\033[K\033[90m{msg}\033[0m", end="", flush=True)
                else:
                    print(msg, flush=True)
        if sys.stdout.isatty():
            print("\r\033[K", end="", flush=True)
        if th.is_alive():
            box["status"], box["detail"] = "FAIL", f"timed out after {timeout:.1f}s"
        dt = time.time() - t
        status = box.get("status", "FAIL")
        detail = box.get("detail") or ""
        self.results.append((name, status, str(detail), dt))
        self.progress[name] = {"status": status, "detail": str(detail)[:300],
                               "seconds": round(dt, 1),
                               "commit": self.local_commit(),
                               "when": datetime.datetime.now().strftime("%Y-%m-%d %H:%M")}
        self._save_progress()
        self.say(f"{status:4s}  {name}  ({dt:.1f}s)  {detail}")
        if "tb" in box:
            for line in box["tb"].rstrip().splitlines():
                self.note(line)
        if status == "FAIL":
            self.make_safe(quiet=True)       # never leave a failed test driving
        return status

    def finish(self):
        if getattr(self, "_finished", False):
            return
        self._finished = True
        self.make_safe()
        self.stop_started()
        counts = {}
        for _, s, _, _ in self.results:
            counts[s] = counts.get(s, 0) + 1
        self.say("")
        self.say("=" * 78)
        self.say("SUMMARY  " + "  ".join(f"{k}={v}" for k, v in sorted(counts.items())))
        self.say("=" * 78)
        for name, s, d, dt in self.results:
            self.say(f"{s:4s}  {name:<48s} {d[:120]}")
        self.say("")
        self.say(f"Station commit: {self.local_commit()}")
        self.say(f"Pi commit:      {self.pi_commit()}")
        self.say(f"Log: {self.log_path}")
        try:
            self._log.flush()
        except Exception:
            pass
        foma_system.zip_logs()
        try:
            self._log.close()
        except Exception:
            pass

    def _on_signal(self, signum, _frame):
        self.say(f"Signal {signum}: stopping the robot and exiting.")
        self.finish()
        os._exit(130)

    # safety ----------------------------------------------------------------
    def make_safe(self, quiet=False):
        """Zero command, speed 0, stop Go Home / Go To and quarter turns."""
        try:
            import rospy
            if not rospy.core.is_initialized():
                return
            from geometry_msgs.msg import Vector3
            from std_srvs.srv import SetBool
            from foma.srv import Float
            pub = _pub("motor_control/vector", Vector3)
            for _ in range(3):
                pub.publish(Vector3(0, 0, 0))
                time.sleep(0.02)
            for name, typ, arg in (("go_home/enable", SetBool, False),
                                   ("rotate/quarter_turns", Float, 0.0),
                                   ("motor_control/set_speed", Float, 0.0)):
                try:
                    rospy.ServiceProxy(name, typ)(arg)
                except Exception:
                    pass
            for hook in self.safe_hooks:
                try:
                    hook()
                except Exception:
                    pass
            if not quiet:
                self.say("Robot made safe (zero command, speed 0, routines stopped).")
        except Exception as e:
            if not quiet:
                self.say(f"make_safe: {e}")

    # versions --------------------------------------------------------------
    def local_commit(self):
        if getattr(self, "_commit", None):
            return self._commit
        self._commit = self._local_commit()
        return self._commit

    def _local_commit(self):
        try:
            c = subprocess.run(["git", "-C", REPO, "log", "-1", "--format=%h %s"],
                               capture_output=True, text=True, timeout=5).stdout.strip()
            b = subprocess.run(["git", "-C", REPO, "rev-parse", "--abbrev-ref", "HEAD"],
                               capture_output=True, text=True, timeout=5).stdout.strip()
            dirty = subprocess.run(["git", "-C", REPO, "status", "--porcelain", "-uno", "--", ".", ":!*.pyc"],
                                   capture_output=True, text=True, timeout=5).stdout.strip()
            return f"{b} {c}{' (uncommitted changes)' if dirty else ''}"
        except Exception as e:
            return f"unknown ({e})"

    def pi_commit(self):
        if not self.pi_ssh:
            return "unknown (no SSH to the Pi)"
        rc, out = foma_system.ssh(self.pi_ssh, f"cd {foma_system.PI_REPO} && "
                                  "git rev-parse --abbrev-ref HEAD && git log -1 --format='%h %s'",
                                  timeout=10)
        return " ".join(out.split("\n")) if rc == 0 and out else "unknown (SSH failed)"

    def ssh(self, command, timeout=15):
        """Run a command on the Pi; return stdout or '' on failure."""
        if not self.pi_ssh:
            return ""
        rc, out = foma_system.ssh(self.pi_ssh, command, timeout=timeout)
        return out if rc == 0 else ""

    def ros_up(self, need_station=True, fake_fish=True):
        """Find the Pi, sync its code, build, start roscore / foma.launch /
        station.launch as needed (all via foma_system), then replace the
        real fish camera with a recorded video (no fish needed)."""
        self.pi_ssh = foma_system.find_pi(yes=self.yes)
        if self.pi_ssh:
            foma_system.sync_pi(self.pi_ssh, yes=self.yes)
        else:
            self.say("No SSH to the Pi: robot-side checks will fail or be skipped.")
        if not foma_system.build(self.pi_ssh):
            self.say("catkin_make failed somewhere: continuing with what is built.")
        sysm = self.system = foma_system.System()
        if not sysm.master_up():
            raise SystemExit("roscore did not start")
        if self.pi_ssh:
            sysm.start_pi(self.pi_ssh)
        if need_station and self.missing(STATION_NODES):
            self.say(f"Station nodes missing: {self.missing(STATION_NODES)}; starting station.launch")
            sysm.start_station(wait_nodes=STATION_NODES)
        if fake_fish:
            self.fake_fish = True
            if "/video_camera_node" in sysm.nodes():
                subprocess.run(["rosnode", "kill", "/video_camera_node"], capture_output=True)
                self.say("Real fish camera stopped (restart foma.launch to get it back).")
            sysm.spawn(["python3", os.path.join(os.path.dirname(__file__), "fake_fish_camera.py")],
                       "fake_fish_camera")
            time.sleep(3)

    def missing(self, nodes):
        up = foma_system.System.nodes()
        nodes = [n for n in nodes if not (getattr(self, "fake_fish", False)
                                          and n == "/video_camera_node")]
        return [n for n in nodes if n not in up]

    def stop_started(self):
        sysm = getattr(self, "system", None)
        if sysm is not None and sysm.procs:
            n = len(sysm.procs)
            sysm.stop()                      # also copies the Pi logs
            self.say(f"Stopped {n} process(es) this script started.")
        elif self.pi_ssh:
            d = foma_system.fetch_pi_logs(self.pi_ssh)
            if d:
                self.say(f"Robot (Pi) ROS logs copied to {d}")
        if sysm is None:
            foma_system.copy_station_ros_logs()


# ---------------------------------------------------------------- ROS I/O
_pubs = {}


def init_node(name):
    import rospy
    rospy.init_node(name, anonymous=True, disable_signals=True)


def _pub(topic, typ, latch=False):
    import rospy
    key = (topic, typ)
    if key not in _pubs:
        _pubs[key] = rospy.Publisher(topic, typ, queue_size=10, latch=latch)
        time.sleep(0.5)                       # let subscribers connect
    return _pubs[key]


def pub(topic, typ, msg, latch=False):
    _pub(topic, typ, latch).publish(msg)


class Listener:
    """Collect (arrival_time, msg) on a topic in the background."""

    def __init__(self, topic, typ, keep=5000):
        import rospy
        self.items = []
        self.keep = keep
        self.lock = threading.Lock()
        self.sub = rospy.Subscriber(topic, typ, self._cb, queue_size=200)

    def _cb(self, msg):
        with self.lock:
            self.items.append((time.time(), msg))
            if len(self.items) > self.keep:
                del self.items[: len(self.items) - self.keep]

    def since(self, t):
        with self.lock:
            return [(a, m) for a, m in self.items if a >= t]

    def last(self):
        with self.lock:
            return self.items[-1] if self.items else None

    def wait_for(self, pred, timeout, since=None):
        """First message (after `since`) for which pred(msg) is true, or None."""
        since = time.time() if since is None else since
        end = time.time() + timeout
        while time.time() < end:
            for a, m in self.since(since):
                try:
                    if pred(m):
                        return m
                except Exception:
                    pass
            time.sleep(0.05)
        return None

    def close(self):
        try:
            self.sub.unregister()
        except Exception:
            pass


def rate(topic, typ, seconds):
    """(messages per second, list of (arrival, msg))."""
    lst = Listener(topic, typ, keep=100000)
    time.sleep(seconds)
    lst.close()
    return len(lst.items) / seconds, list(lst.items)


def call(name, typ, *args, timeout=5.0):
    import rospy
    rospy.wait_for_service(name, timeout=timeout)
    return rospy.ServiceProxy(name, typ)(*args)


def expect(cond, text):
    """assert with a message, but survives python -O."""
    if not cond:
        raise AssertionError(text)
