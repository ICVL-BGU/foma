#!/usr/bin/env python3
"""Start the whole FOMA system from the station PC with one command:

    python3 scripts/foma_system.py          (or double-click FOMA.desktop)

1. finds the robot's Pi over SSH (PI_SSH_CANDIDATES in foma_params.yaml);
   the first time, sets up password-free login (asks for the password once)
2. checks both computers run the same commit (offers to update the Pi)
3. runs catkin_make where msg/srv changed (station and Pi)
4. starts roscore if needed, foma.launch on the Pi, then station.launch
5. on exit (GUI closed, Ctrl-C, terminal closed) stops both sides

The live tests import this module for the same steps. No passwords are
stored: the working address is cached in ~/.config/foma/pi_ssh.
"""
import glob
import datetime
import os
import re
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS = os.path.expanduser("~/ros_ws")
ROS_SETUP = ["/opt/ros/noetic/setup.bash", os.path.join(WS, "devel/setup.bash")]
PI_WS = "~/ros_ws"
PI_REPO = "~/ros_ws/src/foma"
CACHE = os.path.expanduser("~/.config/foma/pi_ssh")
LOG_DIR = os.path.expanduser("~/foma_logs")
PI_NODES = ["/lidar_node", "/motor_control_node", "/video_camera_node", "/feeder_node"]
SSH_OPTS = ["-o", "ConnectTimeout=4", "-o", "StrictHostKeyChecking=accept-new"]


# Colours: grey = progress log, bold white = something you must do or
# answer, yellow = warning, red = error. Plain text when not a terminal.
_TTY = sys.stdout.isatty() and os.environ.get("NO_COLOR") is None
_COL = {"log": "\033[90m", "do": "\033[1;97m", "ok": "\033[1;32m",
        "warn": "\033[1;33m", "error": "\033[1;31m"}
_TAG = {"log": "", "do": ">>> ", "ok": "", "warn": "WARNING: ", "error": "ERROR: "}


def say(text, level="log"):
    text = f"[foma] {_TAG[level]}{text}"
    if _TTY:
        text = f"{_COL[level]}{text}\033[0m"
    print(text, flush=True)


def do(text):
    """An instruction for the operator."""
    say(text, "do")


def warn(text):
    say(text, "warn")


def error(text):
    say(text, "error")


def ask(question, default=True, yes=False):
    if yes:
        return True
    hint = "[Y/n]" if default else "[y/N]"
    try:
        q = f"[foma] >>> {question} {hint} "
        a = input(f"{_COL['do']}{q}\033[0m" if _TTY else q).strip().lower()
    except EOFError:
        a = ""
    return default if not a else a.startswith("y")


# ------------------------------------------------------------------ ROS env
def ensure_ros_env():
    """Re-run the current script in bash with ROS sourced, if needed."""
    try:
        import rospy  # noqa: F401
        return
    except ImportError:
        pass
    if os.environ.get("FOMA_REEXEC"):
        error("ROS still not importable after sourcing. Is ~/ros_ws built?")
        sys.exit(2)
    src = "; ".join(f"source {p}" for p in ROS_SETUP if os.path.exists(p))
    cmd = f"{src}; FOMA_REEXEC=1 exec python3 {' '.join(shlex.quote(a) for a in sys.argv)}"
    os.execvp("bash", ["bash", "-c", cmd])


# ------------------------------------------------------------------ Pi / SSH
def candidates():
    """PI_SSH_CANDIDATES from foma_params.yaml (plain text parse, no ROS)."""
    path = os.path.join(REPO, "config", "foma_params.yaml")
    try:
        text = open(path).read()
        m = re.search(r"^PI_SSH_CANDIDATES:\s*\[(.*?)\]", text, re.M | re.S)
        if m:
            return [c.strip().strip("'\"") for c in m.group(1).split(",") if c.strip()]
    except OSError:
        pass
    return ["fov@1.1.2.99"]


def local_ips():
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=3).stdout
        return set(out.split()) | {"127.0.0.1"}
    except Exception:
        return {"127.0.0.1"}


def ssh_ok(target, batch=True):
    opts = SSH_OPTS + (["-o", "BatchMode=yes"] if batch else [])
    try:
        return subprocess.run(["ssh", *opts, target, "true"], timeout=10,
                              capture_output=batch).returncode == 0
    except Exception:
        return False


def port_open(host, port=22):
    try:
        with socket.create_connection((host, port), timeout=2):
            return True
    except OSError:
        return False


def find_pi(yes=False):
    """Return a user@host that logs in without a password, or None.
    Also finds where the foma workspace is on the Pi (PI_WS, PI_REPO)."""
    pi = _find_pi(yes)
    if pi:
        detect_pi_ws(pi)
    return pi


# Looks for a catkin workspace whose src/ holds the foma package.
PI_WS_FIND = r"""
for d in ~/ros_ws ~/catkin_ws ~/*_ws ~/*/ ; do
  d=${d%/}; [ -f "$d/src/foma/launch/foma.launch" ] && { echo "WS $d"; exit 0; }
done
f=$(find ~ -maxdepth 5 -path '*/foma/launch/foma.launch' 2>/dev/null | head -1)
[ -n "$f" ] && echo "REPO ${f%/launch/foma.launch}"
"""


def detect_pi_ws(pi):
    global PI_WS, PI_REPO
    try:
        r = subprocess.run(["ssh", *SSH_OPTS, "-o", "BatchMode=yes", pi, "bash -s"],
                           input=PI_WS_FIND, capture_output=True, text=True, timeout=30)
        line = (r.stdout.strip().splitlines() or [""])[-1]
    except Exception as e:
        line = ""
        warn(f"Could not search the Pi for the foma workspace: {e}")
    if line.startswith("WS "):
        PI_WS = line[3:].strip()
        PI_REPO = PI_WS + "/src/foma"
    elif line.startswith("REPO "):
        PI_REPO = line[5:].strip()
        PI_WS = os.path.dirname(os.path.dirname(PI_REPO))
        warn(f"foma on the Pi is at {PI_REPO}, not inside a usual catkin workspace.")
    else:
        error("The foma package was not found on the Pi (no foma/launch/foma.launch "
              "under its home folder). The robot cannot start.")
        return False
    say(f"Pi workspace: {PI_WS}")
    rc, _ = ssh(pi, f"test -f {PI_WS}/devel/setup.bash", timeout=15)
    if rc != 0:
        warn(f"{PI_WS} is not built yet (no devel/setup.bash): it will be built now.")
    return True


def _find_pi(yes=False):
    env = os.environ.get("FOMA_PI_SSH", "").strip()
    cached = open(CACHE).read().strip() if os.path.exists(CACHE) else ""
    mine = local_ips()
    tries = [t for t in [env, cached] + candidates() if t]
    tries = list(dict.fromkeys(t for t in tries if t.split("@")[-1] not in mine))
    reachable = [t for t in tries if port_open(t.split("@")[-1])]
    for t in reachable:
        if ssh_ok(t):
            _cache(t)
            say(f"Robot Pi: {t}")
            return t
    if not reachable:
        error(f"No robot Pi answers on SSH (tried {', '.join(tries)}). Is the robot on?")
        return None
    # Reachable, but no key login yet: set it up once.
    do("The Pi answers, but needs a password. Setting up password-free login once.")
    if not os.path.exists(os.path.expanduser("~/.ssh/id_ed25519.pub")) and \
            not os.path.exists(os.path.expanduser("~/.ssh/id_rsa.pub")):
        subprocess.run(["ssh-keygen", "-t", "ed25519", "-N", "", "-f",
                        os.path.expanduser("~/.ssh/id_ed25519")], check=False)
    for t in reachable:
        if not ask(f"Try login {t}? (type the Pi password when asked)", yes=False):
            continue
        do("Type the Pi password now and press Enter (nothing shows while you type).")
        subprocess.run(["ssh-copy-id", *SSH_OPTS, t])
        if ssh_ok(t):
            _cache(t)
            say(f"Robot Pi: {t} (password-free from now on)")
            return t
    error("Could not log in to the Pi.")
    return None


def _cache(t):
    os.makedirs(os.path.dirname(CACHE), exist_ok=True)
    with open(CACHE, "w") as f:
        f.write(t + "\n")


def ssh(target, command, timeout=60):
    """Run on the Pi (ROS sourced); return (returncode, output)."""
    src = f"source /opt/ros/noetic/setup.bash; source {PI_WS}/devel/setup.bash 2>/dev/null"
    try:
        r = subprocess.run(["ssh", *SSH_OPTS, "-o", "BatchMode=yes", target,
                            f"bash -c {shlex.quote(src + '; ' + command)}"],
                           capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()
    except Exception as e:
        return 1, str(e)


# ------------------------------------------------------------------ versions
def _git(*args):
    return subprocess.run(["git", "-C", REPO, *args], capture_output=True, text=True).stdout.strip()


def station_version():
    return _git("rev-parse", "--abbrev-ref", "HEAD"), _git("rev-parse", "HEAD")


def pi_version(pi):
    rc, out = ssh(pi, f"cd {PI_REPO} && git rev-parse --abbrev-ref HEAD && git rev-parse HEAD "
                      f"&& git status --porcelain -uno -- . ':!*.pyc' | wc -l", timeout=15)
    parts = out.split()
    return tuple(parts[:3]) if rc == 0 and len(parts) >= 3 else None


def sync_pi(pi, yes=False):
    """Make the Pi run the station's commit (asks first). True if in sync."""
    branch, commit = station_version()
    v = pi_version(pi)
    if v is None:
        error(f"Could not read the Pi's git state in {PI_REPO}.")
        return False
    pbranch, pcommit, dirty = v
    if pcommit == commit:
        say(f"Pi and station both on {branch} {commit[:7]}.")
        return True
    say(f"Station: {branch} {commit[:7]}   Pi: {pbranch} {pcommit[:7]}")
    if int(dirty):
        warn("The Pi has uncommitted changes: not updating it. Sort that out by hand.")
        return False
    if _git("status", "--porcelain", "-uno", "--", ".", ":!*.pyc"):
        warn("The station has uncommitted changes; the Pi can only get the committed version.")
    if not ask(f"Update the Pi to {branch} {commit[:7]}?", yes=yes):
        return False
    rc, out = ssh(pi, f"cd {PI_REPO} && git fetch -q origin && git checkout -q {shlex.quote(branch)} "
                      f"&& git merge -q --ff-only origin/{shlex.quote(branch)} && git rev-parse HEAD",
                  timeout=120)
    if rc != 0 or not out.strip().endswith(commit):
        error(f"Pi update failed or the commit is not pushed yet:\n{out}")
        return False
    say("Pi updated.")
    return True


# ------------------------------------------------------------------ build
BUILD_CHECK = r'''
src={repo}; gen={ws}/devel/lib/python3/dist-packages/foma
for f in $src/msg/*.msg $src/srv/*.srv; do
  # only files listed in CMakeLists.txt are generated by catkin_make
  grep -q "$(basename "$f")" $src/CMakeLists.txt || continue
  n=$(basename "$f"); n=${{n%.*}}; d=$(basename $(dirname "$f"))
  g=$gen/$d/_$n.py
  if [ ! -f "$g" ] || [ "$f" -nt "$g" ]; then echo STALE $n; fi
done
'''


def build_needed_local():
    gen = os.path.join(WS, "devel/lib/python3/dist-packages/foma")
    stale = []
    try:
        cmake = open(os.path.join(REPO, "CMakeLists.txt")).read()
    except OSError:
        cmake = ""
    for f in glob.glob(os.path.join(REPO, "msg/*.msg")) + glob.glob(os.path.join(REPO, "srv/*.srv")):
        # only files listed in CMakeLists.txt are generated by catkin_make
        if os.path.basename(f) not in cmake:
            continue
        kind = os.path.basename(os.path.dirname(f))
        g = os.path.join(gen, kind, "_" + os.path.splitext(os.path.basename(f))[0] + ".py")
        if not os.path.exists(g) or os.path.getmtime(f) > os.path.getmtime(g):
            stale.append(os.path.basename(f))
    return stale


def build(pi=None):
    ok = True
    stale = build_needed_local()
    if stale:
        say(f"Station: messages changed ({', '.join(stale)}): running catkin_make...")
        r = subprocess.run(["bash", "-c", f"source /opt/ros/noetic/setup.bash; cd {WS} && catkin_make"],
                           capture_output=True, text=True)
        if r.returncode != 0:
            error("Station catkin_make FAILED:\n" + r.stdout[-2000:] + r.stderr[-2000:])
            ok = False
    if pi:
        rc, out = ssh(pi, BUILD_CHECK.format(repo=PI_REPO, ws=PI_WS), timeout=20)
        if ssh(pi, f"test -f {PI_WS}/devel/setup.bash", timeout=15)[0] != 0:
            out = (out + "\nSTALE devel/setup.bash").strip()
        if "STALE" in out:
            say("Pi: messages changed: running catkin_make (can take a few minutes)...")
            rc, out = ssh(pi, f"cd {PI_WS} && catkin_make", timeout=1800)
            if rc != 0:
                error("Pi catkin_make FAILED:\n" + out[-3000:])
                ok = False
    return ok


# ------------------------------------------------------------------ start / stop
class System:
    def __init__(self):
        self.procs = []
        self.pi = None
        self.pi_started = False
        os.makedirs(LOG_DIR, exist_ok=True)
        self.stamp = time.strftime("%Y%m%d_%H%M%S")

    def spawn(self, cmd, label):
        path = os.path.join(LOG_DIR, f"{self.stamp}_{label}.log")
        say(f"Starting {label} (output: {path})")
        self.log_paths = getattr(self, "log_paths", {})
        self.log_paths[label] = path
        p = subprocess.Popen(cmd, stdout=open(path, "w"), stderr=subprocess.STDOUT,
                             stdin=subprocess.DEVNULL, preexec_fn=os.setsid)
        self.procs.append(p)
        return p

    def master_up(self):
        import rosgraph
        if rosgraph.is_master_online():
            return True
        self.spawn(["roscore"], "roscore")
        for _ in range(40):
            if rosgraph.is_master_online():
                return True
            time.sleep(0.5)
        return False

    @staticmethod
    def nodes():
        import rosnode
        try:
            return set(rosnode.get_node_names())
        except Exception:
            return set()

    def wait_nodes(self, names, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if all(n in self.nodes() for n in names):
                return True
            time.sleep(1.5)
        return False

    def start_pi(self, pi):
        self.pi = pi
        if all(n in self.nodes() for n in PI_NODES):
            say("Robot nodes already running.")
            return True
        # bash -i: the Pi's ~/.bashrc sets ROS_MASTER_URI / ROS_IP.
        src = f"source /opt/ros/noetic/setup.bash; source {PI_WS}/devel/setup.bash"
        self.spawn(["ssh", "-tt", *SSH_OPTS, pi, f"bash -ic '{src}; roslaunch foma foma.launch'"],
                   "pi_foma_launch")
        self.pi_started = True
        if self.wait_nodes(PI_NODES, 60):
            say("Robot nodes up.")
            return True
        error("Robot nodes did not come up in 60 s. Last lines of the robot launch:")
        try:
            tail = open(self.log_paths.get("pi_foma_launch", "")).read().splitlines()[-8:]
            for line in tail:
                error("  " + re.sub(r"\x1b\[[0-9;]*m", "", line))
        except Exception:
            pass
        return False

    def start_station(self, wait_nodes=None):
        p = self.spawn(["roslaunch", "foma", "station.launch"], "station_launch")
        if wait_nodes and not self.wait_nodes(wait_nodes, 90):
            error("Station nodes did not all come up in 90 s: see the station_launch log.")
        return p

    def stop(self):
        if self.pi_started and self.pi:
            say("Stopping the robot nodes...")
            ssh(self.pi, "pkill -INT -f 'roslaunch foma foma.launch'", timeout=15)
            time.sleep(2)                    # let the nodes flush their logs
        if self.pi:
            fetch_pi_logs(self.pi)
        copy_station_ros_logs()
        for p in reversed(self.procs):
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGINT)
                p.wait(timeout=20)
            except Exception:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except Exception:
                    pass
        self.procs = []


def fetch_pi_logs(pi, dest_root=LOG_DIR):
    """Copy the robot's ROS logs (newest roslaunch run) to the station,
    into ~/foma_logs/<date>_pi_ros_<run id>/. Already copied runs are
    copied again only when they changed. Never raises."""
    try:
        rc, run = ssh(pi, "readlink -f ~/.ros/log/latest", timeout=15)
        run = run.strip().splitlines()[-1] if rc == 0 and run.strip() else ""
        if not run or "/" not in run:
            warn("No ROS logs found on the Pi to copy.")
            return None
        stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H%M")
        dest = os.path.join(dest_root, f"{stamp}_pi_ros_{os.path.basename(run)[:8]}")
        # tar over ssh, not "scp -r run/.": the station's older scp refuses "."
        # as a file name and leaves an empty folder.
        r = subprocess.run(["ssh", *SSH_OPTS, "-o", "BatchMode=yes", pi,
                            f"tar -C {shlex.quote(run)} -cf - ."],
                           capture_output=True, timeout=120)
        # tar exits with 1 when a log grew while it was read; the copy is good.
        if r.returncode not in (0, 1) or not r.stdout:
            warn(f"Could not copy the Pi logs: {r.stderr.decode(errors='replace').strip()[-300:]}")
            return None
        os.makedirs(dest, exist_ok=True)
        x = subprocess.run(["tar", "-C", dest, "-xf", "-"], input=r.stdout,
                           capture_output=True, timeout=60)
        if x.returncode != 0 or not os.listdir(dest):
            warn(f"Could not unpack the Pi logs: {x.stderr.decode(errors='replace').strip()[-300:]}")
            return None
        say(f"Robot logs copied to {dest}")
        return dest
    except Exception as e:
        warn(f"Could not copy the Pi logs: {e}")
        return None


def copy_station_ros_logs(dest_root=LOG_DIR):
    """Copy the station's newest ROS log run into ~/foma_logs too."""
    try:
        run = os.path.realpath(os.path.expanduser("~/.ros/log/latest"))
        if not os.path.isdir(run):
            return None
        stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H%M")
        dest = os.path.join(dest_root, f"{stamp}_station_ros_{os.path.basename(run)[:8]}")
        shutil.copytree(run, dest, dirs_exist_ok=True)
        return dest
    except Exception as e:
        warn(f"Could not copy the station ROS logs: {e}")
        return None


def zip_logs(root=LOG_DIR):
    """Pack everything in ~/foma_logs into ~/foma_logs.zip (one file to send)."""
    try:
        out = shutil.make_archive(root, "zip", os.path.dirname(root), os.path.basename(root))
        do(f"All logs are in {root}  ->  send this one file: {out}")
        return out
    except Exception as e:
        warn(f"Could not zip the logs: {e}")
        return None


def stop_everything(pi=None):
    """Stop any FOMA already running (station launch, roscore, robot nodes)."""
    say("Stopping the FOMA that is already running...")
    if pi:
        ssh(pi, "pkill -INT -f 'roslaunch foma foma.launch'", timeout=15)
    subprocess.run(["pkill", "-INT", "-f", "roslaunch foma station.launch"], check=False)
    time.sleep(8)
    subprocess.run(["pkill", "-INT", "-f", "roscore"], check=False)
    subprocess.run(["pkill", "-INT", "-f", "rosmaster"], check=False)
    time.sleep(3)


def check_python_packages(yes=False):
    """The station needs h5py to pack trials into HDF5 at session end."""
    missing = []
    for mod, pkg in (("h5py", "h5py"),):
        if subprocess.run([sys.executable, "-c", f"import {mod}"],
                          capture_output=True).returncode != 0:
            missing.append(pkg)
    if not missing:
        return True
    warn(f"Missing Python package(s): {', '.join(missing)} (trials will not be packed into HDF5).")
    if ask(f"Install now with: pip3 install --user {' '.join(missing)}?", yes=yes):
        r = subprocess.run([sys.executable, "-m", "pip", "install", "--user", *missing])
        if r.returncode == 0:
            say("Installed.", "ok")
            return True
        error("Install failed; HDF5 packing will not work until it is installed.")
    return False


def update_station(yes=False):
    """Pull new commits of the current branch from GitHub (fast-forward only).
    Python cache files (*.pyc) that block the pull are restored first."""
    def git(*a, timeout=30):
        return subprocess.run(["git", "-C", REPO, *a], capture_output=True,
                              text=True, timeout=timeout)
    try:
        if git("fetch", "-q", "origin", timeout=60).returncode != 0:
            warn("Could not reach GitHub: using the code as it is.")
            return
        behind = git("rev-list", "--count", "HEAD..@{u}").stdout.strip()
        if not behind or behind == "0":
            return
        say(f"GitHub has {behind} new commit(s) for this branch.")
        if not ask("Update the station now?", yes=yes):
            return
        pyc = [f for f in git("ls-files", "-m").stdout.split() if f.endswith(".pyc")]
        if pyc:
            git("checkout", "--", *pyc)
        r = git("merge", "--ff-only", "@{u}")
        if r.returncode != 0:
            error("Update failed (local changes?):\n" + (r.stderr or r.stdout)[-800:])
            return
        say("Station updated: restarting with the new code.", "ok")
        os.execv(sys.executable, [sys.executable] + sys.argv)
    except Exception as e:
        warn(f"Could not update the station: {e}")


def bring_up(yes=False, station=True):
    """Find Pi, sync, build, start everything. Returns (System, pi)."""
    update_station(yes=yes)
    check_python_packages(yes=yes)
    pi = find_pi(yes=yes)
    if pi:
        sync_pi(pi, yes=yes)
    if not build(pi):
        warn("Build failed: starting anyway with what is built.")
    ensure_ros_env()
    s = System()
    if station:
        import rosgraph
        if rosgraph.is_master_online() and "/gui_node" in s.nodes():
            warn("FOMA is already running (a GUI is open). Starting it again would "
                 "close that GUI and stop its recording.")
            if ask("Stop the running FOMA and start fresh?", default=False, yes=False):
                stop_everything(pi)
            else:
                do("Use the FOMA window that is already open, or close it first.")
                sys.exit(1)
    if not s.master_up():
        error("roscore did not start.")
        return s, pi
    if pi:
        s.start_pi(pi)
    else:
        warn("Starting without the robot.")
    if station:
        s.start_station()
    return s, pi


def status_line(s, t_start):
    """One line, rewritten in place every 2 s: what runs and what is missing."""
    try:
        names = s.nodes()
        pi_up = [n for n in PI_NODES if n in names]
        missing = [n.strip("/") for n in PI_NODES if n not in names] if s.pi else []
        st = len([n for n in names if n not in PI_NODES and not n.startswith("/rosout")])
        up = int(time.time() - t_start)
        line = (f"[foma] running {up // 60:02d}:{up % 60:02d} | station nodes {st} | "
                f"robot nodes {len(pi_up)}/{len(PI_NODES)}"
                + (f" | MISSING: {', '.join(missing)}" if missing else " | all OK"))
        col = _COL["warn"] if missing else _COL["log"]
        if _TTY:
            print(f"\r\033[K{col}{line}\033[0m", end="", flush=True)
        elif up % 30 < 2:
            print(line, flush=True)
    except Exception:
        pass


def main():
    ensure_ros_env()
    s, _pi = bring_up(yes="--yes" in sys.argv)

    def bye(*_):
        s.stop()
        sys.exit(0)
    signal.signal(signal.SIGINT, bye)
    signal.signal(signal.SIGTERM, bye)
    signal.signal(signal.SIGHUP, bye)
    say("FOMA is running: use the GUI now. Nothing to do here. (When you finish later, closing the GUI or Ctrl-C here stops everything.)", "ok")
    seen_gui = False
    t_start = time.time()
    station_expected = None
    try:
        while True:
            time.sleep(2)
            status_line(s, t_start)
            if any(p.poll() is not None for p in s.procs if "station" in " ".join(map(str, p.args))):
                say("station.launch ended.")
                break
            up = "/gui_node" in s.nodes()
            if up:
                seen_gui = True
            elif seen_gui:
                say("GUI closed.")
                break
    finally:
        print(flush=True)
        s.stop()
        say("Everything stopped.", "ok")
    zip_logs()


if __name__ == "__main__":
    main()
