# Instructions for AI coding agents (Claude Code, Codex, Cursor, Copilot, …)

## Unit tests before every commit

`test/` holds unit tests that need no robot and no roscore:
`test/unit/check_*.py` run nodes against a fake ROS (`test/unit/fakeros.py`),
each in its own process; `test/test_*.py` are plain pytest files.

- Run them before every commit: `scripts/run_unit_tests.sh` (or
  `python3 -m pytest -q test/`). Never commit with a failing test.
  `scripts/install_git_hooks.sh` makes git run them before each commit;
  GitHub Actions runs them on every push (Python 3.8 and 3.12).
- Every change adds or updates a unit test for what it changed. A bug fix
  gets a test that fails without the fix.
- Keep test code Python 3.8 compatible (ROS Noetic): no `ast.unparse`,
  `match`, `str.removeprefix`, `X | Y` types.

## Live test scripts with every change

FOMA can only really be tested in the room, on the robot. AI agents
usually work where neither exists. So **every change to how FOMA behaves
must come with live test scripts** that the operator runs on the station
PC, in the same commit or pull request.

Write one or two scripts in `scripts/live_tests/<YYYY-MM-DD>_<topic>/`:

- `auto_test.py`: everything that needs no person. It calls ROS
  services, publishes and listens to topics, measures rates and timings,
  and checks recorded files. It may drive the robot, but only slowly,
  briefly, and after it asks once at the start whether the area is clear.
- `operator_test.py`: steps that need the operator, such as pressing a
  GUI or gamepad button, unplugging a cable, or looking at the screen.
  Show one instruction at a time. Where possible, check the result
  yourself on ROS topics instead of asking. Let the operator skip a step.
  Leave this file out if nothing needs a person.

Both scripts must:

1. Start with one click, from the station PC: `python3 <script>`. Check
   first that ROS is sourced, that `roscore` runs and that the needed
   nodes are up. If the nodes are down, offer to start them:
   `roslaunch foma station.launch` locally, and `foma.launch` on the Pi
   over SSH. Use `scripts/foma_system.py` for this (it finds the Pi from
   `PI_SSH_CANDIDATES`, syncs its commit and runs `catkin_make`). Never
   put a password in a file.
2. Never crash. Run each test in its own `try`, with a timeout. A failed
   ROS call, missing node, missing file or exception is a FAIL with the
   reason, and the next test still runs.
3. Always leave the robot safe: on exit, Ctrl-C or crash, send a zero
   command, set the speed to 0, stop Go Home / Go To and any quarter
   turn, and stop processes the script started (only those).
4. Log every test as PASS / FAIL / WARN / SKIP with measured values and
   the expected range, into `~/foma_logs/tests/<date>_<topic>_<auto|operator>.log`.
   End the log with a summary table and the git commit of the station
   and of the Pi. Print the log's path at the end.
5. Not feed the fish, empty the feeder or change the lights unless the
   operator agrees when asked.
6. Reuse the helpers in `scripts/live_tests/` (when they exist) instead of
   copying them.

Test each small feature or fix of the change on its own, so a FAIL points
to one thing.

At the end of your answer to the user, say that you created the test
scripts, give their paths, and say they must be run locally on the
station PC with the robot in the room, and that the log file should be
sent back to you.

## Other project notes

- Robot (Raspberry Pi) runs `launch/foma.launch`; station PC runs
  `launch/station.launch`.
- All parameters live in `config/foma_params.yaml`; never hard-code pins
  or ports in node code.
- Anything that reads from a device, stream or connection (LIDAR, cameras,
  RTSP, serial ports) must reconnect by itself when it is lost, and log it
  (throttled). Never exit or stop silently.
- Sensor data used to drive must be timestamped, and every consumer must
  check its age (`LIDAR_STALE_S`, `LIDAR_STALE_S_STATION`). Never publish
  placeholder values as if they were measurements.
- Motor controller code (`src/etc/MotorControl.py`, `PololuQik.py`,
  `ResetPin.py`) is safety-relevant: keep the serial-timeout watchdog and
  the stop-on-shutdown behaviour working.
