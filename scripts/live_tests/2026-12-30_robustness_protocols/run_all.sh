#!/usr/bin/env bash
# One click: automatic test, then the operator test. Finds the robot, updates
# and builds it, starts everything, replays a recorded fish video instead of
# the real fish camera. Logs go to ~/foma_logs (zip: ~/foma_logs.zip).
cd "$(dirname "$0")"
python3 auto_test.py "$@"
read -r -p "Automatic test done. Run the operator test now? [Y/n] " a
case "$a" in [nN]*) ;; *) python3 operator_test.py "$@" ;; esac
echo; echo "Logs to send back:"; ls -t ~/foma_logs/tests/*robustness_protocols*.log | head -2
read -r -p "Press Enter to close."
