#!/usr/bin/env bash
# One click: automatic test, then the operator test. Logs go to ~/foma_test_logs.
# Set the Pi's SSH address first, e.g.:  export FOMA_PI_SSH=user@robot
cd "$(dirname "$0")"
python3 auto_test.py "$@"
read -r -p "Automatic test done. Run the operator test now? [Y/n] " a
case "$a" in [nN]*) ;; *) python3 operator_test.py "$@" ;; esac
echo; echo "Logs:"; ls -t ~/foma_test_logs/*robustness_protocols*.log | head -2
