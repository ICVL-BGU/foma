#!/usr/bin/env bash
# All unit tests (fake ROS, no robot). Needs: pip3 install --user -r test/requirements.txt
cd "$(dirname "$0")/.." && python3 -m pytest -q test/ "$@"
