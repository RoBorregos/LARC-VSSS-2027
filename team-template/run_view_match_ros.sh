#!/usr/bin/env bash
set -e
cd /workspace/team-template
source /opt/ros/jazzy/setup.bash
export PYTHONPATH=/workspace/team-template:/workspace/team-template/.venv/lib/python3.12/site-packages:/opt/ros/jazzy/local/lib/python3.12/dist-packages:/opt/ros/jazzy/lib/python3.12/site-packages
exec python3 scripts/view_match.py "$@"
