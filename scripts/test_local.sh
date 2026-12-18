#!/usr/bin/env bash
# Host tests (no ROS, no Docker, no Gazebo, no GPU lock needed). Creates .venv on first use.
#   scripts/test_local.sh [pytest args]
set -euo pipefail
cd "$(dirname "$0")/.."
if [ ! -x .venv/bin/python ]; then
  python3 -m venv .venv
  .venv/bin/pip install -q -r requirements-dev.txt
fi
exec .venv/bin/python -m pytest -q tests "$@"
