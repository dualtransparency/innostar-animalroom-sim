#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
scenario="${1:-monkey}"
if [ "$#" -gt 0 ]; then shift; fi
case "$scenario" in
  monkey) module=sim.run_inspection ;;
  dog) module=sim.run_dog_inspection ;;
  *) echo 'Usage: bash scripts/launch.sh monkey|dog [runner options]' >&2; exit 2 ;;
esac
if [ ! -x .venv/bin/python ]; then
  echo 'Run bash scripts/setup_linux.sh first.' >&2; exit 2
fi
# Keep an existing ROS/Conda shell from injecting incompatible Python packages.
exec env -u PYTHONPATH -u PYTHONHOME MUJOCO_GL=glfw .venv/bin/python -m "$module" --viewer "$@"
