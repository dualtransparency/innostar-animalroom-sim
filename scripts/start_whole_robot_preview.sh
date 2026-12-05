#!/bin/bash
set -euo pipefail
svt_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
unset PYTHONPATH
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec nice -n 10 "$svt_workspace/.venv-whole-robot/bin/python" "$svt_workspace/scripts/preview_whole_robot.py" "$@"
