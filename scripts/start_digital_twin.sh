#!/bin/bash
# Desktop viewer only: no robot service or device operation.
set -euo pipefail
svt_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
# Desktop autostart and manual launches share one viewer; no duplicate models.
svt_runtime_dir="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
exec 8>"$svt_runtime_dir/svtrobo-twin-viewer.lock"
flock -n 8 || exit 0
unset PYTHONPATH
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec nice -n 10 "$svt_workspace/.venv-whole-robot/bin/python" \
  "$svt_workspace/scripts/digital_twin_viewer.py" "$@"
