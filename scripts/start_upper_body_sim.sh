#!/bin/bash
set -euo pipefail
svt_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
unset PYTHONPATH
export PYTHONNOUSERSITE=1
exec "$svt_workspace/.venv-sim/bin/python" "$svt_workspace/scripts/upper_body_sim.py" --model "${1:-arms}" "${@:2}"
