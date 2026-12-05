#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
PYTHON_BIN="${PYTHON_BIN:-python3}"
env -u PYTHONPATH -u PYTHONHOME "$PYTHON_BIN" -c 'import sys; assert sys.version_info[:2] == (3,12), "Use CPython 3.12: PYTHON_BIN=python3.12 bash scripts/setup_linux.sh"'
env -u PYTHONPATH -u PYTHONHOME "$PYTHON_BIN" -m venv .venv
.venv/bin/python -E -m pip --isolated install -r requirements.txt -c constraints.txt
.venv/bin/python -E -m sim.doctor
echo 'Ready. Run: bash scripts/launch.sh monkey (or dog)'
