#!/usr/bin/env bash
set -euo pipefail
ROBOT_PACKAGE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -x "$ROBOT_PACKAGE_DIR/.venv/bin/python" ]]; then
  ROBOT_PYTHON="$ROBOT_PACKAGE_DIR/.venv/bin/python"
elif [[ -x "$ROBOT_PACKAGE_DIR/../.viewer/design-venv/bin/python" ]]; then
  ROBOT_PYTHON="$ROBOT_PACKAGE_DIR/../.viewer/design-venv/bin/python"
else
  ROBOT_PYTHON=python3
fi
exec "$ROBOT_PYTHON" "$ROBOT_PACKAGE_DIR/scripts/view_model.py"
