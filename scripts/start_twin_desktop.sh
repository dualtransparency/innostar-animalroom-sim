#!/bin/bash
# Called by the logged-in desktop. It never starts robot control services.
set -euo pipefail
svt_graphical_vars=()
for svt_name in DISPLAY XAUTHORITY WAYLAND_DISPLAY XDG_SESSION_TYPE XDG_CURRENT_DESKTOP; do
  if [[ -n "${!svt_name:-}" ]]; then
    svt_graphical_vars+=("$svt_name")
  fi
done
if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
  echo "MuJoCo requires a logged-in graphical desktop." >&2
  exit 1
fi
systemctl --user import-environment "${svt_graphical_vars[@]}"
exec systemctl --user start svtrobo-twin-viewer.service
