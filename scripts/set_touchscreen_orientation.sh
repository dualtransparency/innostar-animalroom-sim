#!/bin/bash
# X11 display/input only; never accesses robot controllers.
set -euo pipefail
exec /usr/bin/python3 "$(dirname "$(readlink -f "$0")")/watch_touchscreen_orientation.py" --once --rotation "${1:-inverted}"
