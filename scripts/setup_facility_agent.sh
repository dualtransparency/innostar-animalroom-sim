#!/usr/bin/env bash
# Install/check only the isolated semantic planner. Never starts an API or robot.
set -euo pipefail

AGENT_REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
AGENT_ENV="$AGENT_REPO/.venv-agent"
AGENT_LOCK="$AGENT_REPO/simulation/requirements-agent-lock.txt"
AGENT_PYTHON="${DENGO_AGENT_PYTHON:-python3}"
AGENT_CHECK_ONLY=0
export PYDANTIC_AI_NO_BANNER=1

case "${1:-}" in
  '') ;;
  --check) AGENT_CHECK_ONLY=1 ;;
  -h|--help)
    printf '%s\n' 'Usage: scripts/setup_facility_agent.sh [--check]' \
      'Installs exact pinned packages into .venv-agent only; Python 3.10+.' \
      '--check performs offline import/version verification without installing.' \
      'DENGO_AGENT_PYTHON may select the Python interpreter used for setup.'
    exit 0 ;;
  *) printf '%s\n' 'Unknown option; use --help.' >&2; exit 2 ;;
esac
if (( $# > 1 )); then
  printf '%s\n' 'Expected at most one option.' >&2
  exit 2
fi
if [[ -L "$AGENT_ENV" || ! -f "$AGENT_LOCK" ]]; then
  printf '%s\n' 'Expected a regular .venv-agent directory and a tracked agent lock file.' >&2
  exit 1
fi

check_agent_environment() {
  [[ -x "$AGENT_ENV/bin/python" && -f "$AGENT_ENV/pyvenv.cfg" ]] || return 1
  "$AGENT_ENV/bin/python" -I -B - "$AGENT_LOCK" "$AGENT_ENV" <<'PY'
import importlib
import importlib.metadata as metadata
from pathlib import Path
import re
import sys
import sysconfig

lock_path, expected_env = map(Path, sys.argv[1:])
if sys.version_info < (3, 10):
    raise SystemExit('Agent dependencies require Python 3.10 or newer.')
if Path(sys.prefix).resolve() != expected_env.resolve() or sys.prefix == sys.base_prefix:
    raise SystemExit('Refusing to use a non-isolated Python environment.')
configuration = (expected_env / 'pyvenv.cfg').read_text().lower()
if not re.search(r'^include-system-site-packages\s*=\s*false\s*$', configuration, re.M):
    raise SystemExit('The agent environment must exclude system site packages.')
normalize = lambda name: re.sub(r'[-_.]+', '-', name).lower()
locations = sorted({sysconfig.get_paths()[key] for key in ('purelib', 'platlib')})
if any(not Path(location).resolve().is_relative_to(expected_env.resolve()) for location in locations):
    raise SystemExit('Agent site-packages must reside inside .venv-agent.')
installed = {normalize(dist.metadata['Name']): dist.version
             for dist in metadata.distributions(path=locations)}
required = {}
for raw in lock_path.read_text().splitlines():
    line = raw.strip()
    if not line or line.startswith('#'):
        continue
    match = re.fullmatch(r'([A-Za-z0-9_.-]+)==([^\s;]+)', line)
    if not match:
        raise SystemExit('Agent lock contains a non-exact or unsupported requirement.')
    required[normalize(match[1])] = match[2]
mismatches = [f'{name}: expected {version}, found {installed.get(name, "missing")}'
              for name, version in required.items() if installed.get(name) != version]
if mismatches:
    raise SystemExit('Agent lock mismatch:\n' + '\n'.join(mismatches))
for name in ('pydantic_ai', 'pydantic', 'numpy', 'scipy', 'openai'):
    module = importlib.import_module(name)
    if not Path(module.__file__).resolve().is_relative_to(expected_env.resolve()):
        raise SystemExit(f'{name} was imported outside the isolated environment.')
from pydantic_ai import Agent, BinaryContent
from pydantic_ai.models.openrouter import OpenRouterModel
from pydantic_ai.providers.openrouter import OpenRouterProvider
from scipy.spatial import cKDTree
import numpy as np
assert cKDTree(np.array([[0., 0.], [1., 0.]])).query([0., 0.])[0] == 0.
print(f'Agent environment verified: Python {sys.version_info.major}.{sys.version_info.minor}; '
      f'{len(required)} pinned distributions; imports isolated; no API or hardware launched.')
PY
}

if check_agent_environment; then
  exit 0
elif (( AGENT_CHECK_ONLY )); then
  printf '%s\n' 'Agent check failed. Run scripts/setup_facility_agent.sh to install the lock.' >&2
  exit 1
fi

"$AGENT_PYTHON" -I -B -c 'import sys; sys.exit(0 if sys.version_info >= (3,10) else "Python 3.10+ is required")'
if [[ ! -x "$AGENT_ENV/bin/python" || ! -f "$AGENT_ENV/pyvenv.cfg" ]]; then
  # --without-pip works on Ubuntu installations where ensurepip is unavailable.
  "$AGENT_PYTHON" -I -B -m venv --without-pip "$AGENT_ENV"
fi

AGENT_SITE="$("$AGENT_ENV/bin/python" -I -B - "$AGENT_ENV" <<'PY'
from pathlib import Path
import re
import sys
import sysconfig
expected = Path(sys.argv[1]).resolve()
site = Path(sysconfig.get_paths()['purelib']).resolve()
configuration = (expected / 'pyvenv.cfg').read_text().lower()
if (Path(sys.prefix).resolve() != expected or sys.prefix == sys.base_prefix
        or not site.is_relative_to(expected)
        or not re.search(r'^include-system-site-packages\s*=\s*false\s*$', configuration, re.M)):
    raise SystemExit('Refusing installation outside an isolated .venv-agent.')
print(site)
PY
)"

AGENT_PIP_OPTIONS=(--isolated install --disable-pip-version-check --no-input
  --index-url https://pypi.org/simple --only-binary=:all: --no-deps --no-compile
  --upgrade --requirement "$AGENT_LOCK")
if "$AGENT_ENV/bin/python" -I -B -m pip --version >/dev/null 2>&1; then
  "$AGENT_ENV/bin/python" -I -B -m pip "${AGENT_PIP_OPTIONS[@]}"
else
  # The system pip is only an installer: its explicit --target is inside the
  # isolated environment. Nothing is installed into system Python, ROS or MuJoCo.
  AGENT_VERSION="$("$AGENT_ENV/bin/python" -I -B -c 'import sys; print("%d.%d" % sys.version_info[:2])')"
  "$AGENT_PYTHON" -I -B - "$AGENT_VERSION" <<'PY'
import sys
if '%d.%d' % sys.version_info[:2] != sys.argv[1]:
    raise SystemExit('System pip and .venv-agent must use the same Python minor version. '
                     'Set DENGO_AGENT_PYTHON to the matching interpreter.')
PY
  if ! "$AGENT_PYTHON" -I -B -m pip --version >/dev/null 2>&1; then
    printf '%s\n' 'No pip is available. Select an existing Python with pip using DENGO_AGENT_PYTHON.' \
      'This script does not install apt or system Python packages.' >&2
    exit 1
  fi
  "$AGENT_PYTHON" -I -B -m pip "${AGENT_PIP_OPTIONS[@]}" --target "$AGENT_SITE"
fi
check_agent_environment
