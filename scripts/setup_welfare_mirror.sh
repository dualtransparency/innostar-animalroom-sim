#!/usr/bin/env bash
# Isolated software dependencies and pinned model only. No camera or robot I/O.
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mirror_env="${MIRROR_TOOLS_ENV:-${HOME}/.local/share/dengo/mirror-tools}"
bootstrap_python="${MIRROR_BOOTSTRAP_PYTHON:-/usr/bin/python3}"

# Ubuntu may lack ensurepip while its packaged pip is available. Installing to
# an explicit target keeps both system Python and the GUI environment intact.
"${bootstrap_python}" -m venv --without-pip "${mirror_env}"
mirror_site="$("${mirror_env}/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
if [[ "${MIRROR_SETUP_DIRECT:-0}" == 1 ]]; then
    # Opt-in fallback when a local proxy is unavailable; subprocess scope only.
    unset http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
fi
"${bootstrap_python}" -m pip --isolated install \
    --disable-pip-version-check --no-input --timeout 30 --retries 2 \
    --index-url https://pypi.org/simple --only-binary=:all: --no-deps \
    --target "${mirror_site}" --upgrade \
    -r "${repo_root}/external/welfare_mirror/requirements.txt"

"${mirror_env}/bin/python" - "${repo_root}/external/welfare_mirror" <<'PY'
import hashlib
import json
from pathlib import Path
import sys
import urllib.request

destination = Path(sys.argv[1])
metadata = json.loads((destination / 'model_metadata.json').read_text())
for item in metadata['files']:
    path = destination / item['filename']
    if path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == item['sha256']:
        print('Verified', path.name)
        continue
    with urllib.request.urlopen(item['url'], timeout=30) as response:
        content = response.read(2_000_001)
    if len(content) > 2_000_000 or hashlib.sha256(content).hexdigest() != item['sha256']:
        raise SystemExit('Refusing unexpected downloaded content: ' + path.name)
    pending = path.with_suffix(path.suffix + '.download')
    pending.write_bytes(content)
    pending.replace(path)
    print('Downloaded and verified', path.name)
import cv2
import numpy
assert cv2.__version__ == '4.10.0' and numpy.__version__ == '1.26.4'
print('Isolated mirror dependencies ready:', cv2.__version__, numpy.__version__)
PY

printf 'Worker interpreter: %s/bin/python\n' "${mirror_env}"
printf 'Offline tests: %s/bin/python %s/scripts/test_welfare_mirror_detector.py\n' "${mirror_env}" "${repo_root}"
