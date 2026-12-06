#!/usr/bin/env bash
# Install a pinned, isolated Mandarin synthesizer. Never opens sound or robots.
set -euo pipefail
speech_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
speech_env="${HOME}/.local/share/dengo/speech-tools"
speech_bootstrap="${SPEECH_BOOTSTRAP_PYTHON:-/usr/bin/python3}"
"${speech_bootstrap}" -m venv --without-pip "${speech_env}"
speech_site="$("${speech_env}/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
if [[ "${SPEECH_SETUP_DIRECT:-0}" == 1 ]]; then
    unset http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
fi
"${speech_bootstrap}" -m pip --isolated install \
    --disable-pip-version-check --no-input --timeout 30 --retries 2 \
    --index-url https://pypi.org/simple --only-binary=:all: --no-deps \
    --target "${speech_site}" --upgrade \
    -r "${speech_root}/external/engineer_speech/requirements.txt"
"${speech_env}/bin/python" - "${speech_root}" "${speech_env}/models" <<'PY'
import hashlib
import importlib.metadata
import json
from pathlib import Path
import os
import sys
import tempfile
import urllib.request

root=Path(sys.argv[1]);destination=Path(sys.argv[2])
destination.mkdir(parents=True,exist_ok=True)
metadata=json.loads((root/'external/engineer_speech/model_metadata.json').read_text())
def digest(path):
    result=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):
            result.update(block)
    return result.hexdigest()
for item in metadata['files']:
    path=destination/item['filename']
    if path.is_symlink():
        raise SystemExit('Refusing model symlink: '+path.name)
    if path.is_file() and digest(path)==item['sha256']:
        print('Verified',path.name);continue
    descriptor,pending=tempfile.mkstemp(prefix='.download-',dir=destination)
    try:
        total=0;sha=hashlib.sha256()
        with os.fdopen(descriptor,'wb') as output,urllib.request.urlopen(item['url'],timeout=30) as response:
            while block:=response.read(1024*1024):
                total+=len(block)
                if total>item['size_bytes']:
                    raise ValueError('Unexpected model size')
                sha.update(block);output.write(block)
        if total!=item['size_bytes'] or sha.hexdigest()!=item['sha256']:
            raise ValueError('Downloaded model checksum mismatch: '+path.name)
        os.replace(pending,path)
    finally:
        if os.path.exists(pending):os.unlink(pending)
    print('Downloaded and verified',path.name)
for name,version in [('piper-tts','1.3.0'),('onnxruntime','1.20.1'),('numpy','1.26.4')]:
    assert importlib.metadata.version(name)==version
if os.environ.get('SPEECH_PREWARM','1')!='0':
    # Prepare fixed state messages during installation, not during execution.
    # Cache hits do not import ONNX/Piper, including the first runtime request.
    sys.path.insert(0,str(root/'scripts'))
    from engineer_speech_events import PHRASES,announcement
    from engineer_speech_worker import SpeechWorker
    worker=SpeechWorker();seen=set()
    for context in ('system','simulation'):
        for key in PHRASES:
            event=announcement(key,context=context)
            if event is None:continue
            text=event.text
            if text in seen:continue
            seen.add(text)
            result=worker.process({'id':context+':'+key,'text':text})
            if result.get('error'):raise RuntimeError(result['error'])
    print('Prewarmed',len(seen),'fixed messages without playback')
print('Speech dependencies ready. No audio played.')
PY
printf 'Worker: %s/bin/python %s/scripts/engineer_speech_worker.py\n' "${speech_env}" "${speech_root}"
