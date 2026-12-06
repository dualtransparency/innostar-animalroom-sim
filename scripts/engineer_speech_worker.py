#!/usr/bin/env python3
"""Offline Mandarin synthesis worker. JSON lines in, WAV receipts out.

No audio device, camera, robot client, shell, or network interface is opened.
Only this user's dedicated speech cache is written. The caller owns playback.
"""
import hashlib
import json
import logging
import os
from pathlib import Path
import re
import stat
import sys
import tempfile
import time
import unicodedata
import wave


ROOT = Path(__file__).resolve().parents[1]
MODEL_DIR = Path.home()/'.local/share/dengo/speech-tools/models'
CACHE_DIR = Path.home()/'.cache/dengo/speech'
MODEL_NAME = 'zh_CN-huayan-medium.onnx'
MODEL_SHA256 = '9929917bf8cabb26fd528ea44d3a6699c11e87317a14765312420be230be0f3d'
CONFIG_SHA256 = 'd521dc45504a8ccc99e325822b35946dd701840bfb07e3dbb31a40929ed6a82b'
MAX_TEXT = 160
MAX_LINE = 4096
MAX_WAV_BYTES = 3_000_000
MAX_CACHE_BYTES = 64*1024*1024
MAX_CACHE_FILES = 512
CACHE_VERSION = 'huayan-medium-piper1.3.0-ort1.20.1-length0.94-v1'


def request_id(request):
    value = request.get('id') if isinstance(request, dict) else None
    if type(value) is int and -(2**63) <= value < 2**63:
        return value
    if isinstance(value, str) and 0 < len(value) <= 128 and not any(ord(c)<32 for c in value):
        return value
    return None


def validate_request(request):
    if not isinstance(request, dict) or request_id(request) is None:
        raise ValueError('Expected object with a bounded id')
    text = request.get('text')
    if not isinstance(text, str) or not 1 <= len(text) <= MAX_TEXT:
        raise ValueError('text must contain 1 to 160 characters')
    if any(unicodedata.category(c).startswith('C') and c not in '\n\r\t' for c in text):
        raise ValueError('Control characters are not accepted')
    text = ' '.join(unicodedata.normalize('NFKC', text).split())
    if not text or len(text)>MAX_TEXT or '[[' in text or ']]' in text:
        raise ValueError('Expected plain short text, not raw phonemes')
    return text


def _verified_file(path, expected, limit):
    if path.is_symlink() or not path.is_file() or path.stat().st_size > limit:
        raise ValueError('Missing or unexpected speech model: '+path.name)
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024), b''):
            digest.update(block)
    if digest.hexdigest()!=expected:
        raise ValueError('Speech model checksum mismatch: '+path.name)


def wav_info(path):
    info = path.lstat()
    if not stat.S_ISREG(info.st_mode) or not 44 <= info.st_size <= MAX_WAV_BYTES:
        raise ValueError('Invalid cached audio file')
    with wave.open(str(path), 'rb') as wav:
        rate, count = wav.getframerate(), wav.getnframes()
        if wav.getnchannels()!=1 or wav.getsampwidth()!=2 or rate!=22050 or not 0 < count/rate <= 60:
            raise ValueError('Unexpected speech audio format or duration')
        # Validate that the PCM payload is complete, not just its WAV header.
        if len(wav.readframes(count))!=count*2:
            raise ValueError('Truncated cached speech audio')
    return count/rate


class SpeechWorker:
    def __init__(self, *, model_dir=MODEL_DIR, cache_dir=CACHE_DIR):
        self.model_dir = Path(model_dir)
        self.cache_dir = Path(cache_dir)
        self.voice = None
        self.syn_config = None
        self.model_load_ms = None
        self.cache_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
        if self.cache_dir.is_symlink() or self.cache_dir.stat().st_uid != os.getuid():
            raise ValueError('Speech cache must be owned by the current user')
        self.cache_dir.chmod(0o700)

    def _load(self):
        if self.voice is not None:
            return
        started = time.monotonic()
        for variable in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'):
            os.environ[variable] = '1'
        model = self.model_dir/MODEL_NAME
        config = self.model_dir/(MODEL_NAME+'.json')
        _verified_file(model, MODEL_SHA256, 70_000_000)
        _verified_file(config, CONFIG_SHA256, 32_768)
        import onnxruntime as ort
        from piper import PiperVoice, SynthesisConfig
        from piper.config import PiperConfig
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        options.add_session_config_entry('session.intra_op.allow_spinning','0')
        options.add_session_config_entry('session.inter_op.allow_spinning','0')
        self.voice = PiperVoice(config=PiperConfig.from_dict(json.loads(config.read_text())),
            session=ort.InferenceSession(str(model),sess_options=options,providers=['CPUExecutionProvider']))
        self.syn_config = SynthesisConfig(length_scale=.94,noise_scale=.5,noise_w_scale=.7)
        self.model_load_ms = (time.monotonic()-started)*1000.

    def _trim_cache(self, keep):
        # Only exact hash-named files generated by this worker are candidates.
        rows=[]
        for path in self.cache_dir.iterdir():
            if not re.fullmatch(r'[a-f0-9]{64}\.wav',path.name) or path.is_symlink():
                continue
            info=path.stat()
            if stat.S_ISREG(info.st_mode):
                rows.append((info.st_mtime_ns,info.st_size,path))
        total=sum(row[1] for row in rows)
        count=len(rows)
        for _,size,path in sorted(rows):
            if total<=MAX_CACHE_BYTES and count<=MAX_CACHE_FILES:
                break
            if path!=keep:
                path.unlink();total-=size;count-=1

    def process(self, request):
        started=time.monotonic()
        identifier=request_id(request)
        try:
            text=validate_request(request)
            digest=hashlib.sha256((CACHE_VERSION+'\0'+MODEL_SHA256+'\0'+text).encode()).hexdigest()
            path=self.cache_dir/(digest+'.wav')
            cache_hit=False
            if path.exists() and not path.is_symlink():
                try:
                    duration=wav_info(path);cache_hit=True
                except (OSError,ValueError,wave.Error,EOFError):
                    pass
            if cache_hit:
                os.utime(path,None)
            else:
                self._load()
                descriptor,pending=tempfile.mkstemp(prefix='.speech-',suffix='.wav',dir=self.cache_dir)
                os.close(descriptor)
                try:
                    with wave.open(pending,'wb') as wav:
                        self.voice.synthesize_wav(text,wav,syn_config=self.syn_config)
                    duration=wav_info(Path(pending))
                    os.replace(pending,path)
                finally:
                    if os.path.exists(pending):
                        os.unlink(pending)
            self._trim_cache(path)
            return {'id':identifier,'path':str(path),'duration_s':round(duration,4),
                    'synthesis_ms':round((time.monotonic()-started)*1000.,2),
                    'cache_hit':cache_hit,'sample_rate':22050,'channels':1,
                    'voice':'zh_CN-huayan-medium','language':'zh-CN',
                    'model_load_ms':None if self.model_load_ms is None else round(self.model_load_ms,2)}
        except Exception as exc:
            return {'id':identifier,'error':str(exc)[:240]}


def main():
    logging.basicConfig(level=logging.ERROR,stream=sys.stderr)
    worker=SpeechWorker()
    while True:
        line=sys.stdin.buffer.readline(MAX_LINE+1)
        if not line:
            break
        if len(line)>MAX_LINE:
            # Drain one overlong message without treating its tail as a command.
            while line and not line.endswith(b'\n'):
                line=sys.stdin.buffer.readline(MAX_LINE+1)
            result={'id':None,'error':'Request exceeds 4096 bytes'}
        else:
            try:
                result=worker.process(json.loads(line.decode('utf-8')))
            except (UnicodeError,ValueError):
                result={'id':None,'error':'Invalid JSON request'}
        print(json.dumps(result,ensure_ascii=False,allow_nan=False),flush=True)


if __name__=='__main__':
    main()
