# Local Mandarin speech runtime

The Studio engineer announcer uses one local voice: `zh_CN-huayan-medium`.
The fixed model is downloaded by `scripts/setup_engineer_speech.sh` into
`~/.local/share/dengo/speech-tools/models/`; the 63,201,294-byte ONNX binary is
not copied into this repository. `model_metadata.json` pins its Hugging Face
revision and SHA256, plus the matching configuration and upstream model card.

Runtime: Piper 1.3.0, ONNX Runtime 1.20.1, NumPy 1.26.4. These are deliberately
pinned, not automatically upgraded to the newest upstream release. Wheels and
the Mandarin eSpeak phonemizer are installed into a dedicated virtual
environment. No GPU, Torch, system package update, ROS Python changes, server,
cloud request, or runtime model download is required. One persistent worker
keeps the model loaded on cache misses; repeated fixed announcements load a
cached WAV before importing the inference runtime.

Setup prewarms the engineering event vocabulary and its simulation-prefixed
variants without playback (`SPEECH_PREWARM=0` skips this optional setup step).
On the target host, 67 distinct phrases took 36.54 seconds in total and occupied
6.54 MB. Cold synthesis was 2.97 seconds including a 2.52-second initial model
load; a warm 13-character sentence took 0.53 seconds, while a cached sentence
took 0.29 ms. The synthesis subprocess peaked at about 260 MiB RSS in that run;
these measurements are not guaranteed under different system load.

ONNX intra-op and inter-op thread counts are both one, execution is sequential,
and idle thread spinning is disabled. Output is 22050 Hz, mono, signed 16-bit
PCM. The application owns playback separately. This worker only creates WAVs;
it cannot execute robot actions or open sound devices.

## Protocol

Run `~/.local/share/dengo/speech-tools/bin/python -u scripts/engineer_speech_worker.py`.
Send one JSON object per line: `{"id":"example","text":"语音播报已就绪。"}`.
The reply has the same `id`, an absolute `path`, `duration_s`, `synthesis_ms`,
and `cache_hit`; failures return `id` and `error`. Text is bounded to 160
characters, input lines to 4096 bytes. Only internally hash-named WAVs under
`~/.cache/dengo/speech/` are generated. That dedicated cache is limited to
64 MiB and 512 files; unrelated names and symlinks are not pruned.

The text cache key includes model hash and synthesis version. Normalization,
speech rate, or model changes require a cache-version change. This is not
automatic speech recognition, a microphone recorder, or a speech command path.

## Sources and licensing

- [Piper source and Python API](https://github.com/OHF-Voice/piper1-gpl/tree/v1.3.0):
  GPL-3.0-or-later. The installed wheel's `COPYING` is retained as `LICENSE.piper`.
- [Voice model card](https://huggingface.co/rhasspy/piper-voices/blob/a6a610ca99eea18a5730d7db5b46ad129b80d5ac/zh/zh_CN/huayan/medium/MODEL_CARD):
  one Chinese speaker, 22050 Hz. The card explicitly lists the **dataset license
  as Unknown**. Repository-level MIT metadata does not establish those dataset
  rights; retain this provenance when evaluating redistribution or commercial use.

No statement about real robot execution may be inferred from successful WAV
synthesis or playback; those facts must come from the execution state observer.
