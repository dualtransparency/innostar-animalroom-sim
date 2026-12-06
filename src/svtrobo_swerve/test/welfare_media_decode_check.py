#!/usr/bin/env python3
"""Decode supplied media offscreen, without an audio output or robot client.

This is an explicit smoke check, not part of ordinary dashboard startup.
Run with .venv-whole-robot/bin/python. No speaker device is opened.
Use --media-id V10 --media-id V11 to check selected catalog entries only.
"""
import argparse
import json
import os
from pathlib import Path
import sys
import time

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))

from PySide6.QtCore import QCoreApplication, QUrl
from PySide6.QtMultimedia import QAudioBufferOutput, QMediaPlayer, QVideoSink
from welfare_media import load_catalog, media_path


def main(argv=None):
    items = [item for item in load_catalog()['items']
             if item['kind'] in ('audio', 'video')]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--media-id', action='append', choices=[item['id'] for item in items],
                        help='Check only this audio/video ID; repeat for more IDs.')
    args = parser.parse_args(argv)
    if args.media_id:
        items = [item for item in items if item['id'] in args.media_id]
    if not items:
        parser.error('The catalog contains no audio/video media to check.')
    app = QCoreApplication.instance() or QCoreApplication([])
    results = []
    for item in items:
        player = QMediaPlayer()
        # Deliberately never create/attach QAudioOutput: buffers go to memory.
        audio = QAudioBufferOutput()
        video = QVideoSink()
        player.setAudioBufferOutput(audio)
        player.setVideoSink(video)
        seen = {'audio_buffers': 0, 'video_frames': 0, 'errors': []}

        def audio_frame(buffer):
            if buffer.isValid() and buffer.sampleCount() > 0:
                seen['audio_buffers'] += 1

        def video_frame(frame):
            if frame.isValid() and not frame.toImage().isNull():
                seen['video_frames'] += 1

        audio.audioBufferReceived.connect(audio_frame)
        video.videoFrameChanged.connect(video_frame)
        player.errorOccurred.connect(lambda error, message: seen['errors'].append(message))
        player.setSource(QUrl.fromLocalFile(str(media_path(item))))
        player.play()
        until = time.monotonic()+8
        while time.monotonic() < until and not seen['errors']:
            app.processEvents()
            if seen['audio_buffers'] and (item['kind']=='audio' or seen['video_frames']):
                break
            time.sleep(.01)
        result = dict(id=item['id'], duration_ms=player.duration(), **seen)
        result['passed'] = bool(seen['audio_buffers'] and not seen['errors'] and
                                (item['kind']=='audio' or seen['video_frames']))
        player.stop()
        player.setSource(QUrl())
        player.setAudioBufferOutput(None)
        player.setVideoSink(None)
        results.append(result)
        print(json.dumps(result), flush=True)
        del player, audio, video
        app.processEvents()
    assert results and len(results)==len(items) and all(r['passed'] for r in results), results
    print(json.dumps({'passed': len(results), 'audio_device_opened': False,
                      'physical_robot_client': False}))


if __name__ == '__main__':
    main()
