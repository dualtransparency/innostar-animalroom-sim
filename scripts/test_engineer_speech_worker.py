#!/usr/bin/env python3
"""Protocol and cache checks without model inference or sound playback."""
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import wave

import engineer_speech_worker as speech


class FakeVoice:
    def synthesize_wav(self,text,wav,syn_config=None):
        wav.setnchannels(1);wav.setsampwidth(2);wav.setframerate(22050)
        wav.writeframes(b'\x00\x00'*2205)


class WorkerTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(prefix='speech-worker-check-')
        self.path=Path(self.tmp.name)
        self.worker=speech.SpeechWorker(cache_dir=self.path/'cache')

    def tearDown(self):self.tmp.cleanup()

    def make_voice(self):
        self.worker.voice=FakeVoice();self.worker.syn_config=None

    def test_request_bounds_reject_without_loading_runtime(self):
        bad=[None,[],{}, {'id':'a'}, {'id':True,'text':'你好'}, {'id':'a','text':'x'*161},
             {'id':'a','text':'\x00'}, {'id':'a','text':'[[phonemes]]'}, {'id':'a','text':'\n\t'}]
        with patch.object(self.worker,'_load',side_effect=AssertionError('No model')):
            for request in bad:self.assertIn('error',self.worker.process(request))
        self.assertIsNone(self.worker.voice)

    def test_normalization_and_hash_cache_before_model_load(self):
        self.make_voice()
        first=self.worker.process({'id':'first','text':' 路线校验通过。 '})
        self.assertNotIn('error',first);self.assertFalse(first['cache_hit'])
        self.worker.voice=None
        with patch.object(self.worker,'_load',side_effect=AssertionError('Cache must avoid model')):
            second=self.worker.process({'id':'second','text':'路线校验通过。'})
        self.assertTrue(second['cache_hit']);self.assertEqual(first['path'],second['path'])
        self.assertEqual(second['duration_s'],.1)
        self.assertEqual(Path(first['path']).parent,self.worker.cache_dir)
        self.assertEqual(Path(first['path']).stat().st_mode&0o777,0o600)

    def test_corrupt_cached_wave_is_replaced(self):
        self.make_voice();request={'id':'a','text':'开始规划。'}
        first=self.worker.process(request);Path(first['path']).write_bytes(b'broken')
        second=self.worker.process(request)
        self.assertFalse(second['cache_hit']);self.assertEqual(speech.wav_info(Path(second['path'])),.1)

    def test_wave_payload_and_format_are_verified(self):
        self.make_voice();result=self.worker.process({'id':'a','text':'开始规划。'})
        path=Path(result['path']);path.write_bytes(path.read_bytes()[:-10])
        with self.assertRaises(ValueError):speech.wav_info(path)

    def test_cache_trimming_preserves_unrelated_files(self):
        self.make_voice();unrelated=self.worker.cache_dir/'notes.txt';unrelated.write_text('keep')
        with patch.object(speech,'MAX_CACHE_FILES',2):
            for i in range(4):self.worker.process({'id':i,'text':f'第{i}条测试。'})
        self.assertEqual(len(list(self.worker.cache_dir.glob('*.wav'))),2)
        self.assertEqual(unrelated.read_text(),'keep')

    def test_cache_symlink_does_not_write_external_target(self):
        self.make_voice();request={'id':'a','text':'开始规划。'}
        result=self.worker.process(request);path=Path(result['path'])
        target=self.path/'unrelated.wav';target.write_bytes(b'keep')
        path.unlink();path.symlink_to(target)
        result=self.worker.process(request)
        self.assertNotIn('error',result);self.assertEqual(target.read_bytes(),b'keep')
        self.assertFalse(path.is_symlink())

    def test_invalid_model_hash_is_rejected(self):
        model=self.path/'model';model.write_bytes(b'not ONNX')
        with self.assertRaises(ValueError):speech._verified_file(model,'0'*64,100)

    def test_overlong_protocol_line_is_drained_once(self):
        proc=subprocess.run([sys.executable,str(Path(speech.__file__))],
            input='x'*8000+'\n'+json.dumps({'id':'next','text':'[[bad]]'})+'\n',
            text=True,capture_output=True,timeout=5)
        rows=[json.loads(line) for line in proc.stdout.splitlines()]
        self.assertEqual(proc.returncode,0,proc.stderr)
        self.assertEqual(len(rows),2);self.assertEqual(rows[1]['id'],'next')
        self.assertTrue(all('error' in row for row in rows))


if __name__=='__main__':unittest.main()
