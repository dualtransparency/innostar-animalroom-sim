"""Audio indication derives from decoded samples; no audio output is opened."""
import os
from pathlib import Path
import struct
import sys
import unittest

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from PySide6.QtMultimedia import QAudioBuffer, QAudioFormat
from welfare_media_ui import pcm_level_dbfs


class AudioLevelTests(unittest.TestCase):
    def make_buffer(self, values, sample_format, packing):
        fmt=QAudioFormat()
        fmt.setSampleRate(48000)
        fmt.setChannelCount(1)
        fmt.setSampleFormat(sample_format)
        return QAudioBuffer(struct.pack('<'+packing*len(values),*values),fmt)

    def test_float_signal_and_silence_have_measured_levels(self):
        half=self.make_buffer([.5,-.5]*32,QAudioFormat.SampleFormat.Float,'f')
        silent=self.make_buffer([0.]*64,QAudioFormat.SampleFormat.Float,'f')
        self.assertAlmostEqual(pcm_level_dbfs(half),-6.0206,places=3)
        self.assertEqual(pcm_level_dbfs(silent),-120.)

    def test_signed_pcm_is_normalized(self):
        half=self.make_buffer([16384,-16384]*32,QAudioFormat.SampleFormat.Int16,'h')
        self.assertAlmostEqual(pcm_level_dbfs(half),-6.0206,places=3)

    def test_unsigned_silence_and_invalid_buffer(self):
        zero=self.make_buffer([128]*64,QAudioFormat.SampleFormat.UInt8,'B')
        self.assertEqual(pcm_level_dbfs(zero),-120.)
        self.assertEqual(pcm_level_dbfs(QAudioBuffer()),-120.)


if __name__=='__main__':
    unittest.main()
