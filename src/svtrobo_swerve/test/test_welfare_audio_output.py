"""Output selection regression without constructing any native audio device."""
import os
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from PySide6.QtCore import QObject
from PySide6.QtWidgets import QApplication
from welfare_media_ui import QtMediaBackend, select_segment_audio_output


class Device:
    def __init__(self,name=None):
        self.name=name

    def isNull(self):
        return self.name is None

    def id(self):
        return self.name

    def description(self):
        return self.name


class Audio:
    def __init__(self,calls):
        self.calls=calls
        self.selected=Device('old HDMI')
        self.reject=False

    def setMuted(self,value):
        self.calls.append(('mute',value))

    def setVolume(self,value):
        self.calls.append(('gain',value))

    def setDevice(self,device):
        self.calls.append(('device',device.name))
        if not self.reject:
            self.selected=device

    def device(self):
        return self.selected


class Player:
    def __init__(self,calls):
        self.calls=calls

    def stop(self):
        self.calls.append(('stop',))

    def setSource(self,url):
        self.calls.append(('source',url.toString()))

    def play(self):
        self.calls.append(('play',))


class BackendFixture(QtMediaBackend):
    """Run production play() using an in-memory output and player."""
    def __init__(self):
        QObject.__init__(self)
        self.calls=[]
        self.player=Player(self.calls)
        self.audio=Audio(self.calls)
        self.default=Device('HDMI')
        self.queries=0
        self._default_audio_output=self.query
        self._active=False
        self._generation=0

    def query(self):
        self.queries+=1
        return self.default


class SegmentOutputTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app=QApplication.instance() or QApplication([])

    def test_queued_eof_once_and_stop_or_replacement_invalidates_old_eof(self):
        b=BackendFixture()
        b._QMediaPlayer=SimpleNamespace(MediaStatus=SimpleNamespace(EndOfMedia='eof'))
        ends=[]
        b.ended.connect(lambda:ends.append('ended'))
        b.play('/tmp/first.mp3')
        b._media_status('eof')
        b._media_status('eof')
        self.assertEqual(ends,[])
        self.app.processEvents()
        self.assertEqual(ends,['ended'])
        b.play('/tmp/second.mp3')
        b._media_status('eof')
        b.stop()
        self.app.processEvents()
        self.assertEqual(ends,['ended'])
        b.play('/tmp/third.mp3')
        b._media_status('eof')
        b.play('/tmp/replacement.mp3')
        self.app.processEvents()
        self.assertTrue(b._active)
        self.assertEqual(ends,['ended'])
        b._media_status('eof')
        self.app.processEvents()
        self.assertEqual(ends,['ended','ended'])

    def test_hotplug_default_selected_at_next_segment_only_before_unmute(self):
        b=BackendFixture()
        b.play('/tmp/fixture.mp3',volume=10)
        self.assertEqual(b.audio.selected.name,'HDMI')
        b.default=Device('USB CD002-AUDIO')
        self.assertEqual(b.audio.selected.name,'HDMI')
        self.assertEqual(b.queries,1)
        b.calls.clear()
        b.play('/tmp/fixture.mp3',volume=10)
        self.assertEqual(b.queries,2)
        self.assertEqual(b.output_status['name'],'USB CD002-AUDIO')
        self.assertLess(b.calls.index(('mute',True)),b.calls.index(('device','USB CD002-AUDIO')))
        self.assertLess(b.calls.index(('device','USB CD002-AUDIO')),b.calls.index(('mute',False)))
        self.assertIn(('gain',.1),b.calls)
        self.assertEqual(b.calls[-1],('play',))

    def test_missing_device_never_starts_audible_media(self):
        b=BackendFixture()
        b.default=Device()
        with self.assertRaisesRegex(RuntimeError,'No system audio output'):
            b.play('/tmp/fixture.mp3')
        self.assertNotIn(('play',),b.calls)
        self.assertNotIn(('mute',False),b.calls)
        self.assertFalse(b._active)
        self.assertFalse(b.output_status['available'])

    def test_muted_video_can_decode_with_no_audio_device(self):
        b=BackendFixture()
        b.default=Device()
        b.play('/tmp/fixture.mp4',muted=True,video=True)
        self.assertIn(('play',),b.calls)
        self.assertNotIn(('mute',False),b.calls)
        self.assertFalse(b.output_status['available'])

    def test_decode_only_never_queries_output(self):
        def forbidden():
            raise AssertionError('An audio device was queried')
        status=select_segment_audio_output(None,forbidden)
        self.assertTrue(status['decode_only'])
        self.assertFalse(status['available'])

    def test_failed_device_assignment_is_not_reported_as_success(self):
        b=BackendFixture()
        b.audio.reject=True
        with self.assertRaisesRegex(RuntimeError,'could not be assigned'):
            b.play('/tmp/fixture.mp3')
        self.assertNotIn(('play',),b.calls)
        self.assertFalse(b.output_status['available'])


if __name__=='__main__':
    unittest.main()
