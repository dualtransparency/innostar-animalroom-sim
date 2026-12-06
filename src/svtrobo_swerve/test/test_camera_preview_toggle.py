"""Preview-off keeps telemetry flowing; fake bitmaps only, no camera devices."""
import copy
import os
from pathlib import Path
import sys
import threading
import time
import unittest

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from PySide6.QtCore import QBuffer, QIODevice
from PySide6.QtGui import QImage, QColor
from PySide6.QtWidgets import QApplication
from twin_measurement_stream import LatestMeasurements, read_measurements
from twin_modality_strip import ModalityCards
from animalroom_modalities import FacilityModalities
from twin_display_mode import RobotDisplay
from twin_display_state import build_display_state


NOW=10_000_000_000


def sample():
    def source(data):return dict(valid=True,fresh=True,source_stamp_ns=NOW-100_000_000,data=data)
    return dict(captured_monotonic_ns=NOW,modalities=dict(
        zed=source(dict(observed_fps=15.)),
        zed_depth=source(dict(available=True,kind='zed_depth',method='opencv_sgbm_cpu',
                             unit='m',observed_fps=5.,visualization_range_m=[.3,8.])),
        thermal=source(dict(temperature=dict(available=True,unit='degC',min_c=20.,max_c=35.,center_c=23.))),
        distance=dict(source({}),channels={name:dict(valid=True,source_stamp_ns=NOW-100_000_000,
            distance_m=.8,direction_verified=True) for name in ('front','right','rear','left')}),
        wheel_odometry=source(dict(x_m=1.,y_m=2.,yaw_rad=0.,path_m=3.))),
        image_refs={name:dict(valid=True,source_stamp_ns=NOW-100_000_000,sha256='fixture')
                    for name in ('left','depth','depth_left','thermal')})


def images():
    image=QImage(8,6,QImage.Format.Format_RGB888);image.fill(QColor('#CA0000'))
    return dict.fromkeys(('left','depth','depth_left','thermal'),image)


class CameraPreviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def test_disabled_sync_reader_returns_metadata_without_reading_or_retaining_bitmaps(self):
        snapshot=sample();before=copy.deepcopy(snapshot)
        def forbidden(*args):raise AssertionError('Bitmap reader must stay idle')
        result=read_measurements(lambda:snapshot,forbidden,None,images(),{'left':'fixture'},images_enabled=False)
        self.assertEqual(result[0],before)
        self.assertEqual(result[1:3],({},{}))
        self.assertEqual(snapshot,before)

    def test_worker_discards_inflight_image_when_disabled_and_resumes_without_restart(self):
        image=images()['left'];buffer=QBuffer();buffer.open(QIODevice.OpenModeFlag.WriteOnly)
        self.assertTrue(image.save(buffer,'PNG'));raw=bytes(buffer.data())
        entered=threading.Event();release=threading.Event();metadata=[0];reads=[0]
        def snapshot_reader():
            metadata[0]+=1
            return {'serial':metadata[0],'image_refs':{'left':dict(valid=True,sha256='fixture')}}
        def image_reader(*_):
            reads[0]+=1;entered.set();release.wait(2.);return raw
        stream=LatestMeasurements(snapshot_reader,image_reader,None,hz=30)
        self.addCleanup(stream.close);self.addCleanup(release.set)
        stream.start();self.assertTrue(entered.wait(2.))
        stream.set_images_enabled(False);release.set()
        deadline=time.monotonic()+2.
        while metadata[0]<4 and time.monotonic()<deadline:time.sleep(.01)
        self.assertGreaterEqual(metadata[0],4)
        self.assertEqual(reads[0],1)
        self.assertEqual(stream.latest()[1][1:3],({},{}))
        self.assertFalse(stream.report()['images_enabled'])
        thread=stream._thread
        stream.set_images_enabled(True)
        deadline=time.monotonic()+2.
        while not stream.latest()[1][1] and time.monotonic()<deadline:time.sleep(.01)
        self.assertIn('left',stream.latest()[1][1])
        self.assertIs(stream._thread,thread)
        self.assertTrue(stream.report()['images_enabled'])

    def test_bottom_cards_clear_images_but_keep_temperature_and_ranges(self):
        cards=ModalityCards();before=sample()
        self.addCleanup(lambda:[w.close() for w in cards.widgets.values()])
        cards.set_measured(before,images(),NOW)
        self.assertIsNotNone(cards.rgb.image)
        cards.set_camera_preview(False)
        cards.set_measured(before,images(),NOW)
        for key in ('rgb','thermal','depth'):
            self.assertIsNone(cards.widgets[key].image)
            self.assertEqual(cards.state[key]['placeholder'],'Preview off')
        self.assertEqual(cards.state['thermal']['center_c'],23.)
        self.assertEqual(cards.state['ranges']['valid_count'],4)
        cards.set_camera_preview(True);cards.set_measured(before,images(),NOW)
        self.assertIsNotNone(cards.rgb.image)
        self.assertNotIn('placeholder',cards.state['rgb'])

    def test_observe_data_off_retains_odometry_and_mission_state(self):
        widget=FacilityModalities();self.addCleanup(widget.close)
        status=dict(state='running',stage='navigate',progress=.5,elapsed_s=10.)
        synthetic={key:{'image':images()['left'],'target_id':'test','captured_sim_s':10.}
                   for key in ('rgb','depth')}
        widget.set_camera_preview(False)
        widget.set_simulation(status,[1.,2.,0.],3.,synthetic)
        widget.set_measured(sample(),images(),NOW)
        self.assertEqual(widget.state['simulation']['state'],'running')
        self.assertEqual(widget.sim_progress.value(),500)
        self.assertTrue(widget.state['measured']['odometry_valid'])
        for tiles in (widget.sim_tiles,widget.measured_tiles):
            for tile in tiles.values():
                self.assertIsNone(tile.image)
                self.assertEqual(tile.preview.text(),'Preview off')
        widget.set_camera_preview(True)
        widget.set_measured(sample(),images(),NOW)
        self.assertIsNotNone(widget.measured_tiles['left'].image)

    def test_fullscreen_off_clears_all_camera_sources_without_affecting_task(self):
        widget=RobotDisplay();self.addCleanup(widget.close)
        display=build_display_state(sample(),{})
        widget.set_data(display,images())
        task_before=widget.task_status.text()
        widget.set_camera_preview(False);widget.set_data(display,images())
        self.assertEqual(widget.task_status.text(),task_before)
        self.assertEqual(widget.rgb_status.text(),'Preview off')
        for view in (widget.camera_images['left'],widget.depth_image,widget.thermal_image):
            self.assertIsNone(view.image)
            self.assertEqual(view.placeholder,'Camera preview off')
        widget.set_facility_state(dict(state='paused',stage='navigate'),
            {'base_pose':{'xyz':[0,0,0],'quaternion_wxyz':[1,0,0,0]}},
            images={'rgb':{'image':images()['left']}})
        self.assertIsNone(widget.camera_images['left'].image)
        self.assertEqual(widget.rgb_status.text(),'Preview off')
        self.assertIn('Paused',widget.task_status.text())


if __name__=='__main__':unittest.main()
