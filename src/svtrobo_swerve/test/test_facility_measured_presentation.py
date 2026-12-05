"""Physical Facility labels/freshness with supplied fixtures only; no interfaces."""
import copy
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from PySide6.QtGui import QColor, QImage
from PySide6.QtWidgets import QApplication
from twin_display_mode import RobotDisplay
from animalroom_modalities import FacilityModalities

NOW = 10_000_000_000
STAMP = NOW-100_000_000


def fixture():
    def record(data):
        return dict(valid=True, fresh=True, source_stamp_ns=STAMP, data=data)
    data = dict(captured_monotonic_ns=NOW,
        base_pose=dict(valid=True, source_stamp_ns=STAMP, xyz=[1.,2.,0.], yaw_rad=.2),
        modalities=dict(
            zed=record(dict(observed_fps=15.)),
            zed_depth=record(dict(available=True, kind='zed_depth', method='opencv_sgbm_cpu',
                                 unit='m', observed_fps=5., visualization_range_m=[.3,8.])),
            thermal=record(dict(observed_fps=25., temperature=dict(available=True,unit='degC',
                min_c=20.,max_c=35.,center_c=23.,calibration_verified=False))),
            zed_imu=dict(record(dict(yaw_rad=.2,vertical_wz_rad_s=.03,bias_ready=True)),yaw_valid=True),
            wheel_odometry=dict(record(dict(x_m=1.,y_m=2.,yaw_rad=.2,vx_m_s=.1,vy_m_s=0.,
                path_m=.2,feedback=dict(wheel_rpm=[1.]*4,steering_rad=[0.]*4))),hardware_feedback_valid=True),
            distance=dict(record(dict(direction_mapping_verified=True)),channels={
                key:dict(valid=True,source_stamp_ns=STAMP,distance_m=1.,direction_verified=True)
                for key in ('front','right','rear','left')})),
        image_refs={key:dict(valid=True,source_stamp_ns=STAMP)
                    for key in ('left','depth_left','depth','thermal')})
    image=QImage(48,32,QImage.Format.Format_RGB888);image.fill(QColor('#9A573A'))
    images={key:image.copy() for key in ('left','depth_left','depth','thermal')}
    frame=dict(base_pose=dict(xyz=[4.,3.,0.],yaw_rad=.4),joints={'held_joint':1.},
               unverified_display_joints=['held_joint'])
    status=dict(source='measured_robot_feedback',state='running',stage='navigate',
                current_target_id='LAB-1-UPPER',progress=.2,elapsed_s=5.)
    scene=dict(bounds=[-.65,-1.5,7.35,1.5],rooms=[],boxes=[],inspection_targets=[],task_targets=[])
    return data,images,frame,status,scene


class FacilityMeasuredPresentationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app=QApplication.instance() or QApplication([])

    def widget(self):
        item=RobotDisplay();self.addCleanup(item.close);return item

    def show(self,widget,data,images,frame,status,scene,now=NOW):
        with patch('twin_display_mode.time.monotonic_ns',return_value=now):
            widget.set_facility_state(status,frame,scenario='lab',scene=scene,
                route=[[0.,0.],[4.,3.]],travelled_m=.2,measured_snapshot=data,measured_images=images)

    def test_measured_sensors_and_aligned_map_keep_sources_and_cad_image(self):
        w=self.widget();data,images,frame,status,scene=fixture();original=copy.deepcopy(data)
        self.show(w,data,images,frame,status,scene)
        self.assertEqual(w.presentation_source,'measured_robot_feedback')
        self.assertIn('MANUAL ALIGNMENT',w.footer_source.text())
        self.assertIn('MEASURED',w.stage_badge.text())
        self.assertIs(w.map_stack.currentWidget(),w.facility_map)
        self.assertIsNotNone(w.camera_images['left'].image)
        self.assertIsNotNone(w.depth_image.image)
        self.assertIsNotNone(w.thermal_image.image)
        self.assertIn('35.0',w.thermal_metrics.text())
        self.assertTrue(w.imu.data['valid'])
        self.assertEqual(w.chassis_plot.distance['valid_count'],4)
        self.assertIn('ARM FEEDBACK 0/14',w.robot_status.text())
        self.assertIn('unverified',w.robot_note.text())
        cad=images['left'];w.set_facility_image(cad)
        self.show(w,data,images,frame,status,scene)
        self.assertIs(w.robot_image.image,cad)
        self.assertEqual(w.presentation_source,'measured_robot_feedback')
        self.assertEqual(data,original)

    def test_expired_samples_clear_sensors_and_label_held_pose(self):
        w=self.widget();data,images,frame,status,scene=fixture()
        self.show(w,data,images,frame,status,scene)
        w.set_facility_image(images['left'])
        self.show(w,data,images,frame,status,scene,now=NOW+1_000_000_000)
        self.assertIn('HELD',w.stage_badge.text())
        self.assertIn('feedback unavailable',w.robot_status.text())
        self.assertEqual(w.heading.text(),'ALIGNED MAP HEADING —')
        self.assertIsNone(w.thermal_image.image)
        self.assertIsNone(w.camera_images['left'].image)
        self.assertIsNone(w.depth_image.image)
        self.assertFalse(w.imu.data['valid'])
        self.assertEqual(w.chassis_plot.distance['valid_count'],0)
        self.assertIsNotNone(w.robot_image.image)

    def test_stop_intent_available_through_all_physical_task_phases(self):
        w=self.widget();data,images,frame,status,scene=fixture();calls=[]
        w.stop_requested.connect(lambda:calls.append('stop'))
        phases=('running','preparing','dispatching','dwelling','capturing','recovering_obstacle',
                'paused_obstacle','stopping','requires_intervention')
        for phase in phases:
            self.show(w,data,images,frame,dict(status,state=phase),scene)
            self.assertTrue(w.stop_button.isEnabled(),phase)
        self.assertEqual(calls,[])
        w.stop_button.click();self.assertEqual(calls,['stop'])
        self.show(w,data,images,frame,dict(status,state='completed'),scene)
        self.assertFalse(w.stop_button.isEnabled())

    def test_return_to_simulation_clears_measured_sensor_claims(self):
        w=self.widget();data,images,frame,status,scene=fixture()
        self.show(w,data,images,frame,status,scene)
        w.set_facility_state({'state':'running'},frame,scenario='lab',scene=scene)
        self.assertEqual(w.presentation_source,'simulation')
        self.assertIsNone(w.thermal_image.image)
        self.assertEqual(w.imu.data,{})
        self.assertIn('SIMULATION',w.footer_source.text())

    def test_observe_page_has_measured_map_and_no_synthetic_camera_substitution(self):
        w=FacilityModalities();self.addCleanup(w.close)
        data,images,frame,status,scene=fixture()
        w.set_simulation({},frame,images={'rgb':images['left']})
        w.set_simulation(status,frame,.2,images={'rgb':images['left']})
        w.set_measured(data,images,NOW)
        self.assertIn('MEASURED',w.map_heading.text())
        self.assertIn('Aligned measured map',w.sim_pose.text())
        self.assertNotIn('s simulated',w.sim_pose.text())
        self.assertIsNone(w.sim_tiles['rgb'].image)
        self.assertIsNotNone(w.measured_tiles['left'].image)
        self.assertIn('manual start alignment',w.measured_note.text())
        self.assertFalse(w.state['measured']['facility_localization_verified'])
        w.set_simulation(dict(status,stale=True),frame,.2)
        self.assertIn('feedback stale / last pose only',w.sim_pose.text())
        self.assertFalse(w.state['simulation']['pose_valid'])


if __name__=='__main__':unittest.main()
