"""Offline profile/alignment UX tests; no model, API, service or device calls."""
import copy
import os
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

os.environ['QT_QPA_PLATFORM']='offscreen'
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from PySide6.QtWidgets import QApplication
from facility_execution_ui import FacilityExecutionController


class ExecutionUiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def workspace(self):
        stamp=10_000_000_000
        identity=dict(boot_id='boot',session_id='wheel',calibration_id='calibration')
        snapshot={'boot_id':'boot','base_pose':{'valid':True,'source_stamp_ns':stamp,
            'xyz':[2.,3.,0.],'yaw_rad':.4,'identity':identity},'modalities':{
            'wheel_odometry':{'data':{'vx_m_s':0.,'vy_m_s':0.,'wz_rad_s':0.}}}}
        return NS(active=True,busy=False,scenario='lab',plan=None,pose=None,
                  execution_frame=None,measured_snapshot=snapshot)

    def controller(self,callbacks=None):
        w=self.workspace();c=FacilityExecutionController(w,callbacks=callbacks,clock_ns=lambda:10_000_000_000)
        self.addCleanup(c.panel.close);self.addCleanup(c.close)
        return w,c

    def align(self,c):
        c.panel.boundary_confirm.setChecked(True);c.panel.operator_confirm.setChecked(True);c.record_alignment()
        self.assertIsNotNone(c.alignment,c.panel.status.text())

    def test_startup_and_environment_changes_do_not_call_physical_callbacks(self):
        calls=[];w,c=self.controller({'prepare':lambda _:calls.append('prepare'),'execute':lambda _:calls.append('execute'),'stop':lambda:calls.append('stop')})
        c.panel.environment.setCurrentIndex(1);c.refresh();c.panel.environment.setCurrentIndex(0)
        self.assertEqual(calls,[]);self.assertFalse(c.panel.execute_button.isEnabled())

    def test_explicit_alignment_requires_two_confirmations_and_fresh_pose(self):
        w,c=self.controller();c.record_alignment();self.assertIsNone(c.alignment)
        c.panel.boundary_confirm.setChecked(True);c.panel.operator_confirm.setChecked(True)
        w.measured_snapshot['base_pose']['source_stamp_ns']=1;c.record_alignment()
        self.assertIsNone(c.alignment);self.assertIn('stale',c.panel.status.text())
        w.measured_snapshot['base_pose']['source_stamp_ns']=10_000_000_000;c.record_alignment()
        self.assertEqual(c.alignment['odom_anchor_xyyaw'],[2.,3.,.4])

    def test_geometry_change_discards_alignment_and_review(self):
        w,c=self.controller();self.align(c);c.build_lab_route();c.rehearse()
        self.assertIsNotNone(c.review)
        c.panel.length.setValue(7.5)
        self.assertIsNone(c.alignment);self.assertIsNone(c.review);self.assertFalse(c.panel.operator_confirm.isChecked())

    def test_boot_session_change_requires_realigning(self):
        w,c=self.controller();self.align(c)
        w.measured_snapshot['base_pose']['identity']['session_id']='new-session';c.refresh()
        self.assertIsNone(c.alignment);self.assertIn('session',c.panel.status.text())

    def test_local_plan_and_rehearsal_do_not_execute(self):
        calls=[];w,c=self.controller({'execute':lambda _:calls.append('execute')})
        c.build_lab_route();c.rehearse()
        self.assertEqual(c.local_plan['kind'],'dengo_lab_mission')
        self.assertTrue(c.review['rehearsal']['passed']);self.assertEqual(calls,[])
        self.assertFalse(c.panel.execute_button.isEnabled())

    def test_animalroom_mode_refuses_manual_lab_alignment(self):
        w,c=self.controller();c.panel.environment.setCurrentIndex(1)
        c.panel.boundary_confirm.setChecked(True);c.panel.operator_confirm.setChecked(True)
        c.record_alignment()
        self.assertIsNone(c.alignment);self.assertIn('surveyed',c.panel.status.text());self.assertFalse(c.panel.align_button.isEnabled())

    def test_loading_profile_never_reuses_physical_confirmation(self):
        from facility_execution import load_profile
        w,c=self.controller();self.align(c)
        c.set_profile(load_profile('lab',{'length_m':7.,'shelf_side':'right','speed_m_s':.08}),reference=[1.,2.,.4])
        self.assertEqual(c.panel.length.value(),7.);self.assertEqual(c.panel.shelf_side.currentData(),'right')
        self.assertEqual(c.profile()['speed_m_s'],.08)
        self.assertIsNone(c.alignment);self.assertFalse(c.panel.boundary_confirm.isChecked());self.assertFalse(c.panel.operator_confirm.isChecked())

    def test_plan_change_invalidates_review_but_retains_coordinate_alignment(self):
        w,c=self.controller();self.align(c);c.build_lab_route();c.rehearse()
        alignment=copy.deepcopy(c.alignment)
        w.plan=copy.deepcopy(c.local_plan);w.plan['plan_hash']='different-plan';c.refresh()
        self.assertIsNone(c.review);self.assertEqual(c.alignment,alignment)

    def test_explicit_execute_is_once_and_retains_stop_if_callback_uncertain(self):
        calls=[]
        def execute(context):calls.append(context['task']['task_hash']);raise OSError('fixture')
        w,c=self.controller({'execute':execute,'stop':lambda:calls.append('stop')})
        self.align(c);c.build_lab_route();c.rehearse();c.set_runtime_state({'can_execute':True})
        self.assertTrue(c.panel.execute_button.isEnabled())
        c.execute_physical();c.execute_physical()
        self.assertEqual(len(calls),1);self.assertTrue(c.panel.stop_button.isEnabled())
        c.invalidate('Unexpected plan changed',clear_alignment=False)
        self.assertTrue(c.panel.stop_button.isEnabled())
        c.stop_physical();self.assertEqual(calls[-1],'stop')
        c.set_runtime_state({'stop_confirmed':True});self.assertFalse(c.execution_submitted)


if __name__=='__main__':unittest.main()
