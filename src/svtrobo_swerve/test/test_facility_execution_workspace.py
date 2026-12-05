"""Thread orchestration tests with no physical client, service or native model."""
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from facility_execution_workspace import ExecutionSession, FacilityExecutionIntegration


class Runner:
    def __init__(self):
        self.state='draft';self.ticks=0;self.dispatches=0
    def status(self):
        return dict(state=self.state,stop_confirmed=self.state in ('ready','cancelled','completed'))
    def review(self, obs):
        if not obs['valid']:raise ValueError('invalid observation')
        self.state='ready';return self.status()
    def start(self, obs):
        if not obs['valid'] or self.state!='ready':raise ValueError('not ready')
        self.state='dwelling';return self.status()
    def tick(self, obs):
        self.ticks+=1
        if obs.get('cancel_requested'):self.state='cancelled'
        return self.status()
    def cancel(self, reason):
        self.state='cancelled';return self.status()


class SessionTests(unittest.TestCase):
    def session(self):
        heartbeats=[]
        runner=Runner()
        adapter=SimpleNamespace(client=SimpleNamespace(heartbeat=lambda:heartbeats.append(1)),
                                manual_cancel_requested=lambda:False)
        def read():
            return dict(valid=True,pose_xyyaw=[0.,0.,0.],captured_monotonic_s=time.monotonic(),
                        odometry_identity=dict(boot_id='b',session_id='s',calibration_id='c'),stationary=True)
        result=ExecutionSession(runner,adapter,read)
        self.addCleanup(result.close)
        return result,heartbeats

    def test_construct_and_review_cannot_start_worker_or_heartbeat(self):
        s,h=self.session();s.review()
        self.assertIsNone(s.thread);self.assertEqual(h,[]);self.assertEqual(s.runner.ticks,0)

    def test_worker_keeps_polling_without_render_loop(self):
        s,h=self.session();s.review();s.start()
        deadline=time.monotonic()+1
        while len(h)<2 and time.monotonic()<deadline:time.sleep(.01)
        self.assertGreaterEqual(len(h),2);self.assertTrue(s.active)
        self.assertGreaterEqual(s.runner.ticks,2)
        s.cancel();s.thread.join(1)
        self.assertFalse(s.active);self.assertEqual(s.snapshot()[0]['state'],'cancelled')

    def test_explicit_start_is_single_use(self):
        s,_=self.session();s.review();s.start()
        with self.assertRaises(ValueError):s.start()
        s.cancel();s.thread.join(1)
        with self.assertRaises(ValueError):s.start()

    def test_manual_stop_during_dwell_terminates_whole_task(self):
        s,_=self.session();s.review();s.start()
        s.adapter.manual_cancel_requested=lambda:True
        s.thread.join(1)
        self.assertEqual(s.snapshot()[0]['state'],'cancelled')

    def test_read_failure_requests_stop(self):
        s,_=self.session();s.review();s.start()
        def fail():raise OSError('telemetry unavailable')
        s.snapshot_reader=fail;s.thread.join(1)
        self.assertFalse(s.active);self.assertEqual(s.snapshot()[0]['state'],'cancelled')

    def test_unconfirmed_stop_retains_ownership_after_worker_exit(self):
        s,_=self.session()
        s.thread=SimpleNamespace(is_alive=lambda:False)
        s.latest_status=dict(state='requires_intervention',stop_confirmed=False)
        self.assertTrue(s.active)
        s.runner.reconcile_stop=lambda:dict(state='cancelled',stop_confirmed=True)
        s.reconcile()
        self.assertFalse(s.active)


class MeasuredPresentationTests(unittest.TestCase):
    def integration(self):
        from facility_execution import load_profile,make_alignment
        obs=dict(valid=True,pose_xyyaw=[5.,2.,.3],captured_monotonic_s=time.monotonic(),
                 odometry_identity=dict(boot_id='b',session_id='s',calibration_id='c'),stationary=True,
                 joint_positions_rad_m={'j1':.2},joint_quality={'j1':{'valid':True}})
        alignment=make_alignment(load_profile(),[1.,1.,0.],obs,operator_confirmed=True,boundary_confirmed=True)
        item=FacilityExecutionIntegration.__new__(FacilityExecutionIntegration)
        item.physical_display=True
        item.session=SimpleNamespace(runner=SimpleNamespace(alignment=alignment))
        item.workspace=SimpleNamespace(measured_snapshot=obs,pose=SimpleNamespace(frame=lambda:{
            'base_pose':{'xyz':[0.,0.,0.],'quaternion_wxyz':[1.,0.,0.,0.]},'joints':{'j1':.8,'j2':.5}}))
        return item

    def test_reboot_or_odom_reset_cannot_use_old_map_transform(self):
        item=self.integration()
        self.assertAlmostEqual(item.measured_frame()['base_pose']['xyz'][0],1.)
        item.workspace.measured_snapshot['odometry_identity']['session_id']='reset'
        self.assertIsNone(item.measured_frame())

    def test_missing_joint_feedback_is_explicitly_held_unverified(self):
        item=self.integration();frame=item.measured_frame()
        self.assertEqual(frame['joints']['j1'],.2)
        self.assertEqual(frame['unverified_display_joints'],['j2'])
        self.assertFalse(frame['joint_quality']['j2']['valid'])
        self.assertEqual(frame['joint_quality']['j2']['source'],'held_unverified_display_pose')


if __name__=='__main__':unittest.main()
