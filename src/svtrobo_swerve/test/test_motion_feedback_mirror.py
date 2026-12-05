"""Pure/temporary-file program feedback tests; no robot paths or devices."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import motion_feedback_mirror as mirror
import upper_body_telemetry as upper


class MotionFeedbackMirrorTests(unittest.TestCase):
    def setUp(self):
        self.identity = dict(boot_id=mirror.BOOT_ID, session_id='session', request_id='request',
                             ticket_id='ticket', plan_hash='a'*64)
        common = dict(self.identity, monotonic_s=100.)
        self.state = dict(common, schema_version=1, kind='gui_motion_plan_v1', phase='running',
                          active_segment_index=1, base_velocity=[.02, 0., 0.])
        self.control = dict(common, schema_version=1, kind='gui_motion_plan_input_v1', active=True,
            awaiting_terminal=True, execution_enabled=True, ready=True, neutral=True,
            manual_armed=False, arm_resident_owner=None)
        self.lease = dict(common, schema_version=1, kind='motion_program_lease_v1', phase='running',
                          segment_index=1, **{'continue':True})
        self.arms = dict(common, phase='running', segment_index=1, states={}, targets_rad={})
        self.before = dict(self.identity, limits={})
        for bus in mirror.MAPPING:
            for motor in range(1, 8):
                key = f'{bus}:{motor}'
                self.arms['states'][key] = dict(position_rad=motor*.1, velocity_rad_s=.02,
                    reported_torque_Nm=.3, mos_temperature_C=28., rotor_temperature_C=27.,
                    status_nibble=1, time=99.98)
                self.arms['targets_rad'][key] = 9.
                self.before['limits'][key] = [12.5, 30., 10.]
        samples = {(bus, code):(values, 99.97) for bus in mirror.MAPPING
            for code, values in ((1,[250,251,245,240,235,230]), (0x33,[28]*6), (0x35,[0]*6))}
        self.hands = dict(common, phase='running', segment_index=1,
            actual_raw={b:[1]*6 for b in mirror.MAPPING}, target_raw={b:[2]*6 for b in mirror.MAPPING},
            measured_fields=mirror.capture_hand_fields(samples))

    def snapshot(self):
        return mirror.program_snapshot(self.state,self.control,self.lease,self.arms,self.before,
                                       self.hands,7,now=100.)

    def test_measured_feedback_26_joints_not_target_and_receive_times_preserved(self):
        result = self.snapshot()
        self.assertTrue(result['online'])
        self.assertEqual(len(result['joints']),26)
        joint=result['joints']['openarm_left_joint4']
        self.assertAlmostEqual(joint['position_rad'],.4)
        self.assertEqual(joint['monotonic_ns'],99_980_000_000)
        self.assertAlmostEqual(result['arms']['left']['4']['position_deg'],22.9183118052)
        finger=result['joints']['rh_index_mcp_pitch']
        self.assertEqual(finger['raw_0_255'],245)
        self.assertEqual(finger['monotonic_ns'],99_970_000_000)
        self.assertFalse(result['pose_mapping_verified'])
        self.assertEqual(result['missing_arm_ids'],{'left':[],'right':[]})

    def test_every_identity_layer_and_source_schema_must_match(self):
        for name in ('control','lease','arms','before','hands'):
            for field in mirror.IDENTITY:
                with self.subTest(name=name,field=field):
                    self.setUp();getattr(self,name)[field]='other'
                    r=self.snapshot()
                    if name in ('control','lease'):self.assertFalse(r['online'])
                    if name in ('arms','before'):self.assertFalse(r['arms']['left'])
                    if name=='hands':self.assertFalse(r['hands']['left']['valid'])
        for name in ('state','control','lease'):
            for field,value in (('schema_version',True),('kind','other')):
                self.setUp();getattr(self,name)[field]=value
                self.assertFalse(self.snapshot()['online'])

    def test_publication_heartbeats_cannot_refresh_measurements(self):
        self.arms['states']['can0:4']['time']=99.84
        self.arms['states']['can1:3']['time']=100.01
        self.hands['measured_fields']['can0']['position_raw']['receive_monotonic_s']=99.79
        self.hands['measured_fields']['can1']['fault_raw']['receive_monotonic_s']=99.49
        r=self.snapshot()
        self.assertFalse(r['joints']['openarm_left_joint4']['valid'])
        self.assertEqual(r['joints']['openarm_left_joint4']['monotonic_ns'],99_840_000_000)
        self.assertFalse(r['joints']['openarm_right_joint3']['valid'])
        self.assertFalse(r['hands']['left']['valid']);self.assertFalse(r['hands']['right']['valid'])

    def test_no_measured_hand_times_does_not_use_actual_or_target_raw(self):
        del self.hands['measured_fields']
        r=self.snapshot()
        self.assertTrue(r['online'])
        self.assertEqual(len(r['joints']),14)
        self.assertFalse(r['hands']['left']['fields'])

    def test_stale_lease_cancelled_input_and_segment_mismatch_are_offline(self):
        for name,field,value in (('state','monotonic_s',99.74),('control','monotonic_s',100.1),
            ('lease','monotonic_s',99.74),('lease','continue',False),('control','active',False),
            ('control','execution_enabled',False),('control','neutral',False),
            ('control','manual_armed',True),('control','arm_resident_owner','resident'),
            ('lease','segment_index',0),('state','active_segment_index',True)):
            with self.subTest(name=name,field=field):
                self.setUp();getattr(self,name)[field]=value
                self.assertFalse(self.snapshot()['online'])

    def test_bad_motor_fault_hand_fault_temperature_and_nonfinite_scale(self):
        self.arms['states']['can0:1']['status_nibble']=8
        self.arms['states']['can0:2']['position_rad']=float('nan')
        self.before['limits']['can0:3']=[12.5,True,10]
        self.hands['measured_fields']['can0']['fault_raw']['values'][0]=1
        self.hands['measured_fields']['can1']['temperature_raw']['values'][0]=45
        r=self.snapshot()
        self.assertEqual(r['missing_arm_ids']['left'],[1,2,3])
        self.assertNotIn('openarm_left_joint2',r['joints'])
        self.assertNotIn('openarm_left_joint3',r['joints'])
        self.assertFalse(r['hands']['left']['valid']);self.assertFalse(r['hands']['right']['valid'])
        json.dumps(r,allow_nan=False)

    def test_worker_segment_and_time_are_independent_per_modality(self):
        self.arms['segment_index']=0;self.hands['monotonic_s']=99.84
        r=self.snapshot()
        self.assertFalse(r['online']);self.assertFalse(r['joints'])

    def test_capture_copies_bytes_and_timestamp_without_now(self):
        values=[1,2,3,4,5,6];samples={('can0',1):(values,4.2)}
        copied=mirror.capture_hand_fields(samples)
        values[0]=99;samples[('can0',1)]=([7]*6,8.)
        self.assertEqual(copied['can0']['position_raw'],
                         dict(values=[1,2,3,4,5,6],receive_monotonic_s=4.2))

    def write_fixture(self,run,folder):
        self.state['log_dir']=str(folder)
        for path,row in ((run/'svtrobo-motion-plan-state.json',self.state),
            (run/'svtrobo-motion-plan-input.json',self.control),(folder/'lease.json',self.lease),
            (folder/'arms_state.json',self.arms),(folder/'arms_before.json',self.before),
            (folder/'hands_state.json',self.hands)):
            path.write_text(json.dumps(row))

    def test_loader_reads_only_temp_directory_and_rejects_escaping_log_dir(self):
        with tempfile.TemporaryDirectory() as root:
            root=Path(root);run=root/'run';logs=root/'logs';folder=logs/'trial'
            run.mkdir();folder.mkdir(parents=True);self.write_fixture(run,folder)
            kwargs=dict(run_dir=run,log_root=logs,clock=lambda:100.)
            self.assertTrue(mirror.load_program_snapshot(7,**kwargs)['online'])
            self.state['log_dir']=str(root/'outside')
            (run/'svtrobo-motion-plan-state.json').write_text(json.dumps(self.state))
            self.assertFalse(mirror.load_program_snapshot(7,**kwargs)['online'])
            (run/'svtrobo-motion-plan-state.json').unlink()
            self.assertFalse(mirror.load_program_snapshot(7,**kwargs)['online'])
            (run/'svtrobo-motion-plan-input.json').unlink()
            self.assertIsNone(mirror.load_program_snapshot(7,**kwargs))

    def test_stale_active_claim_cannot_fall_back_to_resident(self):
        self.control['monotonic_s']=1.
        self.assertTrue(mirror.claimed({},self.control))
        offline=mirror.empty_snapshot(0,100.,'lease expired')
        with patch.object(upper,'load_program_snapshot',return_value=offline), \
             patch.object(upper,'read_resident_snapshot',side_effect=AssertionError('No old pose')):
            self.assertIs(upper.read_controller_snapshot(0),offline)
        with patch.object(upper,'load_program_snapshot',return_value=None), \
             patch.object(upper,'read_resident_snapshot',return_value={'resident':True}):
            self.assertEqual(upper.read_controller_snapshot(0),{'resident':True})

    def query_reserved(self):
        documents={'svtrobo-motion-plan-input.json':self.control,
                   'svtrobo-motion-plan-state.json':self.state}
        with patch.object(upper.control_session,'read',side_effect=lambda p:documents.get(Path(p).name,{})), \
             patch.object(upper.control_session.time,'monotonic',return_value=100.):
            return upper.query_reserved()

    def test_active_gui_input_alone_does_not_interrupt_final_reference_check(self):
        self.assertFalse(self.query_reserved())
        self.state['upper_query_reserved']=False
        self.assertFalse(self.query_reserved())
        self.state['upper_query_reserved']=True
        self.assertTrue(self.query_reserved())

    def test_explicit_reservation_requires_fresh_matching_identity_and_phase(self):
        for name,field,value in (
            ('state','monotonic_s',99.74),('control','monotonic_s',100.01),
            ('state','phase','aborted'),('state','schema_version',True),
            ('control','kind','svtrobo-social-input'),('state','upper_query_reserved',1),
            *((name,field,'other') for name in ('state','control') for field in mirror.IDENTITY)):
            with self.subTest(name=name,field=field):
                self.setUp();self.state['upper_query_reserved']=True
                getattr(self,name)[field]=value
                self.assertFalse(self.query_reserved())


if __name__ == '__main__': unittest.main()
