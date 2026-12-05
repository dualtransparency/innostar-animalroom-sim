"""Read-only reference integration through actual snapshot and program libraries."""
import copy
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import motion_plan_reference as reference
import motion_program

BOOT, NOW = 'offline-reference-boot', 1000.


def fixtures():
    stamp = (NOW-.02)*1e9
    config = dict(wheel_perimeter_m=.647,driver_chassis_radius_m=.0875,
                  wheel_xy_m=[[.175,.175],[.175,-.175],[-.175,.175],[-.175,-.175]],
                  calibration_id='offline-calibration',physical_wheel_order=['FL','FR','RL','RR'],
                  frame_id='odom',child_frame_id='base_link',max_skew_s=.1)
    wheel = dict(schema_version=1,kind='wheel_odometry',boot_id=BOOT,session_id='offline-odom',
                 calibration_id=config['calibration_id'],online=True,valid=True,monotonic_s=NOW-.01,
                 monotonic_ns=(NOW-.01)*1e9,sample_time_s=stamp/1e9,
                 x_m=0.,y_m=0.,yaw_rad=0.,vx_m_s=0.,vy_m_s=0.,wz_rad_s=0.,
                 coverage_complete=False,gap_count=1,config=config,
                 feedback=dict(valid=True,source_times_s=[stamp/1e9]*8,sample_time_s=stamp/1e9,
                               wheel_rpm=[0.]*4,steering_rad=[0.]*4,fault_age_s=[.01,.01],
                               fault_codes=dict(front=0,rear=0,steering=[0]*4)))
    upper = dict(schema_version=1,kind='upper_body',boot_id=BOOT,online=True,
                 monotonic_ns=(NOW-.01)*1e9,timestamp_source='host_receive',
                 physical_mapping={'can0':'left','can1':'right'},arms={},hands={},joints={})
    for bus,side in reference.SIDES.items():
        upper['arms'][side] = {}
        for motor in range(1,8):
            q = -.6464 if bus=='can1' and motor==5 else -.006 if bus=='can0' and motor==4 else .01
            scale = (12.5,45.,54.) if motor<3 else (12.5,10.,28.) if motor<5 else (12.5,30.,10.)
            state = dict(position_rad=q,velocity_rad_s=0.,reported_torque_Nm=.01,
                         mos_temperature_C=28.,rotor_temperature_C=28.,status_nibble=0,
                         monotonic_ns=stamp,valid=True,bus=bus,
                         parameters=dict(control_mode=1,pmax=scale[0],vmax=scale[1],tmax=scale[2]))
            upper['arms'][side][str(motor)] = state
            upper['joints'][f'openarm_{side}_joint{motor}'] = dict(position_rad=q,monotonic_ns=stamp,
                                                                 valid=True,source='motor_feedback')
        upper['hands'][side] = dict(valid=True,bus=bus,can_id=reference.HAND_IDS[bus],fields={
            'position_raw':dict(values=[254,255,254,254,254,254],monotonic_ns=stamp),
            'temperature_raw':dict(values=[30]*6,monotonic_ns=stamp),
            'fault_raw':dict(values=[0]*6,monotonic_ns=stamp)})
    return wheel,upper,copy.deepcopy(config)


class MotionPlanReferenceTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.folder = Path(self.tmp.name)
        self.mapping_path = self.folder/'mapping.json'
        self.mapping = json.loads(reference.DEFAULT_MAPPING.read_text())
        self.wheel,self.upper,self.config = fixtures()
        for obj,name,value in ((reference.ipc,'BOOT',BOOT),
                               (reference,'load_odometry_config',lambda:copy.deepcopy(self.config)),
                               (socket,'socket',lambda *a,**k: self.fail('No hardware socket permitted')),
                               (subprocess,'Popen',lambda *a,**k: self.fail('No process permitted'))):
            guard=patch.object(obj,name,value);guard.start();self.addCleanup(guard.stop)
        self.write()

    def write(self):
        for name,value in (('wheel_odometry',self.wheel),('upper_body',self.upper),('mapping',self.mapping)):
            (self.folder/(name+'.json')).write_text(json.dumps(value))

    def capture(self):
        self.write()
        return reference.capture_reference(self.folder,self.mapping_path,NOW)

    def program(self, *, arms='both', hands='both'):
        proposal = dict(schema_version=1,kind='motion_proposal',source=dict(type='preset',id='test',title='测试'),
                        motion=dict(type='semantic_steps',steps=[dict(duration_s=4.,dx_m=.2,dy_m=0.,yaw_deg=0.,
                            arm_cue=arms,elbow_delta_deg=20. if arms!='none' else 0.,
                            hand_cue=hands,finger_raw_delta=-24. if hands!='none' else 0.)]))
        return motion_program.compile_proposal(proposal,self.capture())

    def blockers(self, program):
        self.write()
        return reference.program_blockers(program,self.folder,self.mapping_path,NOW)

    def validate(self, program):
        self.write()
        return reference.validate_start(program,self.folder,self.mapping_path,NOW)

    def set_position(self,bus,motor,q):
        side=reference.SIDES[bus]
        self.upper['arms'][side][str(motor)]['position_rad']=q
        self.upper['joints'][f'openarm_{side}_joint{motor}']['position_rad']=q

    def test_capture_schema_actual_raw_and_candidate_relative_signs(self):
        result=self.capture()
        self.assertEqual(set(result),motion_program.REFERENCE_KEYS)
        self.assertEqual(len(result['native_arm_positions']),14)
        self.assertEqual(result['native_arm_positions']['can1:5'],-.6464)
        self.assertEqual(result['hands_raw']['can0'],[254,255,254,254,254,254])
        self.assertEqual(result['native_to_model']['can1:4']['scale'],-1.)
        self.assertLess(result['native_to_model']['can0:hand:2']['scale'],0.)
        self.assertEqual(result['odometry_identity']['session_id'],'offline-odom')
        self.assertNotIn('calibrated',result)
        self.assertEqual(self.blockers(self.program()),[])

    def test_base_only_accepts_missing_upper_without_fabricated_zeroes(self):
        program=self.program(arms='none',hands='none')
        self.upper=None
        result=self.capture()
        self.assertEqual(result['native_arm_positions'],{})
        self.assertEqual(result['hands_raw'],{})
        self.assertFalse(any(k.startswith('can') for k in result['native_to_model']))
        self.assertEqual(self.blockers(program),[])
        self.validate(program)

    def test_base_missing_or_stale_never_uses_fused_source(self):
        for mutation in ('missing','stale','old_boot','future','sample_mismatch','fault','future_source'):
            with self.subTest(mutation=mutation):
                self.wheel,self.upper,self.config=fixtures()
                if mutation=='missing':self.wheel={}
                elif mutation=='stale':self.wheel['monotonic_ns']-=1e9;self.wheel['monotonic_s']-=1
                elif mutation=='old_boot':self.wheel['boot_id']='previous-boot'
                elif mutation=='future':self.wheel['monotonic_ns']+=1e9;self.wheel['monotonic_s']+=1
                elif mutation=='sample_mismatch':self.wheel['feedback']['sample_time_s']-=.01
                elif mutation=='fault':self.wheel['feedback']['fault_codes']['steering'][0]=1
                else:self.wheel['feedback']['source_times_s'][4]=NOW+.01
                with self.assertRaises((ValueError,KeyError)):
                    self.capture()

    def test_disk_odometry_configuration_must_match_exactly(self):
        self.config['driver_chassis_radius_m']+=.001
        with self.assertRaisesRegex(ValueError,'configuration differs'):
            self.capture()

    def test_monotonic_second_nanosecond_disagreement_rejected(self):
        self.wheel['monotonic_ns']+=1e8
        with self.assertRaises(ValueError):self.capture()

    def test_stale_native_sample_not_refreshed_by_publication(self):
        program=self.program()
        self.upper['arms']['left']['1']['monotonic_ns']-=.26e9
        self.assertNotIn('can0:1',self.capture()['native_arm_positions'])
        self.assertIn('arm_pose',{b['code'] for b in self.blockers(program)})

    def test_ten_hz_arm_cache_admission_boundary_keeps_native_source_times(self):
        program=self.program()
        for stamp,valid in (((NOW-.24)*1e9,True),((NOW-.251)*1e9,False)):
            self.upper['arms']['left']['1']['monotonic_ns']=stamp
            self.upper['joints']['openarm_left_joint1']['monotonic_ns']=stamp
            current=self.capture()
            self.assertEqual('can0:1' in current['native_arm_positions'],valid)
            self.assertEqual('arm_pose' not in {b['code'] for b in self.blockers(program)},valid)

    def test_native_and_model_source_disagreement_withheld(self):
        self.upper['joints']['openarm_left_joint1']['position_rad']+=.1
        result=self.capture()
        self.assertNotIn('can0:1',result['native_arm_positions'])
        self.assertNotIn('can0:1',result['native_to_model'])

    def test_arm_requires_disabled_stationary_healthy_known_mit_scales(self):
        program=self.program()
        for field,value in [('status_nibble',1),('velocity_rad_s',.051),('mos_temperature_C',50),
                            ('reported_torque_Nm',2.1),('velocity_rad_s',float('nan'))]:
            with self.subTest(field=field):
                self.wheel,self.upper,self.config=fixtures()
                self.upper['arms']['left']['1'][field]=value
                self.assertTrue(self.blockers(program))
        self.wheel,self.upper,self.config=fixtures()
        self.upper['arms']['left']['1']['parameters']['vmax']=44.
        self.assertIn('arm_health',{b['code'] for b in self.blockers(program)})

    def test_right_forearm_capture_window_remains_disjoint(self):
        center, radius = -.9317540245670255, math.radians(1)
        for q in (-.7, center-radius, center, center+radius):
            with self.subTest(q=q):
                self.set_position('can1',4,.19131)
                self.set_position('can1',5,q)
                program=self.program()
                self.assertEqual(self.blockers(program), [])
                self.assertEqual(program['reference']['native_arm_positions']['can1:5'], q)
        for q in (-.4, -.81, -.9, center-radius-1e-6, center+radius+1e-6):
            with self.subTest(q=q):
                self.set_position('can1',5,q)
                codes={b['code'] for b in self.blockers(self.program())}
                self.assertIn('arm_pose', codes)
                self.assertIn('compiled_arm_reference', codes)

    def test_reconfirmed_forearm_does_not_relax_health_or_other_joint_windows(self):
        self.set_position('can1',5,-.9317540245670255)
        program=self.program()
        self.upper['arms']['right']['5']['status_nibble']=1
        self.assertIn('arm_health',{b['code'] for b in self.blockers(program)})
        self.upper['arms']['right']['5']['status_nibble']=0
        self.set_position('can1',1,.2001)
        self.assertIn('arm_pose',{b['code'] for b in self.blockers(program)})

    def test_current_elbow_start_produces_advisory_without_blocking_native_plan(self):
        self.set_position('can1',4,math.radians(15.8))
        program=self.program()
        self.assertEqual(self.blockers(program), [])
        self.validate(program)
        warnings=reference.program_warnings(program,self.folder,self.mapping_path,NOW)
        self.assertEqual(len(warnings),1)
        self.assertEqual(warnings[0]['code'],'arm_start_advisory')
        self.assertIn('右臂 J4',warnings[0]['message'])
        self.assertEqual(reference.program_warnings(self.program(arms='none',hands='none'),
            self.folder,self.mapping_path,NOW),[])

    def test_elbow_advisory_does_not_allow_target_past_native_limit_or_stale_reference(self):
        self.set_position('can1',4,2.3)
        program=self.program()
        self.assertIn('native_elbow_limit',{b['code'] for b in self.blockers(program)})
        with self.assertRaisesRegex(ValueError,'Start blocked'):
            self.validate(program)
        self.set_position('can1',4,math.radians(15.8))
        program=self.program()
        self.set_position('can1',4,math.radians(18.))
        with self.assertRaisesRegex(ValueError,'Arm moved from frozen preview'):
            self.validate(program)

    def test_native_left_negative_exception_is_subdegree_only(self):
        program=self.program()
        self.set_position('can0',4,-math.radians(1.01))
        self.assertIn('native_elbow_limit',{b['code'] for b in self.blockers(program)})

    def test_historical_negative_passive_elbow_capture_does_not_authorize_elbow_motion(self):
        for bus, angle, passive_action, active_action in (
                ('can1', -.001, 'left', 'right'), ('can0', -.1, 'right', 'left')):
            with self.subTest(bus=bus):
                self.wheel,self.upper,self.config=fixtures()
                self.set_position(bus,4,angle)
                passive=self.program(arms=passive_action,hands='none')
                self.assertEqual(self.blockers(passive),[])
                self.validate(passive)
                active=self.program(arms=active_action,hands='none')
                self.assertIn('native_elbow_limit',{b['code'] for b in self.blockers(active)})
                with self.assertRaisesRegex(ValueError,'Start blocked'):
                    self.validate(active)

    def test_hand_health_freshness_fault_temperature_and_raw_margin(self):
        program=self.program()
        for mutation in ('stale_position','stale_temp','stale_fault','fault','hot','margin'):
            with self.subTest(mutation=mutation):
                self.wheel,self.upper,self.config=fixtures()
                fields=self.upper['hands']['left']['fields']
                if mutation=='stale_position':fields['position_raw']['monotonic_ns']-=.21e9
                elif mutation=='stale_temp':fields['temperature_raw']['monotonic_ns']-=1.26e9
                elif mutation=='stale_fault':fields['fault_raw']['monotonic_ns']-=1.26e9
                elif mutation=='fault':fields['fault_raw']['values'][0]=1
                elif mutation=='hot':fields['temperature_raw']['values'][0]=45
                else:fields['position_raw']['values'][2]=23
                self.assertIn('hand_health',{b['code'] for b in self.blockers(program)})

    def test_one_hz_read_only_health_cache_does_not_change_runtime_worker_guards(self):
        program=self.program()
        for side in ('left','right'):
            for name in ('temperature_raw','fault_raw'):
                self.upper['hands'][side]['fields'][name]['monotonic_ns']=(NOW-1.24)*1e9
        self.assertNotIn('hand_health',{b['code'] for b in self.blockers(program)})
        self.upper['hands']['left']['fields']['temperature_raw']['monotonic_ns']=(NOW-1.251)*1e9
        self.assertIn('hand_health',{b['code'] for b in self.blockers(program)})

    def test_unknown_scale_is_not_inferred_or_clamped(self):
        program=self.program()
        entry=next(e for e in self.mapping['joints'] if e.get('feedback',{}).get('bus')=='can0'
                   and e.get('feedback',{}).get('channel')==2)
        entry['scale_to_model_unit']=None
        result=self.capture()
        self.assertNotIn('can0:hand:2',result['native_to_model'])
        self.assertIn('model_mapping',{b['code'] for b in self.blockers(program)})

    def test_motion_while_preparing_is_blocked_but_capture_is_still_read_only(self):
        program=self.program(arms='none',hands='none')
        self.wheel['feedback']['wheel_rpm'][0]=.31
        self.assertIn('base_moving',{b['code'] for b in self.blockers(program)})

    def test_validate_start_identity_configuration_mapping_cannot_rebase(self):
        program=self.program()
        for mutation in ('session','mapping','calibration'):
            with self.subTest(mutation=mutation):
                self.wheel,self.upper,self.config=fixtures()
                self.mapping=json.loads(reference.DEFAULT_MAPPING.read_text())
                if mutation=='session':self.wheel['session_id']='new-odom'
                elif mutation=='mapping':self.mapping['reference_test_note']='changed'
                else:
                    self.wheel['calibration_id']='new-cal'
                    self.wheel['config']['calibration_id']='new-cal'
                    self.config['calibration_id']='new-cal'
                with self.assertRaisesRegex(ValueError,'Frozen reference changed'):
                    self.validate(program)

    def test_validate_start_base_arm_hand_tolerances_do_not_change_program(self):
        program=self.program();before=copy.deepcopy(program)
        self.wheel['x_m']=.009
        self.wheel['yaw_rad']=.019
        self.set_position('can0',1,.01+math.radians(1.9))
        self.upper['hands']['left']['fields']['position_raw']['values'][2]-=2
        current=self.validate(program)
        self.assertEqual(program,before)
        self.assertEqual(current['base_pose_xyyaw'][0],.009)
        for mutation in ('position','yaw','arm','hand'):
            with self.subTest(mutation=mutation):
                self.wheel,self.upper,self.config=fixtures()
                if mutation=='position':self.wheel['x_m']=.0101
                elif mutation=='yaw':self.wheel['yaw_rad']=.0201
                elif mutation=='arm':self.set_position('can0',1,.01+math.radians(2.01))
                else:self.upper['hands']['left']['fields']['position_raw']['values'][2]-=3
                with self.assertRaisesRegex(ValueError,'frozen preview start'):
                    self.validate(program)

    def test_mapping_changed_between_snapshot_and_second_read_is_rejected(self):
        original=reference.twin.read_snapshot
        def racing(*args,**kwargs):
            result=original(*args,**kwargs)
            mapping=json.loads(self.mapping_path.read_text());mapping['changed']=True
            self.mapping_path.write_text(json.dumps(mapping))
            return result
        with patch.object(reference.twin,'read_snapshot',racing), self.assertRaisesRegex(ValueError,'during reference capture'):
            self.capture()

    def test_compiled_actor_origin_cannot_be_absent_even_with_model_mapping(self):
        for key,code in [('native_arm_positions','compiled_arm_reference'),('hands_raw','compiled_hand_reference')]:
            with self.subTest(key=key):
                program=self.program()
                program['reference'][key]={}
                program['plan_hash']=motion_program.program_hash(program)
                self.assertIn(code,{b['code'] for b in self.blockers(program)})
                with self.assertRaisesRegex(ValueError,'Start blocked'):
                    self.validate(program)

    def test_future_frozen_capture_rejected_even_if_all_live_feedback_is_valid(self):
        program=self.program()
        program['reference']['captured_monotonic_s']=NOW+.001
        program['plan_hash']=motion_program.program_hash(program)
        self.assertIn('reference_time',{b['code'] for b in self.blockers(program)})

    def test_invalid_program_is_reported_as_blocker_without_native_reads(self):
        with patch.object(reference,'_capture',side_effect=AssertionError('Invalid program must not capture')):
            self.assertEqual(reference.program_blockers({})[0]['code'],'invalid_program')


if __name__=='__main__':
    unittest.main()
