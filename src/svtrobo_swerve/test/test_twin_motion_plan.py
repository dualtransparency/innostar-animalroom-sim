"""Independent analytic examples and rejection boundaries for preview plans."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
import twin_motion_plan as p


def plan(**changes):
    step = dict(duration_s=6., dx_m=.2, dy_m=0., yaw_deg=0., arm_cue='both',
                elbow_delta_deg=20., hand_cue='both', finger_raw_delta=-20.)
    step.update(changes)
    return dict(schema_version=1, intent_zh='邀请同行', steps=[step])


def snapshot():
    return dict(kind='digital_twin_snapshot', boot_id='test-boot', captured_monotonic_ns=123,
        mapping_sha256='mapping', base_pose=dict(valid=True, xyz=[1.,2.,0.],
            quaternion_wxyz=[1.,0.,0.,0.], identity={'session_id':'wheel-session'}),
        joint_positions_rad_m={'openarm_left_joint4':.1,'openarm_right_joint4':-.1,
                              'lh_index_mcp_pitch':.2,'rh_index_mcp_pitch':.2},
        joint_quality={name:dict(source_value=200, calibrated=False)
                       for name in ('lh_index_mcp_pitch','rh_index_mcp_pitch')},modalities={})


def mapping():
    return {'joints':[dict(model_joint=prefix+'_index_mcp_pitch',sign=-1,scale_to_model_unit=.005,
        feedback=dict(kind='hand_raw',side=side,channel=2)) for prefix,side in [('lh','left'),('rh','right')]]}


class TwinPlanTests(unittest.TestCase):
    def test_valid_plan_is_normalized_without_mutation(self):
        source=plan(); old=copy.deepcopy(source)
        normalized=p.validate_plan(source)
        self.assertEqual(source,old)
        self.assertEqual(normalized['steps'][0]['dx_m'],.2)
        self.assertFalse(p.plan_summary(source)['hardware_execution_eligible'])

    def test_extra_command_field_is_rejected(self):
        source=plan();source['steps'][0]['shell']='move robot'
        with self.assertRaises(ValueError):p.validate_plan(source)

    def test_numeric_bad_values_rejected(self):
        for value in (True, '0.1',None,float('nan'),float('inf'),10**400):
            with self.subTest(value=repr(value)):
                with self.assertRaises(ValueError):p.validate_plan(plan(dx_m=value))

    def test_bounds_enforce_vector_norm_not_individual_axes(self):
        with self.assertRaises(ValueError):p.validate_plan(plan(dx_m=.25,dy_m=.25))
        p.validate_plan(plan(dx_m=.3/math.sqrt(2),dy_m=.3/math.sqrt(2)))

    def test_total_path_bound_independent_of_net_return(self):
        source=plan(dx_m=.3)
        source['steps']*=4
        source['steps']=copy.deepcopy(source['steps'])
        source['steps'][1]['dx_m']=-.3
        source['steps'][3]['dx_m']=-.3
        with self.assertRaises(ValueError):p.validate_plan(source)

    def test_duration_cue_angle_and_finger_bounds(self):
        for change in ({'duration_s':2.99},{'duration_s':12.01},{'yaw_deg':-15.01},
                       {'elbow_delta_deg':25.01},{'finger_raw_delta':-33},
                       {'finger_raw_delta':1},{'arm_cue':'unknown'},
                       {'arm_cue':'none'},{'hand_cue':'none'}):
            with self.subTest(change=change):
                with self.assertRaises(ValueError):p.validate_plan(plan(**change))

    def test_schema_and_intent_rejected_when_incompatible(self):
        for field,value in [('schema_version',True),('schema_version',2),('intent_zh',''),('intent_zh','English only'),('steps',[])]:
            source=plan();source[field]=value
            with self.assertRaises(ValueError):p.validate_plan(source)

    def test_midpoint_arms_and_fingers_move_then_return_exactly(self):
        start=snapshot(); middle=p.sample_plan(plan(),3.,start,mapping())
        self.assertAlmostEqual(middle['joint_positions_rad_m']['openarm_left_joint4'],.1+math.radians(20))
        self.assertAlmostEqual(middle['joint_positions_rad_m']['openarm_right_joint4'],-.1-math.radians(20))
        self.assertAlmostEqual(middle['joint_positions_rad_m']['lh_index_mcp_pitch'],.3)
        end=p.sample_plan(plan(),6.,start,mapping())
        self.assertEqual(end['joint_positions_rad_m'],start['joint_positions_rad_m'])
        self.assertTrue(end['complete'])
        self.assertEqual(end['base_pose']['xyz'],[1.2,2.,0.])
        self.assertFalse(end['hardware_execution_eligible'])

    def test_step_translation_uses_each_initial_body_frame(self):
        source=plan(dx_m=0.,yaw_deg=15.)
        source['steps'].append(plan(dx_m=.2)['steps'][0])
        end=p.sample_plan(source,12.,snapshot(),mapping())
        self.assertAlmostEqual(end['base_pose']['xyz'][0],1.+.2*math.cos(math.radians(15)))
        self.assertAlmostEqual(end['base_pose']['xyz'][1],2.+.2*math.sin(math.radians(15)))

    def test_missing_references_are_not_invented_measured_zeros(self):
        start=snapshot();start['joint_positions_rad_m']={};start['base_pose']=None
        result=p.sample_plan(plan(),3.,start,mapping())
        self.assertEqual(result['joint_positions_rad_m'],{})
        self.assertTrue(any('unobserved CAD origin' in w for w in result['preview_warnings']))
        self.assertTrue(any('Unknown elbow reference' in w for w in result['preview_warnings']))

    def test_missing_hand_scale_omits_hand_delta(self):
        m=mapping();m['joints'][0]['scale_to_model_unit']=None
        result=p.sample_plan(plan(),3.,snapshot(),m)
        self.assertEqual(result['joint_positions_rad_m']['lh_index_mcp_pitch'],.2)
        self.assertTrue(any('Unknown finger' in w for w in result['preview_warnings']))

    def test_sample_revalidates_plan_and_time(self):
        with self.assertRaises(ValueError):p.sample_plan(plan(yaw_deg=90),1.,snapshot(),mapping())
        for time in (-1.,float('nan'),True):
            with self.assertRaises(ValueError):p.sample_plan(plan(),time,snapshot(),mapping())

    def test_report_claims_do_not_skip_plan_validation(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'plan.json'
            path.write_text(json.dumps(dict(kind='twin_motion_plan_report',validated=True,
                hardware_execution_eligible=True,plan=plan(yaw_deg=90))))
            with self.assertRaises(ValueError):p.load_plan(path)


if __name__=='__main__':unittest.main()
