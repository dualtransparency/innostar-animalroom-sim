"""Hash-bound route permission and installation dimensions, no hardware IO."""
import copy
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import motion_program as compiler
import route_recovery_config as config
from route_local_recovery import POLICY
from test_social_program_timeline import real_reference


class RecoveryPolicyTests(unittest.TestCase):
    def setUp(self):
        self.ref=real_reference({f'{b}:{m}':.01 for b in ('can0','can1') for m in range(1,8)})
        self.proposal=dict(schema_version=1,kind='motion_proposal',
            source=dict(type='waypoints',id='test',title='test'),motion=dict(type='semantic_steps',steps=[
                dict(duration_s=3.,dx_m=.2,dy_m=0.,yaw_deg=0.,arm_cue='none',elbow_delta_deg=0.,
                     hand_cue='none',finger_raw_delta=0.)]))

    def authorize(self):
        self.ref.update(local_recovery_policy=dict(POLICY),local_recovery_footprint_m=[.6,.6])

    def test_permission_changes_hash_but_preserves_original_targets(self):
        old=compiler.compile_proposal(self.proposal,self.ref)
        self.authorize();new=compiler.compile_proposal(self.proposal,self.ref)
        self.assertNotEqual(old['plan_hash'],new['plan_hash'])
        self.assertEqual(old['segments'],new['segments'])
        self.assertEqual(old['reference']['native_arm_positions'],new['reference']['native_arm_positions'])

    def test_incomplete_policy_dimensions_or_boolean_policy_rejected(self):
        for key,value in (('local_recovery_footprint_m',None),('local_recovery_footprint_m',[.2,.6]),
                          ('local_recovery_policy',dict(POLICY,max_path_m=True)),
                          ('local_recovery_policy',dict(POLICY,version=True))):
            with self.subTest(key=key,value=value):
                self.setUp();self.authorize();self.ref[key]=value
                with self.assertRaises(ValueError):compiler.compile_proposal(self.proposal,self.ref)
        self.setUp();self.ref['local_recovery_policy']=dict(POLICY)
        with self.assertRaises(ValueError):compiler.compile_proposal(self.proposal,self.ref)

    def test_presets_and_model_semantics_do_not_implicitly_gain_recovery(self):
        for source in ('preset','gpt'):
            with self.subTest(source=source):
                self.authorize();self.proposal['source']['type']=source
                with self.assertRaises(ValueError):compiler.compile_proposal(self.proposal,self.ref)

    def test_unmeasured_dimensions_disable_permission_without_assuming_shape(self):
        with patch.object(config,'load_settings',return_value=dict(enabled=True,footprint_m=None,use_codex=True)):
            self.assertNotIn('local_recovery_policy',config.authorize_reference(self.ref,self.proposal['source']))

    def test_settings_only_authorize_route_sources(self):
        with patch.object(config,'load_settings',return_value=dict(enabled=True,footprint_m=[.6,.6],use_codex=True)):
            for kind in ('preset','gpt'):
                result=config.authorize_reference(copy.deepcopy(self.ref),dict(type=kind))
                self.assertNotIn('local_recovery_policy',result)
            result=config.authorize_reference(copy.deepcopy(self.ref),self.proposal['source'])
            self.assertEqual(result['local_recovery_policy'],POLICY)


if __name__=='__main__':unittest.main()
