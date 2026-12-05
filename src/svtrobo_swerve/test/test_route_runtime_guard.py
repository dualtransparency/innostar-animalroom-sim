"""Runtime integration without devices: bounded state and fail-closed checkpoint."""
import copy
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import motion_plan_service as service
from route_obstacle_guard import RouteObstacleGuard
from test_route_obstacle_guard import distance, odometry
from route_range_policy import load_route_range_policy


class RouteRuntimeTests(unittest.TestCase):
    def test_large_history_is_bounded_but_full_log_object_preserved(self):
        result=dict(completed=True,stop_confirmed=True,f710_terminal_ack=True,log_dir='/logs/task',
                    segments=[{'feedback':{'raw':'x'*10000}} for _ in range(256)])
        before=copy.deepcopy(result)
        history=service.history_summary(dict(phase='finished',stop_confirmed=True,result=result))
        self.assertLess(len(json.dumps(history)),2000)
        self.assertEqual(history['result']['segments_completed'],256)
        self.assertTrue(history['result']['f710_terminal_ack'])
        self.assertEqual(result,before)

    def test_summary_preserves_failures_and_recovery_state(self):
        result=dict(completed=False,stop_confirmed=False,fault_latched=True,recovery_required=True,
                    error='stop unconfirmed',segments=[],checkpoint_path='/logs/recovery.json')
        self.assertEqual(service.execution_summary(result)['stop_confirmed'],False)
        self.assertTrue(service.execution_summary(result)['fault_latched'])
        self.assertEqual(service.execution_summary(result)['checkpoint_path'],'/logs/recovery.json')

    def test_route_admission_blocks_missing_range_and_preserves_base_only_presets(self):
        program={'source':{'type':'route'},'segments':[{'target_pose_xyyaw':[.3,0,0]}]}
        with patch.object(service.ipc,'BOOT','boot'):
            okay=service.route_range_status(program,distance=distance(10),odometry=odometry(10),now=10)
            self.assertEqual(okay['action'],'continue')
            bad=distance(10);bad['sensors']['front']['valid']=False
            result=service.route_range_status(program,distance=bad,odometry=odometry(10),now=10)
            self.assertNotEqual(result['action'],'continue')
            self.assertIn('front',result['invalid_channels'])
        with patch.object(service,'read_optional',side_effect=AssertionError('Preset reads forbidden')):
            self.assertIsNone(service.route_range_status({'source':{'type':'preset'}}))

    def test_fifth_sample_publishes_stop_and_saves_no_auto_resume_checkpoint(self):
        with tempfile.TemporaryDirectory() as tmp:
            execution=service.PlanExecution.__new__(service.PlanExecution)
            execution.obstacle_guard=RouteObstacleGuard('boot');execution.obstacle_status=None
            execution.program={'segments':[{'target_pose_xyyaw':[.3,0.,0.]}],
                               'needs_arms':True,'needs_hands':True}
            execution.session=SimpleNamespace(plan_hash='a'*64)
            execution.folder=Path(tmp);execution.index=0;execution.result={};execution.publish=Mock()
            for i in range(5):
                now=10.+i*.1
                with patch.object(service,'read_optional',return_value=distance(now,{'front':.19})),patch.object(service.time,'monotonic',return_value=now):
                    if i<4:execution.check_obstacles(odometry(now),now)
                    else:
                        with self.assertRaisesRegex(RuntimeError,'five_near_samples'):
                            execution.check_obstacles(odometry(now),now)
            execution.publish.assert_called_once_with('obstacle_stop')
            checkpoint=json.loads(Path(execution.result['checkpoint_path']).read_text())
            self.assertFalse(checkpoint['automatic_resume_allowed'])
            self.assertFalse(checkpoint['stop_confirmed'])
            self.assertTrue(checkpoint['requires_new_preview'])
            self.assertEqual(checkpoint['remaining_targets_xyyaw'],[[.3,0.,0.]])

    def test_optional_range_admission_keeps_unknown_channels_and_rejects_bad_odometry(self):
        program={'source':{'type':'waypoints'},'segments':[{'target_pose_xyyaw':[.3,0,0]}]}
        with patch.object(service.ipc,'BOOT','boot'):
            status=service.route_range_status(program,distance={},odometry=odometry(10),now=10,
                                               range_policy='skip_invalid')
            self.assertEqual(status['action'],'continue');self.assertTrue(status['degraded'])
            self.assertEqual(status['valid_channels'],[])
            self.assertEqual(set(status['invalid_channels']),{'front','right','rear','left'})
            bad=odometry(10);bad['valid']=False
            status=service.route_range_status(program,distance={},odometry=bad,now=10,
                                               range_policy='skip_invalid')
            self.assertEqual(status['action'],'abort')

    def test_policy_file_defaults_strict_and_rejects_malformed_or_unknown_modes(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'policy.json'
            self.assertEqual(load_route_range_policy(path),'required')
            for policy in ('required','skip_invalid'):
                path.write_text(json.dumps({'schema_version':1,'kind':'route_range_policy',
                                           'missing_range_policy':policy}))
                self.assertEqual(load_route_range_policy(path),policy)
            for raw in ('{}','not-json',json.dumps({'schema_version':1,'kind':'route_range_policy',
                        'missing_range_policy':'disabled'}),' '*4097):
                path.write_text(raw)
                with self.assertRaises(ValueError):load_route_range_policy(path)

    def test_driver_digest_changes_with_range_policy(self):
        yaml=b'/**:\n  ros__parameters:\n    control.enable_flip: true\n'
        with patch.object(Path,'read_bytes',return_value=yaml),patch.object(service,'load_route_range_policy') as policy:
            policy.return_value='required';strict=service.driver_configuration()
            policy.return_value='skip_invalid';partial=service.driver_configuration()
            self.assertNotEqual(strict,partial)


if __name__=='__main__':unittest.main()
