"""Offline closed-loop route, fake wheels/workers; hardware and processes forbidden."""
from contextlib import ExitStack
import copy
import math
from pathlib import Path
import socket
import sys
import tempfile
import unittest
from unittest.mock import patch

from test_motion_plan_service_execution import Rig, service, upper_telemetry
import motion_program
import route_recovery_runtime as runtime
from route_local_recovery import POLICY

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'teleop/f710'))
from f710_motion_plan import MotionPlanGate


class RecoveryIntegration(unittest.TestCase):
    def run_case(self, scenario='clear_detour', limbs=False):
        with tempfile.TemporaryDirectory() as name, ExitStack() as patches:
            cue='both' if limbs else 'none'
            rig=Rig(Path(name), steps=[(.30,0.,0.,cue,cue)])
            rig.program['source']['type']='waypoints'
            rig.program['reference'].update(local_recovery_policy=dict(POLICY),
                                           local_recovery_footprint_m=[.60,.60])
            if scenario=='static_detour':
                rig.program['segments'][0].update(dx_m=.6,dy_m=.6,target_pose_xyyaw=[.6,.6,0.],duration_s=30.)
                rig.program['nominal_duration_s']=30.
            rig.program['plan_hash']=motion_program.program_hash(rig.program)
            rig.endpoint.plan_hash=rig.program['plan_hash']
            rig.accepted['plan_hash']=rig.program['plan_hash']
            rig.publish_input()
            rig.server.prepared.update(range_policy='skip_invalid',obstacle_response='pause_resume')
            patches.enter_context(patch.object(service.time,'monotonic',rig.clock.now))
            patches.enter_context(patch.object(service.time,'sleep',rig.clock.sleep))
            patches.enter_context(patch.object(service,'BaseMotionMonitor',rig.monitor))
            patches.enter_context(patch.object(service,'driver_configuration',return_value='offline-driver'))
            patches.enter_context(patch.object(service,'validate_start',return_value=rig.program['reference']))
            patches.enter_context(patch.object(service,'open',rig.query_open,create=True))
            patches.enter_context(patch.object(service.fcntl,'flock',rig.query_flock))
            patches.enter_context(patch.object(upper_telemetry.control_session,'RUN',rig.folder))
            patches.enter_context(patch.object(upper_telemetry.control_session,'INPUT',rig.folder/'ordinary-input.json'))
            patches.enter_context(patch.object(service.subprocess,'Popen',rig.popen))
            patches.enter_context(patch.object(socket,'socket',side_effect=AssertionError('Hardware forbidden')))
            patches.enter_context(patch.object(runtime,'load_settings',return_value={'use_codex':False}))
            original_read=service.read_optional
            blocked_at=None
            obstacle_cleared=False
            def read(path):
                nonlocal blocked_at,obstacle_cleared
                if str(path)!='/run/svtrobo-telemetry/distance.json':return original_read(path)
                now=rig.clock.value;stamp=math.floor(now*10)/10
                if rig.pose[0]>.06 and blocked_at is None:blocked_at=now
                if scenario=='clear_detour' and abs(rig.pose[1])>=.14:obstacle_cleared=True
                blocked=blocked_at is not None and not obstacle_cleared
                if scenario=='static_detour':blocked=blocked_at is not None and rig.pose[1]<.20
                values=dict(front=.30 if blocked else 2.,rear=2.,left=2.,right=2.)
                if scenario=='deadend' and blocked:values.update(rear=.25,left=.25,right=.25)
                if scenario=='missing_rear' and blocked:values.pop('rear')
                return dict(schema_version=1,kind='distance',boot_id=service.ipc.BOOT,
                    online=True,monotonic_ns=round(stamp*1e9),direction_mapping_verified=True,
                    sensors={k:dict(valid=True,status_code=0,distance_m=v,monotonic_ns=round(stamp*1e9))
                             for k,v in values.items()})
            patches.enter_context(patch.object(service,'read_optional',read))
            prior=rig.clock.callback
            def advance(dt):
                prior(dt)
                branch=rig.events[-1].get('local_recovery') if rig.events else None
                if (scenario=='cancel' and branch and branch['phase']=='running'):
                    rig.input_enabled=False;rig.cancel_stamp=rig.clock.value;rig.publish_input()
                if scenario in ('deadend','missing_rear','permanent_wall') and blocked_at and rig.clock.value-blocked_at>95.:
                    rig.input_enabled=False;rig.cancel_stamp=rig.clock.value;rig.publish_input()
                if scenario=='clear_detour' and blocked_at and rig.clock.value-blocked_at>65.:
                    rig.input_enabled=False;rig.cancel_stamp=rig.clock.value;rig.publish_input()
            rig.clock.callback=advance
            execution=service.PlanExecution(rig.server,rig.program,rig.accepted)
            result=execution.run()
            # Replay *every* supervisor state through the real F710 policy.
            gate=MotionPlanGate(service.ipc.BOOT,999.)
            gate.active=gate.waiting=True
            gate.session_id,gate.request_id=rig.endpoint.session_id,rig.request_id
            gate.ticket_id,gate.plan_hash=rig.endpoint.ticket_id,rig.endpoint.plan_hash
            gate.ui_owner_id='offline-ui';gate.started=1000.;gate.generation=1
            gate.segment_kinds,gate.rotation_limit,gate.segment_speed_limits=gate._program_limits({'program':rig.program})
            gate.local_recovery_policy=dict(POLICY)
            for event in rig.events:
                if event.get('stage') in ('stopping','verifying_stopped','cleanup_fault'):break
                now=event['time']
                frame=dict(event,schema_version=1,kind='gui_motion_plan_v1',boot_id=service.ipc.BOOT,
                    session_id=gate.session_id,request_id=gate.request_id,ticket_id=gate.ticket_id,
                    plan_hash=gate.plan_hash,monotonic_s=now)
                heartbeat=dict(schema_version=1,kind='gui_motion_plan_heartbeat_v1',boot_id=service.ipc.BOOT,
                    ui_owner_id=gate.ui_owner_id,monotonic_s=now)
                owned,command=gate.step(now=now,ready=True,generation=1,manual_armed=False,
                    neutral=True,state=frame,heartbeat=heartbeat)
                self.assertTrue(owned)
                self.assertTrue(gate.active,(gate.reason,event.get('stage'),event.get('local_recovery')))
                self.assertEqual(command,event.get('base_velocity',[0.,0.,0.]))
            return result,rig

    def test_retreat_sidestep_reobserve_and_finish_original_world_goal(self):
        result,rig=self.run_case()
        self.assertTrue(result['completed'],result.get('error'))
        self.assertTrue(result['stop_confirmed'])
        self.assertAlmostEqual(rig.pose[0],.30,delta=.006)
        self.assertAlmostEqual(rig.pose[1],0.,delta=.006)
        self.assertGreaterEqual(len(result.get('local_recovery_steps',[])),2)
        self.assertTrue(any(e.get('base_velocity',[0])[0]<0 for e in rig.events))
        self.assertTrue(any(abs(e.get('base_velocity',[0,0])[1])>.01 for e in rig.events))
        self.assertEqual(result['local_recovery_steps'][0]['original_goal_xy'],[.30,0.])
        children=[e['tracking'] for e in rig.events if e.get('stage')=='local_recovery_moving'
                  and isinstance(e.get('tracking'),dict)]
        self.assertTrue(children)
        self.assertTrue(all(not t['navigation_mode'] and t['terminal_position_tolerance_m']==.005 for t in children))
        self.assertTrue(result['segments'][0]['tracking']['navigation_mode'])
        self.assertEqual(result['segments'][0]['tracking']['terminal_position_tolerance_m'],.015)

    def test_arm_hand_timeline_freezes_during_recovery_and_continues(self):
        result,rig=self.run_case(limbs=True)
        self.assertTrue(result['completed'],result.get('error'))
        self.assertEqual(len(rig.processes),2)
        self.assertTrue(all(p.returncode==0 for p in rig.processes))

    def test_static_point_obstacle_detours_and_rejoins_diagonal_world_goal(self):
        result,rig=self.run_case('static_detour')
        self.assertTrue(result['completed'],result.get('error'))
        self.assertTrue(result['stop_confirmed'])
        self.assertLess(math.dist(rig.pose[:2],[.6,.6]),.006)
        self.assertLessEqual(len(result.get('local_recovery_steps',[])),8)

    def test_cancel_during_recovery_stops_and_never_resumes(self):
        result,rig=self.run_case('cancel')
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'])
        self.assertIsNotNone(rig.cancel_stamp)
        self.assertTrue(all(not any(e.get('base_velocity',[])) for e in rig.events if e['time']>=rig.cancel_stamp))

    def test_deadend_retains_task_without_moving_until_cancel(self):
        result,rig=self.run_case('deadend')
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'])
        held=[e for e in rig.events if e.get('stage')=='local_recovery_held']
        self.assertTrue(held)
        self.assertTrue(all(not any(e.get('base_velocity',[])) for e in held))
        self.assertFalse(result.get('local_recovery_steps'))

    def test_unknown_rear_never_commands_backward(self):
        result,rig=self.run_case('missing_rear')
        self.assertTrue(result['stop_confirmed'])
        self.assertFalse(any(e.get('base_velocity',[0])[0]<-.001 for e in rig.events))

    def test_permanent_wall_does_not_pingpong_forever(self):
        result,rig=self.run_case('permanent_wall')
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'])
        steps=result.get('local_recovery_steps',[])
        self.assertLessEqual(len(steps),8)
        self.assertLessEqual(sum(x['candidate']['distance_m'] for x in steps),1.+1e-9)


if __name__=='__main__':unittest.main()
