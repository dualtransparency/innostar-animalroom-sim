"""Supervisor integration: real compiler/controller/lease, fake robot/processes.

All IPC/log paths are temporary. Fake workers exercise ProgramContext using the
real MotionPlanEndpoint; their measured transport is intentionally simulated.
No socket, real subprocess, service, ROS or CAN operation is permitted.
"""
from contextlib import ExitStack
import copy
import json
import math
from pathlib import Path
import signal
import socket
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import motion_plan_service as service
import motion_program
import social_motion_coordinator as coordinator
import social_program_timeline as timeline
import upper_body_telemetry as upper_telemetry
from test_social_program_timeline import real_reference

SKIP_RANGE_SCENARIOS = ('skip_range_three_missing','skip_range_all_missing',
                        'skip_range_near','skip_range_bad_odom','skip_range_stale_odom',
                        'navigation_terminal_residual')
PAUSE_RANGE_SCENARIOS = ('pause_range_release','pause_range_missing_cancel','pause_range_long_hold')
CONFIGURED_RANGE_SCENARIOS = SKIP_RANGE_SCENARIOS+PAUSE_RANGE_SCENARIOS


class Clock:
    def __init__(self):self.value=1000.;self.callback=lambda dt:None;self.count=0
    def now(self):return self.value
    def sleep(self,dt):
        self.count+=1
        if self.count>10000:raise AssertionError('Supervisor failed to terminate')
        dt=max(dt,1e-6);self.value+=dt;self.callback(dt)


class Rig:
    def __init__(self,folder,scenario=None,steps=None):
        self.folder,self.scenario,self.clock=folder,scenario,Clock()
        self.pose=[0.,0.,0.];self.velocity=[0.,0.,0.];self.command=[0.,0.,0.]
        self.steering=[0.]*4;self.path=self.wheel_path=0.;self.last_moved=999.
        self.events=[];self.processes=[];self.monitors=[];self.held=[];self.released=[]
        self.motion_started=self.failure_stamp=self.cancel_stamp=None
        self.pause_started=None;self.stationary_checks=[]
        self.fault_owners=[];self.input_enabled=True
        self.query_reserved_at=None;self.flock_attempts=[];self.capture_collector_states=[]
        baseline={f'{b}:{m}':.01 for b in ('can0','can1') for m in range(1,8)}
        reference=real_reference(baseline)
        self.perimeter=reference['odometry_config']['wheel_perimeter_m']
        self.radius=reference['odometry_config']['driver_chassis_radius_m']
        self.physical_radius=math.hypot(*reference['odometry_config']['wheel_xy_m'][0])
        if steps is None:steps=[(.2,0.,0.,'both','both'),(0.,0.,0.,'left','left'),(0.,-.15,0.,'right','right')]
        rows=[dict(duration_s=3.,dx_m=x,dy_m=y,yaw_deg=yaw,arm_cue=arm,
                   elbow_delta_deg=15. if arm!='none' else 0.,hand_cue=hand,
                   finger_raw_delta=-16. if hand!='none' else 0.) for x,y,yaw,arm,hand in steps]
        self.program=motion_program.compile_proposal(dict(schema_version=1,kind='motion_proposal',
            source=dict(type='waypoints' if scenario in CONFIGURED_RANGE_SCENARIOS else 'preset',
                        id='offline-service',title='离线执行链测试'),
            motion=dict(type='semantic_steps',steps=rows)),reference)
        self.endpoint=service.ipc.MotionPlanEndpoint('offline-session','offline-ticket',self.program['plan_hash'],
                                                    run_dir=folder,clock=self.clock.now)
        self.request_id='offline-request-0001'
        self.accepted=dict(schema_version=1,kind='gui_motion_plan_input_v1',boot_id=service.ipc.BOOT,
            monotonic_s=self.clock.value,session_id=self.endpoint.session_id,request_id=self.request_id,
            ticket_id=self.endpoint.ticket_id,plan_hash=self.endpoint.plan_hash,active=True,awaiting_terminal=True,
            execution_enabled=True,neutral=True,ready=True,manual_armed=False,arm_resident_owner=None,
            other_control_busy=False,sent_twist=[0.,0.,0.])
        self.coord=types.SimpleNamespace(STOPPED=False,FAULT_OWNERS=self.fault_owners,
            lock=self.lock,read_distance_odometry=self.odom,
            validate_preparation_wheels=coordinator.validate_preparation_wheels,
            cleanup_confirmed=coordinator.cleanup_confirmed,recover_arm=self.recover_arm)
        self.server=types.SimpleNamespace(coord=self.coord,endpoint=self.endpoint,clock=self.clock.now,
            log_root=folder/'logs',prepared=dict(expires_monotonic_s=2000.,driver_configuration_sha256='offline-driver'),emit=self.emit)
        if scenario in CONFIGURED_RANGE_SCENARIOS:self.server.prepared['range_policy']='skip_invalid'
        if scenario in PAUSE_RANGE_SCENARIOS:self.server.prepared['obstacle_response']='pause_resume'
        self.clock.callback=self.advance
        self.publish_input()

    def lock(self,stack,path):
        self.held.append(path);stack.callback(self.released.append,path)

    def collector_reserved(self):
        # Real read-only collector admission logic consumes only temp IPC.
        reserved=upper_telemetry.query_reserved()
        if reserved and self.query_reserved_at is None:self.query_reserved_at=self.clock.value
        return bool(reserved)

    def query_open(self,path,mode):
        if path!='/tmp/svtrobo-upper-query.lock' or mode!='a':
            raise AssertionError('Unexpected non-temporary open in service test')
        rig=self
        class Handle:
            acquired=False
            closed=False
            def __enter__(self):return self
            def __exit__(self,*args):self.close()
            def close(self):
                if self.acquired and not self.closed:rig.released.append(path)
                self.closed=True
        return Handle()

    def query_flock(self,handle,flags):
        self.flock_attempts.append(self.clock.value)
        if flags!=service.fcntl.LOCK_EX|service.fcntl.LOCK_NB:
            raise AssertionError('Unexpected query lock operation')
        if not self.collector_reserved():
            raise AssertionError('Exclusive lock attempted before explicit collector reservation')
        # Fake the current shared query window releasing after 120 ms. No real
        # /tmp file is opened, and this function never invokes fcntl itself.
        if self.scenario=='query_never_yields' or self.clock.value-self.query_reserved_at<.12:
            raise BlockingIOError('Fake collector still finishing its shared query')
        handle.acquired=True
        self.held.append('/tmp/svtrobo-upper-query.lock')

    def recover_arm(self,folder):
        # Fake recovery is an explicit measured-disabled proof, never a device call.
        before=service.ipc.read(folder/'arms_before.json')
        result=dict(disabled_confirmed=True,disabled_states={k:dict(status_nibble=0) for k in before['original_watchdogs']},
                    restored_watchdogs=before['original_watchdogs'])
        service.ipc.write(folder/'guardian_arm_cleanup.json',result)

    def publish_input(self):
        record=copy.deepcopy(self.accepted)
        record.update(monotonic_s=self.clock.value,active=self.input_enabled,execution_enabled=self.input_enabled,
                      sent_twist=list(self.command))
        last=self.events[-1] if self.events else {}
        headings=last.get('steering_prepare_headings')
        if headings is not None:
            self.steering=list(headings)
            record['steering_feedback']=dict(mode=2,target_headings=list(headings),active=True,ready=True,
                max_error=0.,feedback_age=0.,received_monotonic_s=self.clock.value,source_monotonic_s=self.clock.value)
        service.ipc.write(self.endpoint.INPUT,record)

    def emit(self,phase='aborted',**fields):
        entry=dict(time=self.clock.value,phase=phase,**copy.deepcopy(fields),
                   **copy.deepcopy(self.endpoint.context_fields))
        self.events.append(entry)
        if fields.get('stage')=='obstacle_paused' and self.pause_started is None:
            self.pause_started=self.clock.value
        self.command=list(fields.get('base_velocity',[0.,0.,0.]))
        if any(self.command) and self.motion_started is None:self.motion_started=self.clock.value
        self.endpoint.write(self.endpoint.OUTPUT,self.endpoint.stamped(phase=phase,request_id=self.request_id,**fields))
        self.publish_input()
        self.collector_reserved()

    def advance(self,dt):
        vx,vy,wz=self.command
        speed=math.hypot(vx,vy)
        if speed:
            rpm=math.trunc(speed*60/self.perimeter+1e-9);actual=rpm*self.perimeter/60.
            vx,vy,wz=vx/speed*actual,vy/speed*actual,0.
        elif wz:
            rpm=math.trunc(abs(wz)*self.radius*60/self.perimeter+1e-9)
            wz=math.copysign(rpm*self.perimeter/(60*self.physical_radius),wz)
        c,s=math.cos(self.pose[2]),math.sin(self.pose[2])
        self.pose[0]+=(c*vx-s*vy)*dt;self.pose[1]+=(s*vx+c*vy)*dt;self.pose[2]+=wz*dt
        self.velocity=[vx,vy,wz];self.path+=math.hypot(vx,vy)*dt
        self.wheel_path+=(math.hypot(vx,vy)+abs(wz)*self.physical_radius)*dt
        if (self.scenario == 'navigation_terminal_residual' and speed
                and self.events and self.events[-1].get('active_segment_index') == 0):
            # Reproduce a ~6.6 mm lateral arrival residual on a 20 cm first leg.
            drift = math.hypot(vx,vy)*dt*(.006584/.20)
            self.pose[1] += drift
            self.velocity[1] += drift/dt
            extra_path = math.hypot(math.hypot(vx,vy)*dt,drift)-math.hypot(vx,vy)*dt
            self.path += extra_path;self.wheel_path += extra_path
        if any(self.velocity):self.last_moved=self.clock.value
        if self.scenario=='gui_cancel' and self.motion_started is not None and self.clock.value-self.motion_started>.4:
            self.input_enabled=False
            if self.cancel_stamp is None:self.cancel_stamp=self.clock.value
        if (self.scenario in ('pause_range_missing_cancel','pause_range_long_hold') and self.pause_started is not None
                and self.clock.value-self.pause_started>=(125. if self.scenario=='pause_range_long_hold' else 12.)):
            self.input_enabled=False
            if self.cancel_stamp is None:self.cancel_stamp=self.clock.value
        self.publish_input()

    def odom(self):
        now=self.clock.value
        record=dict(boot_id=service.ipc.BOOT,session_id='odom-session',calibration_id='test-cal',
            config=copy.deepcopy(self.program['reference']['odometry_config']),online=True,valid=True,
            monotonic_s=now,sample_time_s=now,x_m=self.pose[0],y_m=self.pose[1],yaw_rad=self.pose[2],
            path_m=self.path,vx_m_s=self.velocity[0],vy_m_s=self.velocity[1],wz_rad_s=self.velocity[2],gap_count=0,
            feedback=dict(valid=True,steering_rad=list(self.steering),source_times_s=[now]*8,
                          fault_codes=dict(front=0,rear=0,steering=[0]*4)))
        if (self.scenario in ('skip_range_bad_odom','skip_range_stale_odom')
                and self.motion_started is not None and now-self.motion_started>.4):
            if self.failure_stamp is None:self.failure_stamp=now
            if self.scenario=='skip_range_bad_odom':record['valid']=False
            else:record.update(monotonic_s=now-1.,sample_time_s=now-1.)
        return record

    def monitor(self,**kwargs):
        rig=self
        if self.scenario=='pause_range_long_hold':
            import social_base_monitor as receiver
            import socket
            import struct
            class Receiver(receiver.BaseMotionMonitor):
                def __init__(self):
                    super().__init__(clock=rig.clock.now,
                        wall_clock_ns=lambda:round((1700000000+rig.clock.value)*1e9),**kwargs)
                    self.closed=False;self.resets=[];self.proof=not kwargs
                def open(self):return self
                def close(self):self.closed=True
                def poll(self):
                    speed=math.hypot(*rig.velocity[:2])+abs(rig.velocity[2])*rig.physical_radius
                    raw=round(speed*60/rig.perimeter*10)
                    stamp=self.wall_clock_ns()
                    anc=[(socket.SOL_SOCKET,receiver.SO_TIMESTAMPNS,receiver.STAMP.pack(stamp//10**9,stamp%10**9))]
                    for node in receiver.NODES:
                        for index,sub,values in ((0x606C,3,(raw,raw)),(0x6077,3,(0,0)),(0x603F,0,(0,0))):
                            data=bytes([0x43,index&255,index>>8,sub])+struct.pack('<hh',*values)
                            self.ingest(receiver.FRAME.pack(node,8,data),anc)
                def reset_distance(self):
                    super().reset_distance();self.resets.append((rig.clock.value,self.distance_limit_m))
            monitor=Receiver();self.monitors.append(monitor);return monitor
        class Monitor:
            def __init__(self):
                self.error=None;self.proof=not kwargs;self.distance_limit_m=kwargs.get('distance_limit_m',.65)
                self.start_path=rig.wheel_path;self.opened=False;self.closed=False;self.resets=[]
            def open(self):self.opened=True;return self
            def __enter__(self):return self.open()
            def __exit__(self,*args):self.close()
            def poll(self):
                if rig.wheel_path-self.start_path>self.distance_limit_m:self.error='DISTANCE_LIMIT'
            def health(self,stationary=False):
                if self.error:raise service.BaseMonitorError(self.error)
                if self.proof and rig.scenario=='no_stop_proof':raise service.BaseMonitorError('No independent wheel reply')
                if stationary and rig.clock.value-rig.last_moved<.5:raise service.BaseMonitorError('NOT_STATIONARY_582')
                if stationary:rig.stationary_checks.append((rig.clock.value,self.proof))
                return dict(observed_wheel_travel_m=rig.wheel_path-self.start_path,
                    hubs={name:dict(wheel_rpm_vendor_sign=[0.,0.]) for name in ('front','rear')})
            def set_stationary_pause(self, paused):pass
            def reset_distance(self):
                self.health(stationary=True);self.start_path=rig.wheel_path
                self.resets.append((rig.clock.value,self.distance_limit_m))
            def close(self):
                self.closed=True
                if not self.proof and rig.scenario=='monitor_close_error':raise OSError('Fake monitor close failed')
        monitor=Monitor();self.monitors.append(monitor);return monitor

    def popen(self,command,**_kwargs):
        args={command[i]:command[i+1] for i in range(len(command)-1) if command[i].startswith('--') and command[i]!='--execute'}
        if '/tmp/svtrobo-upper-query.lock' not in self.held:
            raise AssertionError('Worker started without exclusive upper query ownership')
        if self.scenario=='second_spawn_failure' and args['--part']=='hands':
            raise OSError('Injected second worker spawn failure')
        worker=FakeWorker(self,args['--part'],Path(args['--folder']))
        self.processes.append(worker);return worker


class FakeWorker:
    def __init__(self,rig,part,folder):
        self.rig,self.part,self.folder=rig,part,folder;self.returncode=None;self.signals=[]
        self.created=rig.clock.value;self.abort_since=None
        self.lease_history=[]
        self.context=timeline.ProgramContext(rig.program,rig.endpoint.session_id,rig.endpoint.ticket_id,
                                             rig.endpoint.plan_hash,endpoint=rig.endpoint)
        self.context.request_id=rig.request_id
        if part=='arms':
            service.ipc.write(folder/'arms_before.json',dict(original_watchdogs={k:0 for k in rig.program['reference']['native_arm_positions']}))
        else:service.ipc.write(folder/'hands_before.json',dict(origins_raw=rig.program['reference']['hands_raw']))

    def finish(self,completed,error=None):
        self.returncode=0
        result=dict(completed=completed,error=error,no_write=False,**self.context.metadata())
        if self.part=='arms':
            before=service.ipc.read(self.folder/'arms_before.json')
            result.update(disabled_confirmed=True,disabled_states={k:dict(status_nibble=0) for k in before['original_watchdogs']},
                          restored_watchdogs=before['original_watchdogs'])
        else:result['freeze']=dict(confirmed=True)
        service.ipc.write(self.folder/f'{self.part}_result.json',result)
        service.ipc.write(self.folder/f'{self.part}_state.json',service.ipc.stamped(
            phase='finished' if completed else 'aborted',result=result,**self.context.metadata()))

    def poll(self):
        if self.returncode is not None:return self.returncode
        rig=self.rig;ctx=self.context
        if rig.scenario=='unresponsive_worker' and self.part=='hands':return None
        try:lease=ctx.lease(self.folder,rig.request_id)
        except RuntimeError as exc:self.finish(False,str(exc));return self.returncode
        self.lease_history.append(dict(time=rig.clock.value,phase=lease['phase'],
            index=ctx.index,elapsed=ctx.elapsed))
        if lease['phase']=='finishing':
            self.finish(rig.scenario!='finish_worker_abort',
                        'Injected final worker failure' if rig.scenario=='finish_worker_abort' else None)
            return self.returncode
        phase='ready' if lease['phase']=='preparing' else 'running'
        if phase=='running':
            ctx.update_settled(ctx.point()['done'],True,rig.clock.value)
            if ctx.segment_done:phase='motion_complete' if ctx.complete else 'segment_complete'
        fields=ctx.metadata()
        if rig.motion_started is not None and rig.clock.value-rig.motion_started>.4 and self.part=='arms':
            if rig.scenario=='worker_aborted':phase='aborted'
            if rig.scenario=='worker_wrong_segment':fields['segment_index']=-1
            if rig.scenario in ('worker_aborted','worker_wrong_segment') and rig.failure_stamp is None:
                rig.failure_stamp=rig.clock.value
        service.ipc.write(self.folder/f'{self.part}_state.json',service.ipc.stamped(phase=phase,**fields))
        return None

    def send_signal(self,sig):
        self.signals.append(sig)
        if self.rig.scenario=='unresponsive_worker' and self.part=='hands':raise OSError('Fake SIGTERM failed')
        self.finish(False,'Terminated')
    def kill(self):self.returncode=-9
    def wait(self,timeout=None):return self.returncode


class ExecutionTests(unittest.TestCase):
    def run_case(self,scenario=None,steps=None):
        with tempfile.TemporaryDirectory() as name,ExitStack() as patches:
            rig=Rig(Path(name),scenario,steps)
            patches.enter_context(patch.object(service.time,'monotonic',rig.clock.now))
            patches.enter_context(patch.object(service.time,'sleep',rig.clock.sleep))
            patches.enter_context(patch.object(service,'BaseMotionMonitor',rig.monitor))
            patches.enter_context(patch.object(service,'driver_configuration',return_value='offline-driver'))
            patches.enter_context(patch.object(service,'open',rig.query_open,create=True))
            patches.enter_context(patch.object(service.fcntl,'flock',rig.query_flock))
            patches.enter_context(patch.object(upper_telemetry.control_session,'RUN',rig.folder))
            patches.enter_context(patch.object(upper_telemetry.control_session,'INPUT',rig.folder/'ordinary-input.json'))
            patches.enter_context(patch.object(service.subprocess,'Popen',rig.popen))
            patches.enter_context(patch.object(socket,'socket',side_effect=AssertionError('Hardware forbidden')))
            validations=[]
            def validate(program):
                validations.append((len(rig.processes),rig.clock.value))
                reserved=rig.collector_reserved()
                rig.capture_collector_states.append(reserved)
                if reserved:raise ValueError('Collector offline after explicit reservation')
                if '/tmp/svtrobo-upper-query.lock' in rig.held:
                    raise ValueError('Collector unavailable while query lock is held')
                if scenario=='start_invalid':raise ValueError('Frozen reference changed')
                return copy.deepcopy(program['reference'])
            patches.enter_context(patch.object(service,'validate_start',validate))
            execution=service.PlanExecution(rig.server,rig.program,rig.accepted)
            if scenario in CONFIGURED_RANGE_SCENARIOS:
                # These scenarios exercise constructor/config wiring, not an
                # injected guard that could hide a missing execution policy.
                self.assertIsNotNone(execution.obstacle_guard)
                self.assertEqual(execution.obstacle_guard.missing_range_policy,'skip_invalid')
            if scenario in PAUSE_RANGE_SCENARIOS:self.assertIsNotNone(execution.pause_monitor)
            if scenario in ('range_transient','range_timeout','range_preparing_transient')+CONFIGURED_RANGE_SCENARIOS:
                if scenario not in CONFIGURED_RANGE_SCENARIOS:
                    execution.obstacle_guard=service.RouteObstacleGuard(service.ipc.BOOT)
                original_read=service.read_optional
                preparing_gap_started=None
                def ranges_or_temp(path):
                    nonlocal preparing_gap_started
                    if str(path)!='/run/svtrobo-telemetry/distance.json':return original_read(path)
                    now=rig.clock.value;stamp=math.floor(now*5)/5
                    since=now-rig.motion_started if rig.motion_started is not None else -1.
                    if scenario in PAUSE_RANGE_SCENARIOS:
                        elapsed_pause=now-rig.pause_started if rig.pause_started is not None else None
                        unknown=(scenario=='pause_range_missing_cancel' and elapsed_pause is not None
                                 and elapsed_pause>=.4)
                        near=since>=.2 and (elapsed_pause is None or elapsed_pause<12. or scenario=='pause_range_long_hold')
                        return dict(schema_version=1,kind='distance',boot_id=service.ipc.BOOT,
                            online=True,monotonic_ns=int(stamp*1e9),direction_mapping_verified=True,
                            sensors={name:dict(valid=not (name=='left' and unknown),
                                status_code=2 if name=='left' and unknown else 0,
                                distance_m=None if name=='left' and unknown else .15 if name=='left' and near else 1.,
                                monotonic_ns=int(stamp*1e9)) for name in ('front','right','rear','left')})
                    if scenario=='skip_range_all_missing':return {}
                    if scenario in SKIP_RANGE_SCENARIOS:
                        valid_name='front' if scenario=='skip_range_near' else 'rear'
                        return dict(schema_version=1,kind='distance',boot_id=service.ipc.BOOT,
                            online=True,monotonic_ns=int(stamp*1e9),direction_mapping_verified=True,
                            sensors={name:dict(valid=name==valid_name,
                                status_code=0 if name==valid_name else 2,
                                distance_m=(.15 if name=='front' and since>=.4 else 1.) if name==valid_name else None,
                                monotonic_ns=int(stamp*1e9)) for name in ('front','right','rear','left')})
                    if scenario=='range_preparing_transient':
                        if execution.index==1 and execution.lease_phase=='preparing' and preparing_gap_started is None:
                            preparing_gap_started=now
                        bad=preparing_gap_started is not None and now-preparing_gap_started<.4
                    else:
                        bad=since>=.6 and (scenario=='range_timeout' or since<1.)
                    return dict(schema_version=1,kind='distance',boot_id=service.ipc.BOOT,
                        online=True,monotonic_ns=int(stamp*1e9),direction_mapping_verified=True,
                        sensors={name:dict(valid=not (name=='front' and bad),
                            status_code=2 if name=='front' and bad else 0,
                            distance_m=None if name=='front' and bad else 1.,
                            monotonic_ns=int(stamp*1e9)) for name in ('front','right','rear','left')})
                patches.enter_context(patch.object(service,'read_optional',ranges_or_temp))
            result=execution.run()
            rig.checkpoint=service.ipc.read(result['checkpoint_path']) if result.get('checkpoint_path') else None
            retained=len(rig.fault_owners)
            released_before=list(rig.released)
            for owner in rig.fault_owners:owner.close()
            return result,rig,validations,retained,released_before

    def test_navigation_residual_warns_and_continues_turn_and_next_world_goal(self):
        steps=[(.2,0.,0.,'none','none'), (0.,0.,15.,'none','none'), (.2,0.,0.,'none','none')]
        result,rig,_,retained,_=self.run_case('navigation_terminal_residual',steps=steps)
        self.assertTrue(result['completed'],result.get('error'))
        self.assertTrue(result['stop_confirmed']);self.assertEqual(retained,0)
        self.assertEqual(len(result['segments']),3)
        first=result['segments'][0]['tracking']
        self.assertGreater(first['target_position_error_m'],.005)
        self.assertLess(first['target_position_error_m'],.015)
        self.assertEqual(first['terminal_position_tolerance_m'],.015)
        self.assertTrue(first['terminal_residual_warning'])
        self.assertTrue(any(w.get('code')=='navigation_terminal_residual' and w.get('segment_index')==0
                            for w in result['warnings']))
        for item in result['segments']:
            self.assertTrue(item['tracking']['navigation_mode'])
            self.assertEqual(item['tracking']['target_pose_xyyaw'],rig.program['segments'][item['index']]['target_pose_xyyaw'])
        self.assertLess(math.dist(rig.pose[:2],rig.program['segments'][-1]['target_pose_xyyaw'][:2]),.005)

    def test_three_segments_translate_hold_sideways_keep_one_pair_of_workers(self):
        result,rig,validations,retained,released=self.run_case()
        self.assertTrue(result['completed'],result)
        self.assertTrue(result['stop_confirmed'],result)
        self.assertEqual(len(result['segments']),3)
        self.assertEqual([w.part for w in rig.processes],['arms','hands'])
        self.assertEqual(len(validations),3)
        self.assertTrue(all(count==0 for count,_ in validations))
        self.assertEqual(retained,0);self.assertEqual(len(released),3)
        self.assertAlmostEqual(rig.pose[0],.2,delta=.005)
        self.assertAlmostEqual(rig.pose[1],-.15,delta=.005)
        for index in range(3):
            prep=next(i for i,e in enumerate(rig.events) if e['stage']=='segment_preparing' and e['active_segment_index']==index)
            ready=next(i for i,e in enumerate(rig.events[prep:],prep) if e['stage']=='limb_ready')
            running0=next(i for i,e in enumerate(rig.events[ready:],ready) if e['stage']=='limb_running')
            first_motion=next(i for i,e in enumerate(rig.events[running0:],running0) if e['stage']=='executing_segment')
            self.assertLess(prep,ready);self.assertLess(ready,running0);self.assertLess(running0,first_motion)
        self.assertTrue(all(e['phase']=='running' for e in rig.events if e['stage'] in ('stopping','verifying_stopped')))

    def test_transient_range_gap_stops_then_resumes_same_goal_with_limb_timeline(self):
        result,rig,_,retained,_=self.run_case('range_transient',steps=[(.2,0.,0.,'both','both')])
        self.assertTrue(result['completed'],result)
        self.assertTrue(result['stop_confirmed'])
        waits=[e for e in rig.events if e['stage']=='range_wait']
        self.assertTrue(waits)
        self.assertTrue(all(e['base_velocity']==[0.,0.,0.] for e in waits))
        self.assertTrue(any(any(e['base_velocity']) for e in rig.events if e['time']>waits[-1]['time']))
        self.assertAlmostEqual(rig.pose[0],.2,delta=.005)
        self.assertEqual(retained,0)
        self.assertEqual(len(rig.processes),2)

    def test_persistent_range_gap_aborts_after_wait_and_saves_stopped_checkpoint(self):
        result,rig,_,retained,_=self.run_case('range_timeout',steps=[(.2,0.,0.,'both','both')])
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'],result)
        self.assertIn('range_feedback_timeout',result['error'])
        waits=[e for e in rig.events if e['stage']=='range_wait'];self.assertTrue(waits)
        self.assertTrue(all(not any(e['base_velocity']) for e in rig.events if e['time']>=waits[0]['time']))
        self.assertIn('checkpoint_path',result);self.assertEqual(retained,0)

    def test_transient_gap_preparing_second_segment_preserves_live_limb_workers(self):
        result,rig,_,retained,_=self.run_case('range_preparing_transient',
            steps=[(.15,0.,0.,'both','both'),(0.,.15,0.,'both','both')])
        self.assertTrue(result['completed'],result)
        self.assertTrue(result['stop_confirmed'],result)
        waits=[e for e in rig.events if e['stage']=='range_wait']
        self.assertTrue(waits)
        self.assertTrue(all(e['active_segment_index']==1 and e['phase']=='preparing'
                            and e['base_velocity']==[0.,0.,0.] for e in waits))
        self.assertEqual(len(result['segments']),2)
        self.assertEqual(len(rig.processes),2)
        self.assertTrue(all(result[part]['completed'] for part in ('arms','hands')))
        self.assertAlmostEqual(rig.pose[0],.15,delta=.005)
        self.assertAlmostEqual(rig.pose[1],.15,delta=.005)
        self.assertEqual(retained,0)

    def test_explicit_skip_invalid_executes_original_goal_with_three_or_all_missing_ranges(self):
        for scenario in ('skip_range_three_missing','skip_range_all_missing'):
            with self.subTest(scenario=scenario):
                result,rig,_,retained,_=self.run_case(scenario,steps=[(.2,0.,0.,'both','both')])
                self.assertTrue(result['completed'],result)
                self.assertTrue(result['stop_confirmed'],result)
                self.assertAlmostEqual(rig.pose[0],.2,delta=.005)
                self.assertEqual(len(rig.processes),2)
                self.assertTrue(all(result[part]['completed'] for part in ('arms','hands')))
                self.assertFalse(any(e['stage']=='range_wait' for e in rig.events))
                self.assertEqual(retained,0)
                self.assertIsNone(rig.checkpoint)

    def test_explicit_skip_invalid_still_stops_at_fifth_valid_near_sample(self):
        result,rig,_,retained,_=self.run_case('skip_range_near',steps=[(.2,0.,0.,'both','both')])
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'],result)
        self.assertIn('five_near_samples',result['error'])
        self.assertEqual(result['obstacle_guard']['counts']['front'],5)
        self.assertEqual(set(result['obstacle_guard']['invalid_channels']),{'right','rear','left'})
        stopped=next(e['time'] for e in rig.events if e['stage']=='obstacle_stop')
        self.assertTrue(all(not any(e['base_velocity']) for e in rig.events if e['time']>=stopped))
        self.assertFalse(any(e['stage']=='range_wait' for e in rig.events))
        self.assertLess(rig.pose[0],.2)
        self.assertTrue(rig.checkpoint['stop_confirmed'])
        self.assertFalse(rig.checkpoint['automatic_resume_allowed'])
        self.assertEqual(rig.checkpoint['remaining_targets_xyyaw'],[[.2,0.,0.]])
        self.assertEqual(retained,0)

    def test_explicit_skip_invalid_does_not_bypass_invalid_or_stale_odometry(self):
        for scenario,reason in (('skip_range_bad_odom','odometry_unavailable'),
                                ('skip_range_stale_odom','odometry_stale_or_future')):
            with self.subTest(scenario=scenario):
                result,rig,_,retained,_=self.run_case(scenario,steps=[(.2,0.,0.,'both','both')])
                self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'],result)
                self.assertIn(reason,result['error'])
                self.assertIsNotNone(rig.failure_stamp)
                self.assertTrue(all(not any(e['base_velocity']) for e in rig.events if e['time']>=rig.failure_stamp))
                self.assertFalse(any(e['stage']=='range_wait' for e in rig.events))
                self.assertEqual(retained,0)

    def test_long_hold_uses_real_receiver_without_fake_stationary_travel(self):
        result,rig,_,retained,_=self.run_case('pause_range_long_hold',steps=[(.1,0.,0.,'both','both')])
        self.assertGreaterEqual(rig.cancel_stamp-rig.pause_started,125.)
        self.assertTrue(any(e['stage']=='obstacle_held' for e in rig.events))
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'])
        self.assertIsNone(rig.monitors[0].error)
        self.assertLess(rig.monitors[0].snapshot()['distance_estimate_m'],.1)

    def test_near_obstacle_pause_survives_wall_deadline_and_resumes_same_goal_and_workers(self):
        result,rig,_,retained,_=self.run_case('pause_range_release',steps=[(.1,0.,0.,'both','both')])
        self.assertTrue(result['completed'],result)
        self.assertTrue(result['stop_confirmed'],result)
        pauses=[e for e in rig.events if e['stage']=='obstacle_paused']
        resumes=[e for e in rig.events if e['stage']=='obstacle_resuming']
        self.assertTrue(pauses);self.assertEqual(len(resumes),1)
        self.assertEqual(pauses[0]['obstacle_guard']['reason'],'five_near_samples_pause')
        self.assertEqual(pauses[0]['obstacle_guard']['counts']['left'],5)
        self.assertTrue(all(e['base_velocity']==[0.,0.,0.] for e in pauses))
        self.assertTrue(all(e['obstacle_guard']['original_goal_xy']==[.1,0.] for e in pauses))
        resume_time=resumes[0]['time']
        self.assertGreaterEqual(resume_time-rig.pause_started,12.)
        running=next(e['time'] for e in rig.events if e['stage']=='executing_segment')
        self.assertGreater(resume_time-running,rig.program['segments'][0]['duration_s']+8.)
        self.assertTrue(any(abs(t-resume_time)<1e-8 and not proof for t,proof in rig.stationary_checks))
        self.assertTrue(any(any(e['base_velocity']) for e in rig.events if e['time']>resume_time))
        self.assertEqual(len(rig.processes),2)
        for worker in rig.processes:
            held=[p['elapsed'] for p in worker.lease_history
                  if rig.pause_started+.05<=p['time']<resume_time-.05 and p['phase']=='running']
            self.assertTrue(held)
            self.assertAlmostEqual(max(held),min(held),delta=1e-8)
            self.assertTrue(result[worker.part]['completed'])
        self.assertAlmostEqual(rig.pose[0],.1,delta=.005)
        self.assertIsNone(rig.checkpoint);self.assertEqual(retained,0)

    def test_latched_near_obstacle_cannot_resume_on_missing_ranges_and_b_cancels_cleanly(self):
        result,rig,_,retained,_=self.run_case('pause_range_missing_cancel',steps=[(.1,0.,0.,'both','both')])
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'],result)
        self.assertIn('cancelled',result['error'].lower())
        self.assertIsNotNone(rig.pause_started);self.assertIsNotNone(rig.cancel_stamp)
        self.assertGreaterEqual(rig.cancel_stamp-rig.pause_started,12.)
        self.assertFalse(any(e['stage']=='obstacle_resuming' for e in rig.events))
        self.assertTrue(all(not any(e['base_velocity']) for e in rig.events if e['time']>=rig.pause_started))
        missing=[e for e in rig.events if e['stage']=='obstacle_paused' and e['time']>=rig.pause_started+.6]
        self.assertTrue(missing)
        self.assertTrue(all('left' in e['obstacle_guard']['latched_directions']
                            and 'left' in e['obstacle_guard']['invalid_channels'] for e in missing))
        self.assertTrue(result['cleanup']['arms_confirmed']);self.assertTrue(result['cleanup']['hands_confirmed'])
        self.assertEqual(len(rig.processes),2);self.assertEqual(retained,0)

    def test_final_worker_abort_with_zero_exit_is_not_a_completed_plan(self):
        result,_,_,retained,_=self.run_case('finish_worker_abort',steps=[(0.,0.,0.,'both','both')])
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'],result)
        self.assertIn('execution result not completed',result['error']);self.assertEqual(retained,0)

    def test_worker_stopping_or_wrong_segment_prevents_further_base_motion(self):
        for scenario in ('worker_aborted','worker_wrong_segment'):
            with self.subTest(scenario=scenario):
                result,rig,_,_,_=self.run_case(scenario)
                self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'],result)
                self.assertIsNotNone(rig.failure_stamp)
                self.assertTrue(all(not any(e.get('base_velocity',[0,0,0]))
                                    for e in rig.events if e['time']>=rig.failure_stamp))

    def test_gui_cancel_zeros_and_collects_arm_hand_and_base_stop_evidence(self):
        result,rig,_,retained,_=self.run_case('gui_cancel')
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'],result)
        self.assertTrue(result['cleanup']['arms_confirmed']);self.assertTrue(result['cleanup']['hands_confirmed'])
        self.assertEqual(retained,0)
        self.assertTrue(all(not any(e.get('base_velocity',[0,0,0])) for e in rig.events if e['time']>=rig.cancel_stamp))

    def test_failed_independent_stop_proof_retains_all_actuator_locks(self):
        result,_,_,retained,released=self.run_case('no_stop_proof',steps=[(0.,0.,0.,'both','both')])
        self.assertFalse(result['stop_confirmed']);self.assertFalse(result['completed'])
        self.assertTrue(result['fault_latched']);self.assertGreaterEqual(retained,1);self.assertEqual(released,[])

    def test_start_revalidation_failure_spawns_nothing(self):
        result,rig,_,_,_=self.run_case('start_invalid')
        self.assertFalse(result['completed']);self.assertEqual(rig.processes,[])
        self.assertFalse(any(any(e.get('base_velocity',[0,0,0])) for e in rig.events))

    def test_monitor_close_failure_does_not_skip_independent_stop_proof(self):
        result,rig,_,_,_=self.run_case('monitor_close_error',steps=[(0.,0.,0.,'both','both')])
        self.assertIn('monitor_close_error',result)
        self.assertTrue(result['base_stop']['confirmed'],result)
        self.assertTrue(any(m.proof and m.opened for m in rig.monitors))

    def test_unresponsive_hand_is_killed_and_unknown_freeze_retains_locks(self):
        result,rig,_,retained,released=self.run_case('unresponsive_worker',steps=[(0.,0.,0.,'both','both')])
        self.assertFalse(result['completed']);self.assertFalse(result['stop_confirmed'])
        self.assertTrue(result['fault_latched']);self.assertGreaterEqual(retained,1);self.assertEqual(released,[])
        hand=next(p for p in rig.processes if p.part=='hands')
        self.assertEqual(hand.returncode,-9);self.assertIn(signal.SIGTERM,hand.signals)
        self.assertTrue(result['base_stop']['confirmed'])

    def test_read_only_final_capture_precedes_query_lock_and_all_worker_spawns(self):
        result,rig,validations,_,_=self.run_case(steps=[(0.,0.,0.,'both','both')])
        self.assertTrue(result['completed'],result)
        self.assertEqual(len(validations),3)
        self.assertTrue(all(count==0 for count,_ in validations))
        self.assertEqual(rig.held[-1],'/tmp/svtrobo-upper-query.lock')

    def test_second_worker_spawn_failure_cleans_up_first_worker(self):
        result,rig,_,retained,_=self.run_case('second_spawn_failure',steps=[(0.,0.,0.,'both','both')])
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'],result)
        self.assertIn('spawn failure',result['error'])
        self.assertEqual([p.part for p in rig.processes],['arms'])
        self.assertEqual(rig.processes[0].returncode,0)
        self.assertEqual(retained,0)

    def test_real_collector_reservation_occurs_only_after_final_capture_then_waits_for_yield(self):
        result,rig,validations,_,_=self.run_case(steps=[(0.,0.,0.,'both','both')])
        self.assertTrue(result['completed'],result)
        self.assertEqual(rig.capture_collector_states,[False,False,False])
        self.assertIsNotNone(rig.query_reserved_at)
        self.assertLessEqual(validations[-1][1],rig.query_reserved_at)
        self.assertGreater(len(rig.flock_attempts),1)
        self.assertGreaterEqual(rig.flock_attempts[-1]-rig.query_reserved_at,.12)
        self.assertLess(rig.flock_attempts[-1]-rig.query_reserved_at,1.)
        reservation=next(e for e in rig.events if e['stage']=='reserving_upper_bus')
        self.assertTrue(reservation['upper_query_reserved'])
        self.assertTrue(all(not e['upper_query_reserved'] for e in rig.events
                            if e['time']<rig.query_reserved_at))

    def test_collector_that_never_yields_has_bounded_no_worker_abort(self):
        result,rig,_,_,_=self.run_case('query_never_yields',steps=[(0.,0.,0.,'both','both')])
        self.assertFalse(result['completed']);self.assertTrue(result['stop_confirmed'],result)
        self.assertIn('did not yield',result['error'])
        self.assertEqual(rig.processes,[])
        self.assertLessEqual(rig.flock_attempts[-1]-rig.query_reserved_at,1.02)
        self.assertFalse(any(any(e.get('base_velocity',[0,0,0])) for e in rig.events))


if __name__=='__main__':unittest.main()
