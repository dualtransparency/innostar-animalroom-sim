"""Bounded local recovery branch of an already authorized route.

No publisher is created here. The original F710 ticket owns every command;
normal limb leases keep their elapsed time frozen. Range rays provide a local
reactive heuristic, not swept-volume or collision-free-space certification.
"""
import copy
import hashlib
import json
import math
import threading
import time

from motion_segment_control import SegmentController, SegmentControlError, controller_for_program
from steering_preparation import (PreparationRollPending, PreparationExhausted,
                                  PreparationRecovery, write_preparation_sample)
from route_speed_limit import fresh_ranges, route_speed_limit
from route_recovery_config import load_settings
from route_obstacle_pause import RouteObstaclePause
from social_base_monitor import BaseMonitorError
import social_session as ipc


def awaiting_wheel_settle(error, monitor):
    """A fresh wheel has not accumulated the stop interval, not a drive fault."""
    return not monitor.error and str(error).startswith('NOT_STATIONARY_')


def translated_segment(template, pose, *, target=None, dx=None, dy=None, speed=.05):
    """Keep the original world goal or generate one finite child translation."""
    pose = list(pose)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    if target is not None:
        wx, wy = target[0]-pose[0], target[1]-pose[1]
        dx, dy = c*wx+s*wy, -s*wx+c*wy
        target = [target[0], target[1], pose[2]]
    else:
        target = [pose[0]+c*dx-s*dy, pose[1]+s*dx+c*dy, pose[2]]
    distance = math.hypot(dx, dy)
    ipc.require(.015 <= distance <= 1., 'Recovery translation outside controller bounds')
    segment = copy.deepcopy(template)
    segment.update(base_type='translate', start_pose_xyyaw=pose, target_pose_xyyaw=target,
        dx_m=dx, dy_m=dy, yaw_rad=0., speed_limit_m_s=speed,
        duration_s=min(52., max(3., distance/max(.02, speed)*1.6+2.)))
    return segment


class LocalRecoveryExecution:
    """Mixin: helpers consume PlanExecution's existing ownership and feedback."""
    def init_local_recovery(self):
        from route_local_recovery import LocalRecoveryPlanner, POLICY
        enabled = (self.program.get('source', {}).get('type') in ('route', 'waypoints')
                   and self.program['reference'].get('local_recovery_policy') == POLICY)
        self.local_planner = LocalRecoveryPlanner() if enabled else None
        self.local_branch = None
        self.local_status = None
        self.local_step_id = 0
        self.local_attempted_m = 0.
        self.local_active_s = 0.
        self.local_actual_m = 0.
        self.local_incident_started = None
        self.local_failed_segments = set()
        self.local_model_attempted = False

    def local_observation(self):
        from motion_plan_service import read_optional
        odom = self.coord.read_distance_odometry()
        record = read_optional('/run/svtrobo-telemetry/distance.json')
        now = time.monotonic()
        # Independent freshness/identity/config/gap validation also while held.
        self.local_validator._validate(odom, now)
        self.local_validator._remember(odom, now, tuple(odom[k] for k in
            ('x_m','y_m','yaw_rad','path_m','vx_m_s','vy_m_s','wz_rad_s')))
        readings = fresh_ranges(record, ipc.BOOT, now)
        stamps = {k:record['sensors'][k]['monotonic_ns'] for k in readings}
        return odom, record, readings, stamps, now

    def local_tick(self, stage, *, velocity=None, headings=None, tracking=None, stationary=False):
        self.check()
        self.monitor.poll()
        self.monitor.health()
        self.states(required=True)
        if self.upper_recovery is not None and not self.upper_degraded:
            velocity=[0.,0.,0.]
        cancelled=bool(self.local_branch and self.local_branch.get('phase')=='cancelled')
        if cancelled:
            # Every cancelled frame carries a *current* independent proof.
            # Never refresh an old true flag while entering a settling wait.
            try:self.monitor.health(stationary=True)
            except Exception:
                self.local_status['stop_confirmed']=False
                raise
            ipc.require(not any(velocity or []) and headings is None,'Cancelled step cannot command motion or steering')
        if stationary:
            ipc.require(not any(velocity or []), 'Stationary lease with nonzero drive request')
            if not cancelled:
                try:
                    self.monitor.health(stationary=True)
                except BaseMonitorError as exc:
                    if not awaiting_wheel_settle(exc, self.monitor):raise
                    self.monitor.set_stationary_pause(False)
                    self.local_stop()
            self.monitor.set_stationary_pause(True)
        if self.local_branch is not None:
            self.local_branch['monotonic_s'] = time.monotonic()
        self.publish(stage, velocity=velocity, headings=headings, tracking=tracking,
                     stationary=stationary)
        time.sleep(.02)

    def local_stop(self):
        start = time.monotonic()
        while True:
            self.local_tick('local_recovery_stopping')
            self.local_observation()
            try:
                self.monitor.health(stationary=True)
                self.monitor.set_stationary_pause(True)
                return
            except BaseMonitorError as exc:
                if not awaiting_wheel_settle(exc,self.monitor) or time.monotonic()-start > 2.:
                    raise

    def local_plan(self, odom, readings, stamps, now, goal, blocked):
        length, width = self.program['reference']['local_recovery_footprint_m']
        plan=self.local_planner.plan(odom, readings, list(readings), goal,
            footprint_length_m=length, footprint_width_m=width, now=now,
            blocked_directions=blocked, range_sample_ids=stamps)
        environment=self.program['reference'].get('environment_context')
        if environment:
            from motion_environment import require_segment
            start=[odom[k] for k in ('x_m','y_m','yaw_rad')];c,s=math.cos(start[2]),math.sin(start[2])
            for item in plan.get('candidates',[]):
                if not item.get('executable'):continue
                end=[start[0]+c*item['dx_m']-s*item['dy_m'],start[1]+s*item['dx_m']+c*item['dy_m'],start[2]]
                try:require_segment(environment,start,end)
                except ValueError:item.update(executable=False,reason='laboratory_boundary')
            if plan.get('action')=='rejoin':
                try:require_segment(environment,start,[*goal,start[2]])
                except ValueError:plan.update(action='hold',reason='laboratory_boundary')
        return plan

    def local_select(self, plan, goal, blocked):
        """Inference runs off the control thread; all waiting outputs remain zero."""
        candidates = [c for c in plan.get('candidates', []) if c.get('executable') is True]
        if not candidates:
            return None
        selected = candidates[0]['id']
        metadata = dict(provider='local', reason='deterministic candidate ranking')
        if (not self.program['reference'].get('environment_context') and
                load_settings()['use_codex'] and not getattr(self,'local_model_attempted',False)):
            # Ask once for this incident, then close the loop locally from new
            # observations. Do not pay another model timeout every 15 cm.
            self.local_model_attempted=True
            from codex_recovery_selector import request_selection
            now = time.monotonic()
            digest = hashlib.sha256(json.dumps(plan, sort_keys=True, allow_nan=False).encode()).hexdigest()
            request = dict(incident_id=f'{self.request_id}:{self.index}:{self.local_step_id+1}',
                snapshot_hash=digest, captured_monotonic_s=now, expires_monotonic_s=now+10.,
                candidates=[dict(c, evidence=dict(kind=c.get('evidence'),
                    direction=c.get('direction'), dx_m=c['dx_m'], dy_m=c['dy_m'],
                    observed_range_m=c.get('observed_range_m'), required_range_m=c.get('required_range_m'),
                    original_goal_xy=goal, previous_steps=self.local_step_id,
                    reason=c.get('reason',''), space_verified_clear=False)) for c in candidates])
            result = {}
            def select():
                try:
                    result['value'] = request_selection(request, timeout_s=8.,
                        audit_dir=self.folder/f'local_selector_{self.local_step_id+1}')
                except Exception as exc:
                    result['error'] = str(exc)[:400]
            thread = threading.Thread(target=select, daemon=True)
            thread.start()
            while thread.is_alive() and time.monotonic()-now < 8.5:
                self.local_tick('local_recovery_planning', stationary=True)
                self.local_observation()
                self.monitor.health(stationary=True)
            if 'value' in result:
                choice, meta = result['value']
                if meta.get('accepted') is True:
                    selected = choice['candidate_id']
                    metadata = dict(provider='codex', reason=choice['reason'], metadata=meta)
                else:
                    metadata['reason'] = 'Codex rejected/unavailable; bounded local fallback: '+choice['reason']
            else:
                metadata['reason'] = 'Codex unavailable; bounded local fallback: '+result.get('error', 'timeout')
        self.local_status['selection'] = metadata
        self.result.setdefault('local_recovery_selections', []).append(dict(
            step=self.local_step_id+1, candidate_id=selected, **metadata))
        if selected == 'hold':
            return None
        # A model result is a suggestion; the latest live snapshot must still
        # generate the same legal candidate before its geometry can be pinned.
        odom, _, readings, stamps, now = self.local_observation()
        fresh = self.local_plan(odom, readings, stamps, now, goal, blocked)
        chosen=next((c for c in candidates if c['id']==selected),None)
        if chosen is None:return None
        return next((c for c in fresh.get('candidates', [])
                     if c.get('executable') is True and c.get('direction')==chosen.get('direction')
                     and all(abs(c[k]-chosen[k])<1e-9 for k in ('dx_m','dy_m','speed_limit_m_s'))), None)

    def local_align(self, controller):
        heads = controller.expected_steering_headings()
        recovery = PreparationRecovery(time.monotonic())
        warned=False
        initial_pose=None
        from motion_plan_service import matching_steering
        while True:
            odom, _, _, _, now = self.local_observation()
            record = self.check()
            ipc.require(record.get('sent_twist') == [0., 0., 0.], 'Recovery alignment output nonzero')
            pose=[odom[k] for k in ('x_m','y_m','yaw_rad')]
            if initial_pose is None:initial_pose=pose
            ipc.require(math.dist(pose[:2],initial_pose[:2])<=.01 and abs(pose[2]-initial_pose[2])<=.02,
                        'Recovery base moved during zero-speed steering')
            self.monitor.poll();wheels=self.monitor.health()
            rolling=False
            try:rpm,travel=self.coord.validate_preparation_wheels(wheels)
            except PreparationRollPending as exc:rpm,travel,rolling=exc.rpm,exc.travel_m,True
            stationary=False
            try:self.monitor.health(stationary=True);stationary=True
            except BaseMonitorError as exc:
                if not awaiting_wheel_settle(exc,self.monitor):raise
            state=recovery.observe(now,rpm=rpm,travel_m=travel,rolling=rolling,
                ready=matching_steering(record,heads,now),stationary=stationary)
            if state['first_roll'] and not warned:
                self.result.setdefault('warnings',[]).append(dict(code='steering_passive_roll',
                    segment_index=self.index,local_step_id=self.local_step_id,**state['first_roll'],
                    message=f"避障转舵时轮速 {state['first_roll']['max_prepare_rpm']:.1f} RPM，已撤转舵并等待停稳后重试。"))
                warned=True
            self.local_status['steering_preparation']=state
            write_preparation_sample(getattr(self,'preparation_log',None),now=now,source='local_recovery',
                state=state,wheels=wheels,odometry=odom)
            stage=('local_recovery_alignment' if state['send_headings'] else 'local_recovery_steering_settling')
            self.local_tick(stage,headings=heads if state['send_headings'] else None,
                            tracking=dict(steering_preparation=state,base_velocity=[0.,0.,0.]),stationary=False)
            if state['done']:return heads
            if state['exhausted']:raise PreparationExhausted(state['reason'])

    def local_preparation_cancelled(self, candidate, original, path_start, reason):
        """A never-started child may be cancelled only after real stop proof."""
        from route_local_recovery import POLICY
        self.local_stop()
        odom,_,_,_,now=self.local_observation()
        self.monitor.health(stationary=True)
        self.local_actual_m+=max(0.,odom['path_m']-path_start)
        ipc.require(self.local_actual_m<=POLICY['max_path_m']+.005,'Measured local recovery path budget exceeded')
        self.local_planner.record_step(candidate['id'],odom,now=now,succeeded=False,
                                      failure_reason='steering_preparation')
        self.local_branch['phase']='cancelled'
        self.local_status.update(reason='steering_preparation_held',preparation_reason=str(reason),
            stop_confirmed=True,cancelled_step_id=self.local_step_id,preserve_task=True)
        self.local_tick('local_recovery_held',stationary=True)
        self.result.setdefault('local_recovery_steps',[]).append(dict(id=self.local_step_id,
            candidate=candidate,completed=False,preparation_cancelled=True,failure_reason='steering_preparation',
            preparation_reason=str(reason),actual_pose_xyyaw=[odom[k] for k in ('x_m','y_m','yaw_rad')],
            original_goal_xy=original['target_pose_xyyaw'][:2]))
        return False

    def local_move(self, candidate, original, log):
        """One short closed-loop translation, with fresh directional checks."""
        from route_local_recovery import POLICY
        odom, _, _, _, now = self.local_observation()
        pose = [odom[k] for k in ('x_m','y_m','yaw_rad')]
        segment = translated_segment(original, pose, dx=candidate['dx_m'], dy=candidate['dy_m'])
        distance = math.hypot(segment['dx_m'], segment['dy_m'])
        ipc.require(self.local_step_id < POLICY['max_steps'] and
                    self.local_attempted_m+distance <= POLICY['max_path_m']+1e-9,
                    'Recovery budget exhausted')
        self.local_step_id += 1
        self.local_attempted_m += distance
        self.local_branch = dict(id=self.local_step_id, origin_segment_index=self.index,
            segment=dict(dx_m=segment['dx_m'], dy_m=segment['dy_m'], distance_m=distance,
                         speed_limit_m_s=.05), phase='preparing', monotonic_s=now)
        self.local_status.update(candidate=copy.deepcopy(candidate), step=self.local_step_id,
                                 original_goal_xy=original['target_pose_xyyaw'][:2])
        self.local_status.pop('cancelled_step_id',None)
        self.local_status.pop('stop_confirmed',None)
        self.monitor.set_stationary_pause(False)
        self.monitor.reset_distance()
        self.monitor.max_speed_m_s = .08
        self.monitor.distance_limit_m = distance+.08
        path_start=odom['path_m']
        controller = controller_for_program(segment, self.program, ipc.BOOT, recovery_step=True)
        try:self.local_align(controller)
        except PreparationExhausted as exc:
            return self.local_preparation_cancelled(candidate,original,path_start,exc)
        odom, _, _, _, now = self.local_observation()
        # Reanchor the relative primitive after steering; the fixed child
        # direction must match what the controller will actually command.
        current_pose=[odom[k] for k in ('x_m','y_m','yaw_rad')]
        ipc.require(math.dist(current_pose[:2],pose[:2])<=.01 and abs(current_pose[2]-pose[2])<=.02,
                    'Recovery base moved during zero-speed steering')
        segment=translated_segment(original,current_pose,dx=candidate['dx_m'],dy=candidate['dy_m'])
        controller=controller_for_program(segment,self.program,ipc.BOOT,recovery_step=True)
        controller.anchor(odom, now)
        self.local_branch['phase'] = 'running'
        start, missing_since = now, None
        completed = False
        pause_reason=None
        final_speed=None
        while True:
            odom, record, readings, _, now = self.local_observation()
            self.check(); self.monitor.poll(); self.monitor.health()
            self.states(required=True)
            from motion_plan_service import actual_steering
            actual_steering(odom, controller.expected_steering_headings(), now)
            speed = route_speed_limit(segment, odom, record, ipc.BOOT, now)
            final_speed=speed
            paused = bool(speed['brake_required_directions'] or speed['unknown_travel_directions']
                          or any(v < .12 for v in readings.values())
                          or self.upper_recovery is not None and not self.upper_degraded)
            budget_near = (self.local_actual_m+odom['path_m']-path_start >= POLICY['max_path_m']-.02
                or self.local_active_s+now-self.local_incident_started >= POLICY['max_time_s']-5.)
            paused = paused or budget_near
            reason=('recovery_budget' if budget_near else
                    'upper_recovery' if self.upper_recovery is not None and not self.upper_degraded else
                    'near_obstacle' if speed['brake_required_directions'] or any(v < .12 for v in readings.values()) else
                    'transient_range_missing' if speed['unknown_travel_directions'] else None)
            # Only a purely missing-data interval qualifies for a bounded retry.
            if not paused:pause_reason=None
            elif pause_reason is None or reason!='transient_range_missing':pause_reason=reason
            missing_since = (now if missing_since is None else missing_since) if paused else None
            try:
                tracking = controller.update(odom, now, now-start, paused=paused,
                    freeze_deadline=paused, speed_limit_m_s=speed['speed_limit_m_s'])
            except SegmentControlError as exc:
                if exc.reason!='stopped_outside_target_tolerance':raise
                pause_reason=exc.reason
                self.local_tick('local_recovery_stopping',tracking=exc.state)
                log.write(json.dumps(ipc.stamped(segment_index=self.index,local_recovery=self.local_branch,
                    tracking=exc.state),allow_nan=False)+'\n')
                break
            tracking.update(range_speed_control=speed,range_readings_m=readings,
                            recovery_pause_reason=pause_reason)
            self.local_tick('local_recovery_moving', velocity=tracking['base_velocity'],
                            tracking=tracking, stationary=False)
            log.write(json.dumps(ipc.stamped(segment_index=self.index, local_recovery=self.local_branch,
                tracking=tracking), allow_nan=False)+'\n')
            if tracking['reached']:
                completed = True
                break
            if missing_since is not None and now-missing_since >= 1.:
                break  # zero and reobserve; no failed original-target replay
        self.local_stop()
        odom, _, _, _, now = self.local_observation()
        self.local_actual_m+=max(0.,odom['path_m']-path_start)
        ipc.require(self.local_actual_m<=POLICY['max_path_m']+.005,'Measured local recovery path budget exceeded')
        self.local_planner.record_step(candidate['id'], odom, now=now, succeeded=completed,
                                      failure_reason=None if completed else pause_reason)
        self.local_branch['phase'] = 'finished'
        self.local_tick('local_recovery_observing', stationary=True)
        self.result.setdefault('local_recovery_steps', []).append(dict(
            id=self.local_step_id, candidate=candidate, completed=completed,
            failure_reason=None if completed else pause_reason,range_speed_control=final_speed,
            actual_pose_xyyaw=[odom[k] for k in ('x_m','y_m','yaw_rad')],
            original_goal_xy=original['target_pose_xyyaw'][:2]))

    def recover_local_route(self, original, controller, log):
        """Returns a freshly anchored controller to the unchanged world goal.

        No legal candidate or exhausted budget retains a zero-output task;
        cancellation remains responsive. This is not mission completion.
        """
        from route_local_recovery import POLICY
        self.local_validator = controller
        self.local_status = dict(space_verified_clear=False, mode='bounded_sparse_range_reactive',
                                 original_goal_xy=original['target_pose_xyyaw'][:2])
        goal = original['target_pose_xyyaw'][:2]
        blocked = list((self.obstacle_status or {}).get('latched_directions', []))
        begun = time.monotonic()
        self.local_incident_started=begun
        self.local_model_attempted=False
        self.local_stop()
        last_plan = -1.
        plan = None
        permanently_held = False
        select_after = begun
        while True:
            odom, _, readings, stamps, now = self.local_observation()
            cancelled=bool(self.local_branch and self.local_branch.get('phase')=='cancelled')
            self.local_tick('local_recovery_held' if cancelled else 'local_recovery_observing', stationary=True)
            self.monitor.health(stationary=True)
            if self.upper_recovery is not None and not self.upper_degraded:
                continue
            if now-last_plan < .1:
                continue
            last_plan = now
            exhausted = (self.local_step_id >= POLICY['max_steps'] or
                self.local_attempted_m >= POLICY['max_path_m']-.015 or
                self.local_actual_m >= POLICY['max_path_m']-.02 or
                self.local_active_s+now-begun > POLICY['max_time_s']-30.)
            if exhausted or permanently_held:
                if self.local_status.get('reason')!='steering_preparation_held':
                    self.local_status.update(reason='recovery_budget_or_no_candidate')
                self.local_status['preserve_task']=True
                # Finish the branch before a long wait so the gate does not
                # mistake deliberate task retention for an active child timeout.
                if self.local_branch is not None:
                    if self.local_branch.get('phase')!='cancelled':self.local_branch['phase']='finished'
                    self.local_tick('local_recovery_held', stationary=True)
                    self.local_branch=None
                self.local_tick('local_recovery_held', stationary=True)
                continue
            plan = self.local_plan(odom, readings, stamps, now, goal, blocked)
            self.local_status.update(reason=plan.get('reason'), candidates=plan.get('candidates', []),
                                     planner_memory=plan.get('memory', {}))
            if cancelled and plan['action']=='hold':
                self.local_status.update(reason='steering_preparation_held',planning_reason=plan.get('reason'))
            if plan['action'] == 'rejoin':
                # Ordinary route steering is not allowed during parent running;
                # the finished recovery branch explicitly owns this zero turn.
                if self.local_branch is None or self.local_branch.get('phase')=='cancelled':
                    permanently_held=True
                    continue
                pose = [odom[k] for k in ('x_m','y_m','yaw_rad')]
                if not .015 <= math.dist(goal, pose[:2]) <= 1.:
                    permanently_held=True
                    continue
                continuation = translated_segment(original, pose, target=original['target_pose_xyyaw'],
                    speed=original.get('speed_limit_m_s', .05))
                continuation['duration_s']=max(continuation['duration_s'],
                    original['duration_s']-self.elapsed)
                renewed = controller_for_program(continuation, self.program, ipc.BOOT)
                self.monitor.reset_distance()
                self.monitor.distance_limit_m = renewed.monitor_distance_limit_m
                try:self.local_align(renewed)
                except PreparationExhausted as exc:
                    self.local_stop()
                    self.local_status.update(reason='steering_preparation_held',preparation_reason=str(exc),
                                             stop_confirmed=True,preserve_task=True)
                    permanently_held=True
                    continue
                odom, _, _, _, now = self.local_observation()
                renewed.anchor(odom, now)
                self.local_tick('local_recovery_rejoining', stationary=True)
                self.local_branch=None
                self.pause_monitor=RouteObstaclePause(ipc.BOOT)
                self.monitor.set_stationary_pause(False)
                self.monitor.max_speed_m_s=max(.06, continuation['speed_limit_m_s']+.03)
                self.monitor.reset_distance()
                self.local_active_s+=now-begun
                self.local_status.update(reason='resume_original_world_goal', preserve_task=True)
                return renewed, continuation, now
            if plan['action'] == 'hold':
                self.local_tick('local_recovery_held', stationary=True)
                continue
            if now < select_after:
                continue
            candidate = self.local_select(plan, goal, blocked)
            if candidate is None:
                # Model hold / changed live readings are temporary. Reobserve
                # without creating an inference storm or replaying stale data.
                select_after=time.monotonic()+2.
                continue
            if self.local_attempted_m+candidate['distance_m'] > POLICY['max_path_m']+1e-9:
                permanently_held=True
                continue
            self.local_move(candidate, original, log)
