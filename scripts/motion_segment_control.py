#!/usr/bin/env python3
"""Pure feedback controller for a fixed compiled base segment.

No files, clocks, devices or publishers. Actual wheel odometry is an estimate,
not ground truth. A failure permanently latches zero; the caller must separately
verify four-wheel stop and actuator cleanup before releasing control ownership.
"""
import copy
import math

from social_distance_control import _number, _config_hash
from motion_program import (PRECISION_FINAL_POSITION_TOLERANCE_M,
                            NAVIGATION_FINAL_POSITION_TOLERANCE_M)


class SegmentControlError(RuntimeError):
    def __init__(self, reason, state=None):
        super().__init__(reason)
        self.reason = str(reason)
        self.state = dict(state or {}, base_velocity=[0., 0., 0.], reached=False,
                          stop_latched=True, phase='failed', status='failed', reason=self.reason)


def vector(value, count):
    return (isinstance(value, (list, tuple)) and len(value) == count
            and all(_number(v) for v in value))


def require(value, reason):
    if not value: raise SegmentControlError(reason)


def controller_for_program(segment, program, boot_id, *, recovery_step=False):
    """Use one arrival policy in preview, normal execution and route rejoin.

    Bounded local-recovery primitives remain precision steps even though their
    parent is a navigation route. The compiled version/limits pin both modes.
    """
    require(isinstance(program, dict) and type(recovery_step) is bool, 'invalid_controller_program_mode')
    navigation = (not recovery_step and program.get('source', {}).get('type') in ('route', 'waypoints'))
    return SegmentController(segment, program['reference'], boot_id, navigation=navigation)


class SegmentController:
    """Anchor once, track a frozen world goal, then hold zero without retries."""
    def __init__(self, segment, reference, boot_id, *, navigation=False):
        require(type(navigation) is bool, 'invalid_navigation_mode')
        self.navigation = navigation
        require(isinstance(segment, dict) and isinstance(reference, dict)
                and isinstance(boot_id, str) and bool(boot_id), 'invalid_segment_reference_or_boot')
        self.segment, self.reference, self.boot_id = copy.deepcopy(segment), copy.deepcopy(reference), boot_id
        s = self.segment
        self.base_type = s.get('base_type')
        require(self.base_type in ('translate', 'rotate', 'hold'), 'invalid_segment_type')
        require(all(vector(s.get(k), 3) for k in ('start_pose_xyyaw', 'target_pose_xyyaw')),
                'invalid_segment_poses')
        self.planned_start, self.target = list(s['start_pose_xyyaw']), list(s['target_pose_xyyaw'])
        self.environment=reference.get('environment_context')
        self.environment_gesture=s.get('arm_cue','none')!='none' or s.get('hand_cue','none')!='none'
        if self.environment:
            from motion_environment import validate_context,require_segment
            self.environment=validate_context(self.environment,reference.get('odometry_identity'))
            require_segment(self.environment,self.planned_start,self.target,gesture=self.environment_gesture)
        require(all(abs(v) <= 10000 for v in self.planned_start+self.target), 'segment_pose_out_of_range')
        require(all(_number(s.get(k)) for k in ('dx_m','dy_m','yaw_rad','duration_s')),
                'invalid_segment_displacement_or_duration')
        require(0 < s['duration_s'] <= 52., 'segment_duration_exceeds_bound')
        self.duration_s, self.deadline_s = float(s['duration_s']), float(s['duration_s'])+8.
        self.deadline_extension_s = 0.
        self.speed_deadline_extension_s = 0.
        dx,dy,yaw = s['dx_m'],s['dy_m'],s['yaw_rad']
        c,sine = math.cos(self.planned_start[2]),math.sin(self.planned_start[2])
        predicted = [self.planned_start[0]+c*dx-sine*dy,
                     self.planned_start[1]+sine*dx+c*dy,self.planned_start[2]+yaw]
        require(all(abs(a-b) <= 1e-8 for a,b in zip(predicted,self.target)), 'segment_target_disagrees_with_delta')
        self.planned_distance = math.hypot(dx,dy)
        require(self.planned_distance <= 1.+1e-9 and abs(yaw) <= math.pi/2+1e-9,
                'segment_distance_or_angle_exceeded')
        require((self.base_type == 'translate' and self.planned_distance >= .015-1e-9 and abs(yaw) <= 1e-9)
                or (self.base_type == 'rotate' and self.planned_distance <= 1e-9 and abs(yaw) >= math.radians(2.)-1e-9)
                or (self.base_type == 'hold' and self.planned_distance <= 1e-9 and abs(yaw) <= 1e-9),
                'segment_must_be_separated_translation_rotation_or_hold')
        config, identity = self.reference.get('odometry_config'), self.reference.get('odometry_identity')
        require(isinstance(identity, dict) and set(identity) == {'boot_id','session_id','calibration_id'}
                and all(isinstance(v,str) and v for v in identity.values())
                and identity['boot_id'] == boot_id and self.reference.get('boot_id') == boot_id,
                'invalid_reference_odometry_identity')
        self.identity = tuple(identity[k] for k in ('boot_id','session_id','calibration_id'))
        require(isinstance(config,dict), 'missing_reference_odometry_config')
        perimeter,radius,xy = (config.get(k) for k in ('wheel_perimeter_m','driver_chassis_radius_m','wheel_xy_m'))
        require(_number(perimeter) and .1 <= perimeter <= 2.
                and _number(radius) and .05 <= radius <= .5, 'invalid_wheel_or_command_geometry')
        require(isinstance(xy,list) and len(xy) == 4 and all(vector(p,2) for p in xy)
                and all(.05 <= math.hypot(*p) <= .5 for p in xy), 'invalid_odometry_wheel_geometry')
        require(config.get('calibration_id') == self.identity[2], 'reference_calibration_mismatch')
        try: self.odom_config_hash = _config_hash(config)
        except (TypeError,ValueError,OverflowError): raise SegmentControlError('invalid_reference_config_json') from None
        self.radius_odom = sum(math.hypot(*p) for p in xy)/4.
        self.radius_command = float(radius)
        if self.base_type == 'rotate':
            a = abs(xy[0][0])
            expected = ((a,a),(a,-a),(-a,a),(-a,-a))
            require(a > 0 and all(abs(x-u) <= 1e-8 and abs(y-v) <= 1e-8
                                  for (x,y),(u,v) in zip(xy,expected)), 'rotation_requires_square_fl_fr_rl_rr_geometry')
        self.speed_limit = s.get('speed_limit_m_s', 0. if self.base_type == 'hold' else .05)
        require(_number(self.speed_limit) and
                ((self.base_type == 'translate' and .02 <= self.speed_limit <= .5)
                 or (self.base_type == 'rotate' and self.speed_limit == .05)
                 or (self.base_type == 'hold' and self.speed_limit == 0.)), 'invalid_segment_speed_limit')
        self.effective_speed_limit = self.speed_limit
        self.config = dict(freshness_s=.15, accel_m_s2=.25 if self.base_type=='translate' else .06,
            decel_m_s2=.25, braking_latency_s=.25, terminal_crawl_m=.025,
            min_rpm=2, max_rpm=50 if self.base_type=='translate' else 4, rpm_margin=.1,
            wheel_perimeter_m=float(perimeter), driver_chassis_radius_m=self.radius_command,
            odometry_radius_m=self.radius_odom, kp_s_inv=1.8, max_command_wheel_speed_m_s=self.speed_limit,
            settle_speed_m_s=.003, settle_wz_rad_s=.015, settle_hold_s=.5, settle_timeout_s=1.8,
            start_position_tolerance_m=.02, start_yaw_tolerance_rad=math.radians(2.),
            final_tolerance_m=(NAVIGATION_FINAL_POSITION_TOLERANCE_M if navigation
                               else PRECISION_FINAL_POSITION_TOLERANCE_M),
            final_tolerance_rad=math.radians(1.),
            max_lateral_m=.02, max_yaw_rad=.04, max_center_drift_m=.03,
            max_reverse_m=.015, max_overshoot_m=.015, max_reverse_rad=math.radians(3.),
            max_overshoot_rad=math.radians(3.), path_margin_m=.08,
            stop_trigger_m=.002, stop_prediction_s=.04, max_stop_prediction_m=.001,
            stop_trigger_rad=math.radians(.25), max_stop_prediction_rad=math.radians(.25),
            no_progress_timeout_s=1.5, progress_step_m=.002)
        self.rpm_step = perimeter/60.
        speed_cap = min(.05,.6*radius) if self.base_type == 'rotate' else self.speed_limit
        self.max_rpm = max(0, min(self.config['max_rpm'], math.floor(speed_cap/self.rpm_step-.1+1e-10)))
        threshold = .05*radius if self.base_type == 'rotate' else .02
        self.min_rpm = next((n for n in range(2,51) if (n+.1)*self.rpm_step > threshold), 51)
        require(self.base_type == 'hold' or self.min_rpm <= self.max_rpm, 'unreachable_integer_rpm_envelope')
        self.config.update(min_rpm=self.min_rpm,max_rpm=self.max_rpm)
        self.min_speed = (self.min_rpm+.1)*self.rpm_step
        self.peak_speed = (self.max_rpm+.1)*self.rpm_step
        self.sign = 1. if yaw >= 0 else -1.
        self.unit_world = self.unit_body = None
        self.target_distance = self.planned_distance
        self.target_angle = abs(yaw)
        self.monitor_distance_limit_m = (self.target_distance if self.base_type == 'translate'
            else self.radius_odom*self.target_angle if self.base_type == 'rotate' else 0.)+.08
        self.anchor_pose = self.last = self.last_now = self.last_elapsed = self.elapsed_origin = None
        self.last_result = self.failure = None
        self.phase = 'unanchored'
        self.ramp_speed = self.command_rpm = 0
        self.stop_started = self.settle_started = self.progress_time = None
        self.progress_checkpoint = self.best_progress = 0.

    def _fail(self, reason):
        self.failure,self.phase,self.command_rpm,self.ramp_speed = reason,'failed',0,0.
        raise SegmentControlError(reason,self.last_result)

    def _validate(self, odom, now):
        if self.failure: self._fail(self.failure)
        if not _number(now) or now < 0 or not isinstance(odom,dict): self._fail('invalid_clock_or_odometry')
        if odom.get('valid') is not True or odom.get('online') is not True: self._fail('odometry_invalid_or_offline')
        keys=('x_m','y_m','yaw_rad','path_m','vx_m_s','vy_m_s','wz_rad_s','sample_time_s','monotonic_s')
        if not all(_number(odom.get(k)) for k in keys): self._fail('nonfinite_or_missing_odometry')
        if any(abs(odom[k]) > 10000 for k in ('x_m','y_m','yaw_rad')) or odom['path_m'] < 0:
            self._fail('odometry_pose_or_path_out_of_range')
        gap=odom.get('gap_count')
        if type(gap) is not int or gap < 0: self._fail('invalid_odometry_gap_count')
        for key in ('sample_time_s','monotonic_s'):
            if not 0 <= now-odom[key] <= .15: self._fail('stale_or_future_'+key)
        if odom['sample_time_s'] > odom['monotonic_s']: self._fail('sample_after_publication')
        if tuple(odom.get(k) for k in ('boot_id','session_id','calibration_id')) != self.identity:
            self._fail('odometry_identity_changed')
        if self.environment:
            from motion_environment import require_live
            try:require_live(self.environment,odom,gesture=self.environment_gesture)
            except ValueError as exc:self._fail('environment_boundary: '+str(exc))
        try: config_hash=_config_hash(odom.get('config'))
        except (TypeError,ValueError,OverflowError): self._fail('invalid_odometry_config')
        if config_hash != self.odom_config_hash: self._fail('odometry_config_changed')
        if self.anchor_pose is not None and gap != self.anchor_pose['gap_count']: self._fail('odometry_gap_changed')
        fingerprint=tuple(odom[k] for k in keys[:7])
        if self.last is not None:
            if now < self.last_now or odom['sample_time_s'] < self.last['sample_time_s'] or odom['monotonic_s'] < self.last['monotonic_s']:
                self._fail('time_reversed')
            if now-self.last_now > .15: self._fail('controller_update_gap')
            if odom['sample_time_s'] == self.last['sample_time_s'] and fingerprint != self.last['fingerprint']:
                self._fail('same_sample_changed_pose_or_twist')
            if odom['path_m'] < self.last['path_m']-1e-9: self._fail('path_reversed')
        return fingerprint

    def _remember(self, odom, now, fingerprint):
        self.last=dict(sample_time_s=odom['sample_time_s'],monotonic_s=odom['monotonic_s'],
                       path_m=odom['path_m'],fingerprint=fingerprint)
        self.last_now=now

    def anchor(self, odom, now):
        if self.anchor_pose is not None: self._fail('already_anchored')
        fingerprint=self._validate(odom,now)
        c=self.config
        if math.hypot(odom['vx_m_s'],odom['vy_m_s']) > .003 or abs(odom['wz_rad_s']) > .015:
            self._fail('anchor_requires_stationary_odometry')
        actual=[odom['x_m'],odom['y_m'],odom['yaw_rad']]
        if math.hypot(actual[0]-self.planned_start[0],actual[1]-self.planned_start[1]) > .02+1e-10:
            self._fail('planned_start_position_mismatch')
        if abs(actual[2]-self.planned_start[2]) > c['start_yaw_tolerance_rad']+1e-10:
            self._fail('planned_start_yaw_mismatch')
        self.anchor_pose={k:odom[k] for k in ('x_m','y_m','yaw_rad','path_m','gap_count')}
        self._remember(odom,now,fingerprint)
        if self.base_type == 'translate':
            dx,dy=self.target[0]-actual[0],self.target[1]-actual[1]
            self.target_distance=math.hypot(dx,dy)
            if self.target_distance > self.planned_distance+.02+1e-8: self._fail('actual_translation_envelope')
            self.unit_world=(dx/self.target_distance,dy/self.target_distance) if self.target_distance > 1e-12 else (1.,0.)
            cosine,sine=math.cos(actual[2]),math.sin(actual[2]);ux,uy=self.unit_world
            self.unit_body=(cosine*ux+sine*uy,-sine*ux+cosine*uy)
            self.monitor_distance_limit_m=self.target_distance+.08
            already_close=self.target_distance <= c['final_tolerance_m']
        elif self.base_type == 'rotate':
            self.target_angle=self.sign*(self.target[2]-actual[2])
            if self.target_angle < -c['final_tolerance_rad']: self._fail('rotation_goal_already_passed')
            self.monitor_distance_limit_m=self.radius_odom*max(0.,self.target_angle)+.08
            already_close=abs(self.target_angle) <= c['final_tolerance_rad']
        else:
            already_close=True
        self.phase='settling' if already_close else 'anchored'
        if already_close: self.stop_started=now
        return self._result(odom,self._geometry(odom))

    def expected_steering_headings(self):
        if self.base_type == 'hold': return None
        if self.base_type == 'rotate':
            q=math.pi/4.;return [-q,q,q,-q]
        body=self.unit_body or (self.segment['dx_m'],self.segment['dy_m'])
        return [math.atan2(body[1],body[0])]*4

    def _geometry(self, odom):
        a=self.anchor_pose
        dx,dy=odom['x_m']-a['x_m'],odom['y_m']-a['y_m']
        yaw=odom['yaw_rad']-a['yaw_rad']
        result=dict(yaw_error_rad=yaw,path_m=odom['path_m']-a['path_m'],
                    center_drift_m=math.hypot(dx,dy),
                    target_position_error_m=math.hypot(self.target[0]-odom['x_m'],self.target[1]-odom['y_m']))
        if self.base_type == 'translate':
            ux,uy=self.unit_world
            result.update(progress_m=ux*dx+uy*dy,remaining_m=self.target_distance-(ux*dx+uy*dy),
                          lateral_m=-uy*dx+ux*dy,target_distance_m=self.target_distance)
            c,s=math.cos(odom['yaw_rad']),math.sin(odom['yaw_rad'])
            result['measured_progress_speed']=ux*(c*odom['vx_m_s']-s*odom['vy_m_s'])+uy*(s*odom['vx_m_s']+c*odom['vy_m_s'])
        elif self.base_type == 'rotate':
            result.update(progress_rad=self.sign*yaw,remaining_rad=self.sign*(self.target[2]-odom['yaw_rad']),
                          target_angle_rad=self.target_angle,measured_progress_speed=self.sign*odom['wz_rad_s'])
        else:
            result.update(progress_m=0.,remaining_m=0.,lateral_m=0.,measured_progress_speed=0.)
        return result

    def _result(self, odom, geometry, velocity=None, reached=False, reason=None):
        if self.environment:
            from motion_environment import require_live
            try:require_live(self.environment,odom,velocity,gesture=self.environment_gesture)
            except ValueError as exc:self._fail('environment_boundary: '+str(exc))
        position_tolerance = self.config['final_tolerance_m'] if self.base_type == 'translate' else None
        residual_warning = (reached and self.navigation and self.base_type == 'translate'
                            and geometry['target_position_error_m'] > PRECISION_FINAL_POSITION_TOLERANCE_M)
        warnings = []
        if residual_warning:
            warnings.append(dict(code='navigation_terminal_residual',
                actual_position_error_m=geometry['target_position_error_m'],
                accepted_position_tolerance_m=position_tolerance,
                precision_position_tolerance_m=PRECISION_FINAL_POSITION_TOLERANCE_M,
                message=f"导航到点残差 {geometry['target_position_error_m']*1000:.1f} mm"
                        f"（允许 {position_tolerance*1000:.0f} mm），已停稳；后续段继续指向原世界目标。"))
        result=dict(geometry,base_velocity=list(velocity or [0.,0.,0.]),base_type=self.base_type,
            target_pose_xyyaw=list(self.target),measured_pose_xyyaw=[odom['x_m'],odom['y_m'],odom['yaw_rad']],
            reached=reached,status='reached' if reached else 'running',phase=self.phase,
            reason=reason or self.phase,stop_latched=self.stop_started is not None,
            navigation_mode=self.navigation, terminal_position_tolerance_m=position_tolerance,
            precision_position_tolerance_m=PRECISION_FINAL_POSITION_TOLERANCE_M,
            terminal_residual_warning=bool(residual_warning), warnings=warnings,
            command_rpm=self.command_rpm,deadline_s=self.deadline_s,
            deadline_extension_s=self.deadline_extension_s,
            speed_deadline_extension_s=self.speed_deadline_extension_s,
            allowed_deadline_s=self.deadline_s+self.deadline_extension_s+self.speed_deadline_extension_s,
            requested_speed_limit_m_s=self.speed_limit,
            speed_limit_m_s=self.effective_speed_limit,
            effective_speed_limit_m_s=self.effective_speed_limit,
            command_wheel_speed_m_s=(self.command_rpm+.1)*self.rpm_step if self.command_rpm else 0.,
            monitor_distance_limit_m=self.monitor_distance_limit_m,
            measured_distance_source='wheel_odometry',ground_distance_verified=False,
            yaw_ground_verified=False,command_wz_is_physical_rate=False,
            odometry_session_id=self.identity[1],odometry_calibration_id=self.identity[2],
            odometry_config_hash=self.odom_config_hash)
        self.last_result=result
        return copy.deepcopy(result)

    def update(self, odom, now, elapsed, *, paused=False, speed_limit_m_s=None, freeze_deadline=False):
        """Validate wall-time feedback even during a reversible external pause.

        External limits may only reduce the pinned segment cap. Only an explicit
        obstacle pause freezes the motion deadline. A reachable external speed
        reduction adds one bounded traversal allowance, not an accumulating
        per-tick extension. Feedback, progress and settling remain real time.
        """
        if self.anchor_pose is None: self._fail('not_anchored')
        fingerprint=self._validate(odom,now)
        if type(paused) is not bool:self._fail('invalid_pause_state')
        if type(freeze_deadline) is not bool or freeze_deadline and not paused:
            self._fail('invalid_deadline_freeze_state')
        if speed_limit_m_s is not None and (not _number(speed_limit_m_s)
                or not 0 <= speed_limit_m_s <= self.speed_limit):self._fail('invalid_external_speed_limit')
        self.effective_speed_limit=self.speed_limit if speed_limit_m_s is None else speed_limit_m_s
        if not _number(elapsed) or elapsed < 0: self._fail('invalid_elapsed_time')
        if self.last_elapsed is not None and elapsed < self.last_elapsed: self._fail('elapsed_time_reversed')
        if self.elapsed_origin is None: self.elapsed_origin=now-elapsed
        if abs((now-self.elapsed_origin)-elapsed) > .15: self._fail('elapsed_clock_disagreement')
        dt=now-self.last_now;self.last_elapsed=elapsed
        if paused and freeze_deadline:self.deadline_extension_s+=dt
        if (self.base_type == 'translate' and not paused and self.stop_started is None
                and self.min_speed <= self.effective_speed_limit < self.speed_limit):
            capped_rpm = min(self.max_rpm, math.floor(self.effective_speed_limit/self.rpm_step-.1+1e-10))
            # Integer-RPM speed is what the driver can actually apply. A zero
            # or unreachable cap never buys time; nor does measured stalling.
            if capped_rpm >= self.min_rpm:
                extra = self.target_distance/self.rpm_step*(1./capped_rpm-1./self.max_rpm)
                self.speed_deadline_extension_s=max(self.speed_deadline_extension_s,extra)
        self._remember(odom,now,fingerprint)
        if paused:self.command_rpm=0;self.ramp_speed=0.
        g=self._geometry(odom);c=self.config
        # Save the current observation before a boundary raises a zero state.
        self._result(odom,g)
        stationary=math.hypot(odom['vx_m_s'],odom['vy_m_s']) <= .003 and abs(odom['wz_rad_s']) <= .015
        if self.base_type == 'translate':
            progress,remaining=g['progress_m'],g['remaining_m']
            self.best_progress=max(self.best_progress,progress)
            checks=((abs(g['lateral_m']) > .02,'lateral_limit'),(abs(g['yaw_error_rad']) > .04,'yaw_limit'),
                (progress < -.015 or self.best_progress-progress > .015,'reverse_limit'),
                (remaining < -.015,'overshoot_limit'),(g['path_m'] > self.target_distance+.08,'path_limit'))
            remaining_wheel=remaining
            progress_wheel=progress
            close=g['target_position_error_m'] <= c['final_tolerance_m']+1e-10
            prediction=min(.001,max(0.,g['measured_progress_speed'])*.04)
            stop_due=remaining <= .002+prediction
        elif self.base_type == 'rotate':
            progress,remaining=g['progress_rad'],g['remaining_rad']
            self.best_progress=max(self.best_progress,progress)
            checks=((g['center_drift_m'] > .03,'rotation_center_drift'),
                (progress < -c['max_reverse_rad'] or self.best_progress-progress > c['max_reverse_rad'],'rotation_reverse_limit'),
                (remaining < -c['max_overshoot_rad'],'rotation_overshoot_limit'),
                (g['path_m'] > .08,'rotation_center_path_limit'))
            remaining_wheel,progress_wheel=remaining*self.radius_odom,progress*self.radius_odom
            close=abs(remaining) <= c['final_tolerance_rad']
            prediction=min(c['max_stop_prediction_rad'],max(0.,g['measured_progress_speed'])*.04)
            stop_due=remaining <= c['stop_trigger_rad']+prediction
        else:
            checks=((g['center_drift_m'] > .02,'hold_position_drift'),
                    (abs(g['yaw_error_rad']) > .04,'hold_yaw_drift'),(g['path_m'] > .08,'hold_path_limit'))
            close=True;remaining_wheel=progress_wheel=0.;stop_due=True
        for failed,reason in checks:
            if failed:self._fail(reason)
        if elapsed > self.deadline_s+self.deadline_extension_s+self.speed_deadline_extension_s:self._fail('segment_deadline')
        if self.phase == 'reached':
            if not close:self._fail('reached_pose_drift')
            if not stationary:self._fail('reached_motion_detected')
            self.command_rpm=0
            return self._result(odom,g,reached=True)
        if self.base_type == 'hold':
            self.command_rpm=0;self.phase='holding'
            self.settle_started=(now if self.settle_started is None else self.settle_started) if stationary else None
            if elapsed >= self.duration_s and self.settle_started is not None and now-self.settle_started >= .5:
                self.phase='reached';return self._result(odom,g,reached=True)
            return self._result(odom,g)
        if stop_due and self.stop_started is None:
            self.stop_started=now;self.ramp_speed=0.
        if self.stop_started is not None:
            self.command_rpm=0;self.phase='settling'
            self.settle_started=(now if self.settle_started is None else self.settle_started) if stationary else None
            if self.settle_started is not None and now-self.settle_started >= .5:
                if not close:self._fail('stopped_outside_target_tolerance')
                self.phase='reached';return self._result(odom,g,reached=True)
            if now-self.stop_started > 1.8:self._fail('segment_settle_timeout')
            return self._result(odom,g)
        if paused:
            # Geometry/identity/freshness/deadline and irreversible stopping
            # checks above still apply. This is not arrival or settling.
            self.progress_time=now;self.phase='paused'
            return self._result(odom,g,reason='temporarily_paused')
        if self.effective_speed_limit < self.min_speed:
            self.progress_time=now;self.phase='speed_limited';self.command_rpm=0;self.ramp_speed=0.
            return self._result(odom,g,reason='external_limit_below_integer_rpm')
        if self.progress_time is not None:
            if progress_wheel-self.progress_checkpoint >= .002:
                self.progress_checkpoint,self.progress_time=progress_wheel,now
            elif now-self.progress_time > 1.5:self._fail('segment_progress_timeout')
        if self.base_type == 'translate':
            # Reserve latency travel before braking, then finish at the same
            # qualified 2-RPM crawl as the low-speed endpoint controller.
            available=max(0.,remaining_wheel-c['terminal_crawl_m'])
            lag=c['decel_m_s2']*c['braking_latency_s']
            braking=math.sqrt(lag*lag+self.min_speed*self.min_speed+2*c['decel_m_s2']*available)-lag
            desired=min(self.peak_speed,self.effective_speed_limit,max(self.min_speed,braking))
            if desired < self.ramp_speed:
                self.ramp_speed=max(desired,self.ramp_speed-c['decel_m_s2']*dt)
            else:self.ramp_speed=min(desired,self.ramp_speed+c['accel_m_s2']*dt)
            # A new safety cap must take effect immediately even while the
            # measured chassis is still physically decelerating.
            self.ramp_speed=min(self.ramp_speed,self.effective_speed_limit)
        else:
            desired=min(self.peak_speed,self.effective_speed_limit,max(self.min_speed,1.8*remaining_wheel))
            self.ramp_speed=min(desired,self.ramp_speed+c['accel_m_s2']*dt)
        rpm=min(self.max_rpm,math.floor(self.ramp_speed/self.rpm_step-.1+1e-10))
        if rpm < self.min_rpm:
            self.command_rpm=0;self.phase='ramping';return self._result(odom,g)
        self.command_rpm=rpm;self.phase='tracking'
        wheel_speed=(rpm+.1)*self.rpm_step
        if self.base_type == 'translate':
            velocity=[self.unit_body[0]*wheel_speed,self.unit_body[1]*wheel_speed,0.]
        else:
            velocity=[0.,0.,self.sign*wheel_speed/self.radius_command]
        if self.progress_time is None:self.progress_checkpoint,self.progress_time=progress_wheel,now
        return self._result(odom,g,velocity)
