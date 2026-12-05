"""Ideal quantized physics and failure boundaries; no hardware/ROS/files."""
import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from motion_segment_control import SegmentController, SegmentControlError, controller_for_program


def config(radius=.0875):
    return dict(wheel_perimeter_m=.647,driver_chassis_radius_m=radius,
                wheel_xy_m=[[.175,.175],[.175,-.175],[-.175,.175],[-.175,-.175]],calibration_id='calibration')


def reference(radius=.0875):
    return dict(boot_id='boot',odometry_identity=dict(boot_id='boot',session_id='session',calibration_id='calibration'),
                odometry_config=config(radius))


def segment(kind='translate',delta=(.2,0.,0.),start=(0.,0.,0.),duration=10.):
    dx,dy,yaw=delta;c,s=math.cos(start[2]),math.sin(start[2])
    return dict(index=0,base_type=kind,start_pose_xyyaw=list(start),
                target_pose_xyyaw=[start[0]+c*dx-s*dy,start[1]+s*dx+c*dy,start[2]+yaw],
                dx_m=dx,dy_m=dy,yaw_rad=yaw,duration_s=duration)


def odom(t=100.,**changes):
    result=dict(boot_id='boot',session_id='session',calibration_id='calibration',config=config(),
        valid=True,online=True,x_m=0.,y_m=0.,yaw_rad=0.,path_m=0.,vx_m_s=0.,vy_m_s=0.,wz_rad_s=0.,
        sample_time_s=t,monotonic_s=t,gap_count=0)
    result.update(changes);return result


def ideal_loop(row,*,actual_start=None,radius=.0875,navigation=False):
    ref=reference(radius);controller=SegmentController(row,ref,'boot',navigation=navigation)
    pose=list(actual_start or row['start_pose_xyyaw']);path=0.;now=100.;dt=.02
    latest=odom(now,config=copy.deepcopy(ref['odometry_config']),x_m=pose[0],y_m=pose[1],yaw_rad=pose[2])
    state=controller.anchor(latest,now);previous=[0.,0.,0.];trace=[]
    for i in range(1,math.ceil(controller.deadline_s/dt)+2):
        now=100.+i*dt;vx,vy,wz=previous
        speed=math.hypot(vx,vy)
        if speed:
            rpm=math.trunc(speed*60/.647+1e-9);actual=rpm*.647/60.
            vx,vy=vx/speed*actual,vy/speed*actual;wz=0.
        elif wz:
            rpm=math.trunc(abs(wz)*radius*60/.647+1e-9)
            wz=math.copysign(rpm*.647/(60*controller.radius_odom),wz)
        c,s=math.cos(pose[2]),math.sin(pose[2])
        pose[0]+=(c*vx-s*vy)*dt;pose[1]+=(s*vx+c*vy)*dt;pose[2]+=wz*dt
        path+=math.hypot(vx,vy)*dt
        latest=odom(now,config=copy.deepcopy(ref['odometry_config']),x_m=pose[0],y_m=pose[1],yaw_rad=pose[2],
                    path_m=path,vx_m_s=vx,vy_m_s=vy,wz_rad_s=wz)
        state=controller.update(latest,now,i*dt);previous=state['base_velocity'];trace.append(state)
        if state['reached']:return controller,state,trace
    raise AssertionError('Ideal controller failed to reach its goal')


class IdealTests(unittest.TestCase):
    def test_eight_translation_directions_and_nonzero_world_heading(self):
        for theta in [i*math.pi/4 for i in range(8)]:
            with self.subTest(theta=theta):
                row=segment(delta=(.20*math.cos(theta),.20*math.sin(theta),0.),start=(1.2,-.4,.63))
                controller,state,trace=ideal_loop(row)
                self.assertTrue(state['stop_latched'])
                self.assertLessEqual(state['target_position_error_m'],.005)
                self.assertEqual(state['base_velocity'],[0.,0.,0.])
                for frame in trace:
                    vx,vy,wz=frame['base_velocity']
                    self.assertEqual(wz,0.)
                    self.assertLessEqual(math.hypot(vx,vy),.05)
                    self.assertIn(frame['command_rpm'],(0,2,3,4))
                self.assertEqual(controller.target,row['target_pose_xyyaw'])

    def test_fixed_world_target_is_not_rebased_by_small_start_error(self):
        row=segment(start=(1.,2.,.5))
        actual=[1.01,1.995,.52]
        controller,state,trace=ideal_loop(row,actual_start=actual)
        self.assertEqual(state['target_pose_xyyaw'],row['target_pose_xyyaw'])
        self.assertLessEqual(state['target_position_error_m'],.005)
        self.assertNotAlmostEqual(controller.target_distance,.2)
        self.assertNotAlmostEqual(controller.expected_steering_headings()[0],0.)

    def test_both_rotation_signs_and_ninety_degrees(self):
        for degrees in (-90.,-15.,15.,90.):
            with self.subTest(degrees=degrees):
                row=segment('rotate',(0.,0.,math.radians(degrees)),start=(.7,-.3,7.),duration=12.)
                controller,state,trace=ideal_loop(row)
                self.assertLessEqual(abs(state['remaining_rad']),math.radians(1.))
                self.assertEqual(state['center_drift_m'],0.)
                self.assertGreater(state['progress_rad'],0.)
                for frame in trace:
                    vx,vy,wz=frame['base_velocity']
                    self.assertEqual([vx,vy],[0.,0.])
                    self.assertLessEqual(abs(wz),.6)
                    self.assertLessEqual(abs(wz)*controller.radius_command,.05)
                if abs(degrees)==90:self.assertGreater(controller.monitor_distance_limit_m,.46)

    def test_rotation_target_fixed_and_geometry_change_does_not_raise_wheel_speed(self):
        row=segment('rotate',(0.,0.,math.radians(15.)))
        old,oldstate,oldtrace=ideal_loop(row,actual_start=[0.,0.,math.radians(1.5)])
        new,newstate,newtrace=ideal_loop(row,actual_start=[0.,0.,math.radians(1.5)],radius=.245)
        self.assertEqual(oldstate['target_pose_xyyaw'],newstate['target_pose_xyyaw'])
        self.assertAlmostEqual(oldstate['measured_pose_xyyaw'][2],newstate['measured_pose_xyyaw'][2])
        self.assertGreater(max(abs(s['base_velocity'][2]) for s in oldtrace),
                           max(abs(s['base_velocity'][2]) for s in newtrace)*2.7)

    def test_hold_is_zero_for_entire_duration_and_stationary_dwell(self):
        row=segment('hold',(0.,0.,0.),duration=3.)
        controller,state,trace=ideal_loop(row)
        self.assertGreaterEqual(len(trace)*.02,3.)
        self.assertTrue(all(frame['base_velocity']==[0.,0.,0.] for frame in trace))
        self.assertIsNone(controller.expected_steering_headings())

    def test_inputs_and_returned_states_do_not_mutate_frozen_goal_or_config(self):
        row=segment();ref=reference();controller=SegmentController(row,ref,'boot')
        row['target_pose_xyyaw'][0]=99.;ref['odometry_config']['wheel_perimeter_m']=1.
        output=controller.anchor(odom(),100.);output['target_pose_xyyaw'][0]=99.
        self.assertEqual(controller.target,[.2,0.,0.])
        self.assertEqual(controller.reference['odometry_config']['wheel_perimeter_m'],.647)


class FaultTests(unittest.TestCase):
    def make(self,kind='translate',delta=None,**start):
        if delta is None:delta=(0.,0.,.2) if kind=='rotate' else (0.,0.,0.) if kind=='hold' else (.2,0.,0.)
        controller=SegmentController(segment(kind,delta),reference(),'boot')
        controller.anchor(odom(**start),100.)
        return controller

    def feed(self,c,t,**changes):return c.update(odom(100+t,**changes),100+t,t)

    def failure(self,c,reason,t=.02,**changes):
        with self.assertRaises(SegmentControlError) as failure:self.feed(c,t,**changes)
        self.assertEqual(failure.exception.reason,reason)
        self.assertEqual(failure.exception.state['base_velocity'],[0.,0.,0.])
        with self.assertRaises(SegmentControlError):self.feed(c,t+.02)

    def test_start_pose_and_stationarity_are_checked(self):
        for changes,reason in ((dict(x_m=.02001),'planned_start_position_mismatch'),
                               (dict(yaw_rad=math.radians(2.01)),'planned_start_yaw_mismatch'),
                               (dict(vx_m_s=.00301),'anchor_requires_stationary_odometry'),
                               (dict(wz_rad_s=.01501),'anchor_requires_stationary_odometry')):
            with self.subTest(changes=changes):
                with self.assertRaises(SegmentControlError) as error:self.make(**changes)
                self.assertEqual(error.exception.reason,reason)

    def test_changed_identity_config_gap_or_invalid_source_latches_failure(self):
        for changes,reason in ((dict(boot_id='other'),'odometry_identity_changed'),
                (dict(session_id='other'),'odometry_identity_changed'),(dict(calibration_id='other'),'odometry_identity_changed'),
                (dict(config=config(.245)),'odometry_config_changed'),(dict(gap_count=1),'odometry_gap_changed'),
                (dict(valid=False),'odometry_invalid_or_offline'),(dict(online=False),'odometry_invalid_or_offline'),
                (dict(x_m=math.nan),'nonfinite_or_missing_odometry'),(dict(gap_count=True),'invalid_odometry_gap_count'),
                (dict(sample_time_s=99.8),'stale_or_future_sample_time_s'),
                (dict(sample_time_s=100.03),'stale_or_future_sample_time_s')):
            with self.subTest(changes=changes):self.failure(self.make(),reason,**changes)

    def test_time_gap_reversal_repeated_sample_and_elapsed_integrity(self):
        self.failure(self.make(),'controller_update_gap',t=.16)
        c=self.make();self.feed(c,.02)
        self.failure(c,'time_reversed',t=.01)
        self.failure(self.make(),'same_sample_changed_pose_or_twist',sample_time_s=100.,x_m=.001)
        c=self.make();self.feed(c,.02)
        with self.assertRaises(SegmentControlError) as error:c.update(odom(100.04),100.04,.01)
        self.assertEqual(error.exception.reason,'elapsed_time_reversed')

    def test_translation_lateral_yaw_reverse_overshoot_and_path_limits(self):
        for changes,reason in ((dict(y_m=.02001),'lateral_limit'),(dict(yaw_rad=.04001),'yaw_limit'),
                (dict(x_m=-.01501),'reverse_limit'),(dict(x_m=.21501),'overshoot_limit'),
                (dict(path_m=.28001),'path_limit')):
            with self.subTest(changes=changes):self.failure(self.make(),reason,**changes)

    def test_rotation_center_reverse_overshoot_and_path_limits(self):
        for changes,reason in ((dict(x_m=.03001),'rotation_center_drift'),
                (dict(yaw_rad=-math.radians(3.01)),'rotation_reverse_limit'),
                (dict(yaw_rad=.2+math.radians(3.01)),'rotation_overshoot_limit'),
                (dict(path_m=.08001),'rotation_center_path_limit')):
            with self.subTest(changes=changes):self.failure(self.make('rotate'),reason,**changes)

    def test_hold_drift_is_detected(self):
        self.failure(self.make('hold'),'hold_position_drift',x_m=.02001)
        self.failure(self.make('hold'),'hold_yaw_drift',yaw_rad=.04001)

    def test_stall_stops_instead_of_increasing_or_retrying(self):
        for kind in ('translate','rotate'):
            with self.subTest(kind=kind):
                c=self.make(kind)
                with self.assertRaises(SegmentControlError) as error:
                    for i in range(1,151):self.feed(c,i*.02)
                self.assertEqual(error.exception.reason,'segment_progress_timeout')
                self.assertLessEqual(c.command_rpm,4)

    def test_stop_is_latched_and_never_reverses_to_correct_short_or_sideways_stop(self):
        c=self.make();first=self.feed(c,.02,x_m=.199,y_m=.006)
        self.assertTrue(first['stop_latched']);self.assertEqual(first['base_velocity'],[0,0,0])
        with self.assertRaises(SegmentControlError) as error:
            for i in range(2,32):
                result=self.feed(c,i*.02,x_m=.199,y_m=.006)
                self.assertEqual(result['base_velocity'],[0,0,0])
        self.assertEqual(error.exception.reason,'stopped_outside_target_tolerance')

    def test_stationary_dwell_and_post_reach_motion_are_required(self):
        c=self.make()
        for i in range(1,35):result=self.feed(c,i*.02,x_m=.199)
        self.assertTrue(result['reached'])
        self.failure(c,'reached_motion_detected',t=.70,x_m=.199,vx_m_s=.004)
        c=self.make('rotate')
        for i in range(1,35):result=self.feed(c,i*.02,yaw_rad=.199)
        self.assertTrue(result['reached'])
        self.failure(c,'reached_motion_detected',t=.70,yaw_rad=.199,wz_rad_s=.016)

    def test_deadline_cannot_be_extended_by_no_motion_hold(self):
        c=self.make('hold')
        # Keep motion below geometric limits but above stationary threshold.
        with self.assertRaises(SegmentControlError) as error:
            for i in range(1,902):self.feed(c,i*.02,vx_m_s=.004)
        self.assertEqual(error.exception.reason,'segment_deadline')

    def test_invalid_segment_and_geometry_are_rejected_before_anchor(self):
        invalid=[segment(delta=(1.01,0,0)),segment('rotate',(0,0,math.pi)),
                 segment(delta=(.2,0,.1)),segment('hold',(.1,0,0)),segment(duration=52.01)]
        for row in invalid:
            with self.subTest(row=row):
                with self.assertRaises(SegmentControlError):SegmentController(row,reference(),'boot')
        ref=reference();ref['odometry_config']['wheel_xy_m'][0]=[.17,.175]
        with self.assertRaises(SegmentControlError):SegmentController(segment('rotate',(0,0,.2)),ref,'boot')


class PauseTests(unittest.TestCase):
    def make(self,kind='translate'):
        delta={'translate':(.2,0.,0.),'rotate':(0.,0.,.2),'hold':(0.,0.,0.)}[kind]
        controller=SegmentController(segment(kind,delta,duration=3. if kind=='hold' else 10.),reference(),'boot')
        controller.anchor(odom(),100.)
        return controller

    def feed(self,c,t,*,paused=False,**changes):
        return c.update(odom(100.+t,**changes),100.+t,t,paused=paused)

    def test_pause_mid_segment_keeps_goal_and_restarts_from_zero_ramp(self):
        for kind in ('translate','rotate'):
            with self.subTest(kind=kind):
                c=self.make(kind);anchor=copy.deepcopy(c.anchor_pose);target=c.target[:];deadline=c.deadline_s
                for i in range(1,31):last=self.feed(c,i*.02)
                self.assertGreater(last['command_rpm'],0)
                elapsed_origin=c.elapsed_origin
                for i in range(31,71):
                    last=self.feed(c,i*.02,paused=True)
                    self.assertEqual(last['base_velocity'],[0.,0.,0.]);self.assertEqual(last['command_rpm'],0)
                    self.assertEqual(c.ramp_speed,0.);self.assertFalse(last['stop_latched']);self.assertFalse(last['reached'])
                    self.assertEqual(last['phase'],'paused')
                self.assertEqual(c.anchor_pose,anchor);self.assertEqual(c.target,target)
                self.assertEqual(c.deadline_s,deadline);self.assertEqual(c.elapsed_origin,elapsed_origin)
                self.assertAlmostEqual(c.progress_time,101.4)
                resumed=self.feed(c,1.42)
                self.assertEqual(resumed['base_velocity'],[0.,0.,0.])
                self.assertAlmostEqual(c.ramp_speed,c.config['accel_m_s2']*.02)
                for i in range(72,97):last=self.feed(c,i*.02)
                self.assertGreater(last['command_rpm'],0);self.assertFalse(last['stop_latched'])

    def test_pause_does_not_tolerate_bad_feedback_or_geometry(self):
        cases=[('translate',dict(y_m=.0201),'lateral_limit'),
               ('translate',dict(yaw_rad=.0401),'yaw_limit'),
               ('translate',dict(x_m=-.0151),'reverse_limit'),
               ('translate',dict(x_m=.2151),'overshoot_limit'),
               ('translate',dict(path_m=.281),'path_limit'),
               ('rotate',dict(x_m=.031),'rotation_center_drift'),
               ('rotate',dict(yaw_rad=-.06),'rotation_reverse_limit'),
               ('hold',dict(x_m=.021),'hold_position_drift'),
               ('translate',dict(valid=False),'odometry_invalid_or_offline'),
               ('translate',dict(session_id='new'),'odometry_identity_changed'),
               ('translate',dict(config=config(.245)),'odometry_config_changed'),
               ('translate',dict(gap_count=1),'odometry_gap_changed'),
               ('translate',dict(sample_time_s=99.8),'stale_or_future_sample_time_s')]
        for kind,changes,reason in cases:
            with self.subTest(reason=reason):
                c=self.make(kind)
                with self.assertRaises(SegmentControlError) as error:self.feed(c,.02,paused=True,**changes)
                self.assertEqual(error.exception.reason,reason)
                self.assertEqual(error.exception.state['base_velocity'],[0.,0.,0.])
                with self.assertRaises(SegmentControlError):self.feed(c,.04)

    def test_pause_cannot_freeze_elapsed_or_skip_feedback_updates(self):
        c=self.make()
        with self.assertRaises(SegmentControlError) as error:self.feed(c,.16,paused=True)
        self.assertEqual(error.exception.reason,'controller_update_gap')
        c=self.make();self.feed(c,.02,paused=True)
        with self.assertRaises(SegmentControlError) as error:
            for i in range(2,15):c.update(odom(100.+i*.02),100.+i*.02,.02,paused=True)
        self.assertEqual(error.exception.reason,'elapsed_clock_disagreement')

    def test_repeated_pause_cannot_extend_wall_deadline(self):
        c=self.make();deadline=c.deadline_s
        with self.assertRaises(SegmentControlError) as error:
            for i in range(1,math.ceil(deadline/.02)+2):self.feed(c,i*.02,paused=True)
        self.assertEqual(error.exception.reason,'segment_deadline')
        self.assertEqual(c.deadline_s,deadline)

    def test_pause_during_real_arrival_preserves_settling_and_reached_latches(self):
        c=self.make()
        first=self.feed(c,.02,x_m=.199)
        self.assertTrue(first['stop_latched']);stopped=c.stop_started
        for i in range(2,35):last=self.feed(c,i*.02,paused=True,x_m=.199)
        self.assertTrue(last['reached']);self.assertEqual(c.stop_started,stopped)
        self.assertEqual(self.feed(c,.70,x_m=.199)['base_velocity'],[0.,0.,0.])
        with self.assertRaises(SegmentControlError) as error:self.feed(c,.72,paused=True,x_m=.199,vx_m_s=.004)
        self.assertEqual(error.exception.reason,'reached_motion_detected')

    def test_pause_does_not_reset_existing_settle_deadline(self):
        c=self.make();self.feed(c,.02,x_m=.199,vx_m_s=.004)
        with self.assertRaises(SegmentControlError) as error:
            for i in range(2,96):self.feed(c,i*.02,paused=True,x_m=.199,vx_m_s=.004)
        self.assertEqual(error.exception.reason,'segment_settle_timeout')

    def test_hold_keeps_original_wall_duration_and_stationary_dwell(self):
        c=self.make('hold')
        for i in range(1,152):last=self.feed(c,i*.02,paused=True)
        self.assertTrue(last['reached']);self.assertEqual(last['base_velocity'],[0.,0.,0.])

    def test_pause_flag_must_be_explicit_boolean(self):
        for value in (1,None,'yes'):
            with self.subTest(value=value):
                with self.assertRaises(SegmentControlError) as error:self.feed(self.make(),.02,paused=value)
                self.assertEqual(error.exception.reason,'invalid_pause_state')


def delayed_translation(distance, *, feedback_delay=.14, command_delay=.08):
    """Offline 1-D plant, integer RPM and independent delay/acceleration.

    Position below is plant truth, not the delayed odometry used by control.
    This checks the selected model; it is not measured high-speed braking.
    """
    row=segment(delta=(distance,0.,0.));row['speed_limit_m_s']=.5
    controller=SegmentController(row,reference(),'boot');controller.anchor(odom(),100.)
    history=[(100.,0.,0.)];commands=[(100.,0.)];trace=[];x=velocity=0.
    for i in range(1,1001):
        now=100.+i*.02
        target=next(v for t,v in reversed(commands) if t<=max(100.,now-command_delay)+1e-8)
        velocity+=max(-.25*.02,min(.25*.02,target-velocity))
        x+=velocity*.02;history.append((now,x,velocity))
        stamp,position,speed=next(row for row in reversed(history)
                                 if row[0]<=max(100.,now-feedback_delay)+1e-8)
        measured=odom(now,sample_time_s=stamp,x_m=position,path_m=position,vx_m_s=speed)
        result=controller.update(measured,now,i*.02);trace.append(result)
        commands.append((now,math.trunc(result['base_velocity'][0]*60/.647+1e-8)*.647/60))
        if result['reached']:return controller,result,trace,x
    raise AssertionError('Delayed plant did not reach goal')


class SpeedProfileTests(unittest.TestCase):
    def make(self,cap=.5):
        row=segment(delta=(1.,0.,0.));row['speed_limit_m_s']=cap
        c=SegmentController(row,reference(),'boot');c.anchor(odom(),100.);return c

    def test_high_cap_delayed_plant_still_crawls_and_stops_within_five_mm(self):
        for distance in (.2,.3,1.):
            for lag in (0.,.1,.14):
                with self.subTest(distance=distance,feedback_delay=lag):
                    c,result,trace,true_x=delayed_translation(distance,feedback_delay=lag)
                    self.assertLessEqual(abs(true_x-distance),.005)
                    self.assertLessEqual(result['target_position_error_m'],.005)
                    self.assertLessEqual(max(s['command_wheel_speed_m_s'] for s in trace),.5)
                    self.assertEqual([s['command_rpm'] for s in trace if s['command_rpm']][-1],2)
                    if distance==1.:self.assertGreater(max(s['command_rpm'] for s in trace),30)
                    self.assertEqual(c.config['accel_m_s2'],.25)
                    self.assertEqual(c.config['decel_m_s2'],.25)

    def test_short_segment_does_not_fake_length_to_reach_max_speed(self):
        c,result,trace,true_x=delayed_translation(.03)
        self.assertEqual(c.target,[.03,0.,0.])
        self.assertLessEqual(abs(true_x-.03),.005)
        self.assertLess(max(s['command_wheel_speed_m_s'] for s in trace),.1)

    def test_external_limit_reduces_only_and_restore_reaccelerates(self):
        c=self.make()
        for i in range(1,51):last=c.update(odom(100+i*.02),100+i*.02,i*.02)
        self.assertGreater(last['command_wheel_speed_m_s'],.2)
        limited=c.update(odom(101.02),101.02,1.02,speed_limit_m_s=.1)
        self.assertLessEqual(limited['command_wheel_speed_m_s'],.1)
        self.assertEqual(limited['requested_speed_limit_m_s'],.5)
        self.assertEqual(limited['effective_speed_limit_m_s'],.1)
        c.update(odom(101.04),101.04,1.04)
        self.assertAlmostEqual(c.ramp_speed,.1+.25*.02)
        zero=c.update(odom(101.06),101.06,1.06,speed_limit_m_s=0.)
        self.assertEqual(zero['base_velocity'],[0.,0.,0.]);self.assertFalse(zero['reached'])
        self.assertFalse(zero['stop_latched']);self.assertEqual(zero['phase'],'speed_limited')
        resumed=c.update(odom(101.08),101.08,1.08)
        self.assertEqual(resumed['base_velocity'],[0.,0.,0.])
        self.assertAlmostEqual(c.ramp_speed,.25*.02)
        for value in (.50001,-.1,True,math.nan):
            with self.subTest(value=value):
                with self.assertRaisesRegex(SegmentControlError,'invalid_external_speed_limit'):
                    self.make().update(odom(100.02),100.02,.02,speed_limit_m_s=value)

    def test_dynamic_limit_finishes_original_goal_with_bounded_time_allowance(self):
        from route_speed_limit import route_speed_limit
        from test_route_obstacle_guard import distance
        row=segment(delta=(1.,0.,0.),duration=6.);row['speed_limit_m_s']=.5
        c=SegmentController(row,reference(),'boot');c.anchor(odom(),100.)
        x=speed=0.
        for i in range(1,3001):
            now=100+i*.02;x+=speed*.02
            measured=odom(now,x_m=x,path_m=x,vx_m_s=speed)
            cap=route_speed_limit(row,measured,distance(now,{'front':.351}),'boot',now)
            self.assertFalse(cap['brake_required_directions'])
            result=c.update(measured,now,i*.02,speed_limit_m_s=cap['speed_limit_m_s'])
            speed=math.trunc(result['base_velocity'][0]*60/.647+1e-8)*.647/60
            if result['reached']:break
        self.assertTrue(result['reached']);self.assertLessEqual(abs(x-1.),.005)
        self.assertGreater(i*.02,c.deadline_s)
        self.assertLess(c.speed_deadline_extension_s,1./(c.min_rpm*c.rpm_step))
        self.assertEqual(c.target,[1.,0.,0.])

    def test_reduced_speed_never_masks_stall_or_grants_unreachable_budget(self):
        c=self.make()
        with self.assertRaisesRegex(SegmentControlError,'segment_progress_timeout'):
            for i in range(1,501):c.update(odom(100+i*.02),100+i*.02,i*.02,speed_limit_m_s=.07349)
        c=self.make()
        with self.assertRaisesRegex(SegmentControlError,'segment_deadline'):
            for i in range(1,3001):c.update(odom(100+i*.02),100+i*.02,i*.02,speed_limit_m_s=0.)
        self.assertEqual(c.speed_deadline_extension_s,0.)

    def test_only_explicit_obstacle_pause_extends_movement_deadline(self):
        c=self.make();target=c.target[:]
        for i in range(1,1001):
            result=c.update(odom(100+i*.02),100+i*.02,i*.02,paused=True,freeze_deadline=True)
            self.assertEqual(result['base_velocity'],[0.,0.,0.]);self.assertFalse(result['reached'])
        self.assertEqual(c.target,target);self.assertAlmostEqual(c.deadline_extension_s,20.)
        result=c.update(odom(120.02),120.02,20.02)
        self.assertEqual(result['base_velocity'],[0.,0.,0.])
        self.assertAlmostEqual(c.ramp_speed,.25*.02)
        self.assertAlmostEqual(c.deadline_extension_s,20.)
        for flags in (dict(freeze_deadline=True),dict(paused=True,freeze_deadline=1)):
            with self.assertRaisesRegex(SegmentControlError,'invalid_deadline_freeze_state'):
                self.make().update(odom(100.02),100.02,.02,**flags)

    def test_frozen_motion_deadline_never_freezes_feedback_or_actual_settling(self):
        for changes,reason in ((dict(sample_time_s=99.8),'stale_or_future_sample_time_s'),
                               (dict(session_id='other'),'odometry_identity_changed'),
                               (dict(y_m=.021),'lateral_limit')):
            with self.subTest(reason=reason):
                with self.assertRaisesRegex(SegmentControlError,reason):
                    self.make().update(odom(100.02,**changes),100.02,.02,paused=True,freeze_deadline=True)
        c=self.make()
        with self.assertRaisesRegex(SegmentControlError,'segment_settle_timeout'):
            for i in range(1,100):
                c.update(odom(100+i*.02,x_m=.999,path_m=.999,vx_m_s=.004),100+i*.02,i*.02,
                         paused=True,freeze_deadline=True)

    def test_rotation_cap_and_legacy_segment_default_are_unchanged(self):
        c=SegmentController(segment(),reference(),'boot');self.assertEqual(c.speed_limit,.05)
        row=segment('rotate',(0.,0.,.2));row['speed_limit_m_s']=.5
        with self.assertRaisesRegex(SegmentControlError,'invalid_segment_speed_limit'):
            SegmentController(row,reference(),'boot')
        row['speed_limit_m_s']=.05
        controller,result,trace=ideal_loop(row)
        self.assertEqual(controller.max_rpm,4)
        self.assertLessEqual(max(s['command_wheel_speed_m_s'] for s in trace),.05)


class NavigationArrivalTests(unittest.TestCase):
    def settle(self, controller, *, endpoint, anchor=None, path=None):
        start = anchor or controller.segment['start_pose_xyyaw']
        controller.anchor(odom(100., x_m=start[0], y_m=start[1], yaw_rad=start[2]), 100.)
        for i in range(1, 32):
            now = 100.+i*.02
            result = controller.update(odom(now, x_m=endpoint[0], y_m=endpoint[1], yaw_rad=endpoint[2],
                path_m=math.dist(start[:2], endpoint[:2]) if path is None else path), now, i*.02)
        return result

    def test_recorded_6584mm_navigation_endpoint_is_reached_with_residual_warning(self):
        start = [.4742725674208728, .9146559256516285, 12.954758037109924]
        anchor = [.47437810620529824, .9141707403409729, 12.968925449128372]
        actual = [1.2572520708768693, 1.2421256818013948, 12.962686891719507]
        row = segment(delta=(.8482209252295398, 0., 0.), start=start)
        controller = SegmentController(row, reference(), 'boot', navigation=True)
        result = self.settle(controller, endpoint=actual, anchor=anchor, path=.8620323000860282)
        self.assertTrue(result['reached'])
        self.assertAlmostEqual(result['target_position_error_m'], .006584284972593142, places=9)
        self.assertAlmostEqual(result['remaining_m'], -.0004584163698481136, places=9)
        self.assertEqual(result['terminal_position_tolerance_m'], .015)
        self.assertTrue(result['terminal_residual_warning'])
        self.assertEqual(result['warnings'][0]['code'], 'navigation_terminal_residual')
        self.assertEqual(result['base_velocity'], [0., 0., 0.])
        self.assertEqual(result['target_pose_xyyaw'], row['target_pose_xyyaw'])

    def test_15mm_boundary_and_hard_running_boundaries_are_distinct(self):
        for lateral in (.014999, .015, -.015):
            result = self.settle(SegmentController(segment(), reference(), 'boot', navigation=True),
                                 endpoint=[.2, lateral, 0.])
            self.assertTrue(result['reached'])
        for lateral, reason in ((.015001, 'stopped_outside_target_tolerance'), (.020001, 'lateral_limit')):
            with self.assertRaisesRegex(SegmentControlError, reason):
                self.settle(SegmentController(segment(), reference(), 'boot', navigation=True),
                            endpoint=[.2, lateral, 0.])
        with self.assertRaisesRegex(SegmentControlError, 'yaw_limit'):
            self.settle(SegmentController(segment(), reference(), 'boot', navigation=True), endpoint=[.2, 0., .040001])

    def test_precision_and_recovery_children_keep_5mm(self):
        program = dict(source=dict(type='waypoints'), reference=reference())
        child = controller_for_program(segment(), program, 'boot', recovery_step=True)
        self.assertFalse(child.navigation)
        self.assertEqual(child.config['final_tolerance_m'], .005)
        with self.assertRaisesRegex(SegmentControlError, 'stopped_outside_target_tolerance'):
            self.settle(child, endpoint=[.2, .006584, 0.])
        for source in ('preset', 'gpt'):
            program['source']['type'] = source
            controller = controller_for_program(segment(), program, 'boot')
            self.assertEqual(controller.config['final_tolerance_m'], .005)
        for source in ('route', 'waypoints'):
            program['source']['type'] = source
            self.assertEqual(controller_for_program(segment(), program, 'boot').config['final_tolerance_m'], .015)

    def test_next_turn_then_translation_keep_original_world_target(self):
        actual = [.2004, .006568, .00793]
        turn = segment('rotate', (0., 0., math.pi/4), start=(.2, 0., 0.))
        _, turned, _ = ideal_loop(turn, actual_start=actual, navigation=True)
        self.assertTrue(turned['reached'])
        following = segment(delta=(.2, 0., 0.), start=turn['target_pose_xyyaw'])
        controller, result, _ = ideal_loop(following, actual_start=turned['measured_pose_xyyaw'], navigation=True)
        self.assertTrue(result['reached'])
        self.assertEqual(controller.target, following['target_pose_xyyaw'])
        self.assertLessEqual(result['target_position_error_m'], .005)


if __name__ == '__main__':unittest.main()
