"""Coordinator session/stop tests, with simulated time, sockets and processes."""
from contextlib import ExitStack
import builtins
import copy
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import social_motion_coordinator as coordinator
import social_session as ipc


class Process:
    def __init__(self, done=True):
        self.done = done
        self.signals = []
    def poll(self):
        return 0 if self.done else None
    def send_signal(self, sig):
        self.signals.append(sig)
        self.done = True
    def kill(self):
        self.done = True
    def wait(self, timeout):
        return self.poll()


def arm_result():
    keys = [f'{bus}:{m}' for bus in ('can0', 'can1') for m in range(1, 8)]
    return {'disabled_confirmed': True, 'disabled_states': {k: {'status_nibble': 0} for k in keys},
            'restored_watchdogs': {k: 0 for k in keys}}


def wheel_snapshot(rpm=(0., 0., 0., 0.), observed=.001):
    return {'distance_estimate_m': observed+.01,
            'observed_wheel_travel_m': observed,
            'observed_wheel_travel_min_m': observed,
            'hubs': {name: {'wheel_rpm_vendor_sign': list(rpm[index:index+2]),
                             'raw_speed_0p1rpm': [round(-10*v) for v in rpm[index:index+2]],
                             'observed_wheel_travel_m': [observed, observed]}
                     for name, index in (('front', 0), ('rear', 2))}}


def distance_odometry(now):
    """File-boundary fixture; no live telemetry or physical device reads."""
    return ipc.stamped(session_id='offline-odom', calibration_id='offline-config',
                       sample_time_s=now, valid=True, online=True, gap_count=0,
                       x_m=0., y_m=0., yaw_rad=0., path_m=0.,
                       vx_m_s=0., vy_m_s=0., wz_rad_s=0.,
                       config={'wheel_perimeter_m': .647})


class DistanceFeedback:
    """Separately scheduled arrival lets orchestration tests vary limb/base order.

    Distance-control maths has its own pure tests. Here the actual coordinator
    must honor an independently delayed reached flag and zero-after-arrival.
    """
    def __init__(self, direction, events, reached_at=.08, failure_at=None):
        self.direction, self.events = direction, events
        self.reached_at, self.failure_at = reached_at, failure_at
        self.config = {'wheel_perimeter_m': .647}
        self.identity = self.odom_config_hash = self.anchor_pose = self.last_result = None

    def anchor(self, odometry, now):
        self.identity = tuple(odometry[k] for k in ('boot_id', 'session_id', 'calibration_id'))
        self.odom_config_hash = 'offline-config-hash'
        self.anchor_pose = {'gap_count': odometry['gap_count']}
        self.last_result = {'reached': False, 'base_velocity': [0., 0., 0.], 'phase': 'cue'}
        return dict(self.last_result)

    def update(self, odometry, now, profile_t):
        if self.failure_at is not None and profile_t >= self.failure_at:
            raise coordinator.DistanceControlError('injected_odometry_loss', self.last_result)
        reached = profile_t >= self.reached_at
        self.last_result = dict(reached=reached, phase='reached' if reached else 'tracking',
                                base_velocity=[.04 if profile_t > 0 and not reached else 0., 0., 0.],
                                progress_m=.3 if reached else .1, remaining_m=0. if reached else .2)
        self.events.append(('distance', profile_t, reached))
        return dict(self.last_result)


class CoordinatorTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.folder = Path(self.temp.name)
        coordinator.STOPPED = False

    def tearDown(self):
        for owner in coordinator.FAULT_OWNERS:
            owner.close()
        coordinator.FAULT_OWNERS.clear()
        self.temp.cleanup()

    def before(self):
        result = arm_result()
        ipc.write(self.folder/'arms_before.json', {'original_watchdogs': result['restored_watchdogs']})
        ipc.write(self.folder/'hands_before.json', {'origins_raw': {'can0': [255]*6, 'can1': [255]*6}})
        return result

    def test_dead_workers_and_no_initialized_targets_are_safe_no_write(self):
        self.assertTrue(coordinator.cleanup_confirmed(self.folder, {})['stop_confirmed'])

    def test_live_worker_cannot_be_acknowledged_even_with_good_result(self):
        self.assertFalse(coordinator.cleanup_confirmed(self.folder, {'arms': Process(False)})['stop_confirmed'])

    def test_disable_boolean_alone_does_not_confirm_stop(self):
        self.before()
        ipc.write(self.folder/'arms_result.json', {'disabled_confirmed': True})
        ipc.write(self.folder/'hands_result.json', {'freeze': {'confirmed': True}})
        self.assertFalse(coordinator.cleanup_confirmed(self.folder, {})['stop_confirmed'])

    def test_watchdog_restore_must_match_all_original_values(self):
        result = self.before()
        result['restored_watchdogs']['can1:4'] = 10000
        ipc.write(self.folder/'arms_result.json', result)
        ipc.write(self.folder/'hands_result.json', {'freeze': {'confirmed': True}})
        self.assertFalse(coordinator.cleanup_confirmed(self.folder, {})['stop_confirmed'])

    def test_guardian_can_confirm_recovered_arms_after_worker_error(self):
        result = self.before()
        ipc.write(self.folder/'arms_result.json', {'cleanup_error': 'timeout'})
        ipc.write(self.folder/'guardian_arm_cleanup.json', result)
        ipc.write(self.folder/'hands_result.json', {'freeze': {'confirmed': True}})
        self.assertTrue(coordinator.cleanup_confirmed(self.folder, {})['stop_confirmed'])

    def test_unconfirmed_hand_freeze_latches_unless_no_write_proved(self):
        result = self.before()
        ipc.write(self.folder/'arms_result.json', result)
        ipc.write(self.folder/'hands_result.json', {'freeze': {'confirmed': False}})
        self.assertFalse(coordinator.cleanup_confirmed(self.folder, {})['stop_confirmed'])
        ipc.write(self.folder/'hands_result.json', {'no_write': True})
        self.assertTrue(coordinator.cleanup_confirmed(self.folder, {})['stop_confirmed'])

    def test_uncertain_stop_never_emits_a_terminal_phase(self):
        for completed in (True, False):
            self.assertEqual(coordinator.result_phase({'completed': completed, 'stop_confirmed': False}), 'preparing')
        self.assertEqual(coordinator.result_phase({'completed': True, 'stop_confirmed': True}), 'finished')
        self.assertEqual(coordinator.result_phase({'completed': False, 'stop_confirmed': True}), 'aborted')

    def test_restart_does_not_ack_pending_same_boot_or_replay(self):
        for active in (True, False):
            phase, fields = coordinator.startup_status({'boot_id': ipc.BOOT, 'request_id': 'old',
                                                        'awaiting_terminal': True, 'active': active})
            self.assertEqual(phase, 'preparing')
            self.assertTrue(fields['recovery_required'])
            self.assertFalse(fields['stop_confirmed'])
        phase, _ = coordinator.startup_status({'boot_id': 'old_boot', 'request_id': 'old',
                                               'awaiting_terminal': True})
        self.assertEqual(phase, 'aborted')

    def test_alignment_requires_driver_ready_exact_heading_and_actual_freshness(self):
        good = {'steering_feedback': {'active': True, 'ready': True, 'heading': 3.141592653589793,
                                     'max_error': .04, 'feedback_age': .03, 'received_monotonic_s': 10., 'source_monotonic_s': 10.}}
        self.assertTrue(coordinator.steering_ready(good, -3.141592653589793, now=10.02))
        self.assertFalse(coordinator.steering_ready(good, 0., now=10.02))
        self.assertFalse(coordinator.steering_ready(good, 3.141592653589793, now=10.13))
        for field, value in [('active', False), ('ready', False), ('heading', float('nan')),
                             ('max_error', .081), ('feedback_age', -.1), ('received_monotonic_s', 11.), ('source_monotonic_s', 9.8),
                             ('source_monotonic_s', 10.01)]:
            altered = {'steering_feedback': dict(good['steering_feedback'], **{field: value})}
            self.assertFalse(coordinator.steering_ready(altered, 3.141592653589793, now=10.02))

    def test_unexpected_session_cleanup_exception_cannot_fall_back_to_idle_ack(self):
        initial = ipc.stamped(request_id=None, active=False, awaiting_terminal=False)
        active = ipc.stamped(request_id='new', active=True, armed=True, neutral=True, direction='up')
        outputs = []
        with ExitStack() as stack:
            stack.enter_context(patch.object(sys, 'argv', ['coordinator', '--execute', '--log-root', str(self.folder)]))
            stack.enter_context(patch.object(coordinator, 'open', side_effect=lambda *_:
                                            tempfile.TemporaryFile(mode='w+'), create=True))
            stack.enter_context(patch.object(coordinator.fcntl, 'flock', return_value=None))
            stack.enter_context(patch.object(coordinator.signal, 'signal', return_value=None))
            stack.enter_context(patch.object(ipc, 'read', side_effect=[initial, active]))
            stack.enter_context(patch.object(coordinator, 'execute_request', side_effect=OSError('disk full during cleanup')))
            stack.enter_context(patch.object(coordinator, 'output', side_effect=lambda *a, **k: outputs.append((a, k))))
            stack.enter_context(patch.object(coordinator.time, 'sleep', side_effect=lambda _: setattr(coordinator, 'STOPPED', True)))
            coordinator.main()
        self.assertTrue(outputs)
        self.assertTrue(all(args[1] == 'preparing' and values['stop_confirmed'] is False
                            for args, values in outputs))

    def run_steering(self, *, ready_after=.20, feedback_age=.01, heading_offset=0.,
                     moving_at=None, cancelled_at=None, stale_received=False,
                     settles_at=None, rolling_rpm=0., observed=.001, fault_at=None,
                     sent_twist=(0., 0., 0.)):
        clock, output_rows, health_calls = [100.], [], []
        expected_heading = math.pi  # down
        class Monitor:
            error = None
            def poll(self):
                pass
            def health(self, stationary=False):
                health_calls.append((clock[0], stationary))
                elapsed = clock[0]-100.
                if fault_at is not None and elapsed >= fault_at:
                    self.error = 'HUB_FAULT_582_00000001'
                    raise coordinator.BaseMonitorError(self.error)
                if stationary and ((moving_at is not None and elapsed >= moving_at)
                                   or (settles_at is not None and elapsed < settles_at)):
                    raise coordinator.BaseMonitorError('NOT_STATIONARY_581')
                return wheel_snapshot((rolling_rpm,)*4, observed)

        def check_request(_):
            elapsed = clock[0]-100.
            if cancelled_at is not None and elapsed >= cancelled_at:
                raise RuntimeError('F710 cancelled/disarmed/manual takeover')
            return {'sent_twist': list(sent_twist), 'steering_feedback': {
                'active': True, 'ready': elapsed >= ready_after,
                'heading': expected_heading+heading_offset, 'max_error': .04,
                'feedback_age': feedback_age,
                'received_monotonic_s': 100. if stale_received else clock[0],
                'source_monotonic_s': 100. if stale_received else clock[0]}}

        def write(path, record):
            self.assertEqual(path, ipc.OUTPUT)
            output_rows.append(record)

        with ExitStack() as stack:
            stack.enter_context(patch.object(ipc, 'check_request', side_effect=check_request))
            stack.enter_context(patch.object(ipc, 'write', side_effect=write))
            stack.enter_context(patch.object(coordinator.time, 'monotonic', side_effect=lambda: clock[0]))
            stack.enter_context(patch.object(coordinator.time, 'sleep', side_effect=lambda t: clock.__setitem__(0, clock[0]+t)))
            popen = stack.enter_context(patch.object(coordinator.subprocess, 'Popen',
                                                     side_effect=AssertionError('No worker during steering')))
            error, returned = None, None
            try:
                returned = coordinator.prepare_steering('test-prepare', 'down', Monitor())
            except RuntimeError as exc:
                error = str(exc)
            popen.assert_not_called()
        return dict(error=error, heading=returned, elapsed=clock[0]-100.,
                    outputs=output_rows, health=health_calls)

    def test_steering_preparation_continuously_outputs_only_zero_base_velocity(self):
        result = self.run_steering(ready_after=.20)
        self.assertIsNone(result['error'])
        self.assertAlmostEqual(result['heading'], math.pi)
        self.assertGreaterEqual(result['elapsed'], .50)
        rows = result['outputs']
        self.assertGreaterEqual(len(rows), 25)
        self.assertTrue(all(r['phase'] == 'preparing' and r['base_velocity'] == [0., 0., 0.] for r in rows))
        self.assertTrue(any(not stationary for _, stationary in result['health']))
        self.assertTrue(all(b['monotonic_s']-a['monotonic_s'] <= .020001
                            for a, b in zip(rows, rows[1:])))
        alignment = [r for r in rows if r['stage'] == 'steering_alignment']
        release = [r for r in rows if r['stage'] == 'steering_release']
        self.assertGreaterEqual(alignment[-1]['monotonic_s']-100., .20-1e-9)
        self.assertTrue(all(r['steering_prepare_heading'] == math.pi for r in alignment))
        self.assertTrue(all(r['steering_prepare_heading'] is None for r in release))
        self.assertGreaterEqual(result['elapsed']-(release[0]['monotonic_s']-100.), .30)
        # Each release frame needs a strict current stop proof; the same tick
        # also reads bounded wheel roll with health(stationary=False).
        strict_stamps = {stamp for stamp, stationary in result['health'] if stationary}
        self.assertTrue(all(row['monotonic_s'] in strict_stamps for row in release))

    def test_steering_waits_for_real_ready_instead_of_a_fixed_delay(self):
        result = self.run_steering(ready_after=3.)
        self.assertIsNone(result['error'])
        self.assertGreaterEqual(result['elapsed'], 3.30)
        self.assertLess(result['elapsed'], 3.35)
        release = next(r for r in result['outputs'] if r['stage'] == 'steering_release')
        self.assertGreaterEqual(release['monotonic_s']-100., 3.)

    def test_steering_stale_hardware_or_received_feedback_never_counts_ready(self):
        for options in ({'feedback_age': .151}, {'stale_received': True, 'ready_after': .20}):
            with self.subTest(options=options):
                result = self.run_steering(**options)
                self.assertEqual(result['error'], 'Steering actual alignment timeout')
                self.assertTrue(all(r['stage'] in ('steering_alignment','steering_settling') for r in result['outputs']))

    def test_steering_wrong_heading_cannot_start_motion(self):
        result = self.run_steering(ready_after=0., heading_offset=math.pi/2)
        self.assertEqual(result['error'], 'Steering actual alignment timeout')
        self.assertIsNone(result['heading'])

    def test_wheel_fault_aborts_alignment_without_a_retry(self):
        result = self.run_steering(fault_at=.10, ready_after=1.)
        self.assertEqual(result['error'], 'HUB_FAULT_582_00000001')
        self.assertLess(result['elapsed'], .13)
        self.assertTrue(all(r['stage'] == 'steering_alignment' for r in result['outputs']))

    def test_preparation_rolling_exact_limits_are_allowed(self):
        coordinator.validate_preparation_wheels(wheel_snapshot((1., -1., 1., -1.), .015))

    def test_preparation_speed_limit_checks_each_wheel_and_both_signs(self):
        for wheel in range(4):
            for rpm in (-1.00001, 1.00001):
                with self.subTest(wheel=wheel, rpm=rpm):
                    values = [0.]*4
                    values[wheel] = rpm
                    with self.assertRaises(RuntimeError):
                        coordinator.validate_preparation_wheels(wheel_snapshot(values, .001))

    def test_preparation_distance_limit_and_nonfinite_values_are_rejected(self):
        for distance in (.015001, float('nan'), float('inf'), -.001, True):
            with self.subTest(distance=distance):
                with self.assertRaises(RuntimeError):
                    coordinator.validate_preparation_wheels(wheel_snapshot(observed=distance))

    def test_preparation_requires_all_four_finite_numeric_wheels(self):
        good = wheel_snapshot()
        cases = [{}, {'hubs': {}}, copy.deepcopy(good), copy.deepcopy(good), copy.deepcopy(good)]
        del cases[2]['hubs']['rear']
        cases[3]['hubs']['front']['wheel_rpm_vendor_sign'] = [0.]
        del cases[4]['observed_wheel_travel_m']
        for value in (float('nan'), float('inf'), True, '0'):
            altered = copy.deepcopy(good)
            altered['hubs']['rear']['wheel_rpm_vendor_sign'][1] = value
            cases.append(altered)
        for case in cases:
            with self.subTest(snapshot=case), self.assertRaises(RuntimeError):
                coordinator.validate_preparation_wheels(case)

    def test_microrolling_waits_for_strict_stationary_before_release(self):
        result = self.run_steering(ready_after=.20, settles_at=1., rolling_rpm=.8, observed=.003)
        self.assertIsNone(result['error'])
        self.assertGreaterEqual(result['elapsed'], 1.30)
        release = next(r for r in result['outputs'] if r['stage'] == 'steering_release')
        self.assertGreaterEqual(release['monotonic_s']-100., 1.)

    def test_ready_but_never_stationary_times_out_without_release(self):
        result = self.run_steering(ready_after=.20, settles_at=100., rolling_rpm=.8, observed=.003)
        self.assertEqual(result['error'], 'Steering actual alignment timeout')
        self.assertTrue(all(r['stage'] in ('steering_alignment','steering_settling') for r in result['outputs']))

    def test_nonzero_sent_twist_is_rejected_even_with_stationary_feedback(self):
        for velocity in ((.01, 0., 0.), (0., .01, 0.), (0., 0., .01)):
            with self.subTest(velocity=velocity):
                result = self.run_steering(sent_twist=velocity)
                self.assertIsNotNone(result['error'])
                self.assertLess(result['elapsed'], .03)

    def test_over_limit_rolling_never_releases_alignment(self):
        for options in ({'rolling_rpm': 1.01}, {'observed': .01501}):
            with self.subTest(options=options):
                result = self.run_steering(**options)
                self.assertIsNotNone(result['error'])
                if 'observed' in options:
                    self.assertLess(result['elapsed'], .03)
                else:
                    self.assertGreaterEqual(result['elapsed'],11.)
                    self.assertLess(result['elapsed'],11.03)
                    self.assertTrue(all(r['steering_prepare_heading'] is None for r in result['outputs']))

    def test_alignment_timeout_is_bounded_and_keeps_zero_output(self):
        result = self.run_steering(ready_after=100.)
        self.assertEqual(result['error'], 'Steering actual alignment timeout')
        self.assertGreaterEqual(result['elapsed'], 11.)
        self.assertLess(result['elapsed'], 11.03)
        self.assertTrue(all(r['base_velocity'] == [0., 0., 0.] for r in result['outputs']))

    def test_f710_release_cancellation_aborts_without_reenabling_alignment(self):
        result = self.run_steering(ready_after=0., cancelled_at=.10)
        self.assertEqual(result['error'], 'F710 cancelled/disarmed/manual takeover')
        self.assertLess(result['elapsed'], .13)
        self.assertIsNone(result['outputs'][-1]['steering_prepare_heading'])
        self.assertTrue(all(r['base_velocity'] == [0., 0., 0.] for r in result['outputs']))

    def test_nonstationary_release_keeps_zero_until_original_total_deadline(self):
        result = self.run_steering(ready_after=0., moving_at=.10)
        self.assertEqual(result['error'], 'Steering actual alignment timeout')
        self.assertGreaterEqual(result['elapsed'],11.)
        self.assertLess(result['elapsed'],11.03)
        self.assertIsNone(result['outputs'][-1]['steering_prepare_heading'])

    def run_session(self, fail_recovery=False, observed_distance=.25, *, real_prepare=False,
                    ready_after=.20, alignment_cancel_at=None, alignment_settles_at=None,
                    state_read_advance=None, worker_complete_at=.08,
                    distance_reached_at=.08, missing_odometry=False,
                    odometry_change_read=None, distance_failure_at=None):
        events, processes = [], {}
        clock = [100.]
        alignment_started = [False]
        read_advanced = [False]
        odometry_reads = [0]
        original_read, original_write = ipc.read, ipc.write
        request = dict(request_id='unit-test-request', direction='up')

        class Monitor:
            error = None
            def open(self):
                return self
            def close(self):
                pass
            def __enter__(self):
                return self.open()
            def __exit__(self, *_):
                self.close()
            def poll(self):
                pass
            def snapshot(self):
                observed = observed_distance if processes else .001
                rolling = alignment_settles_at is not None and alignment_started[0] and clock[0]-100. < alignment_settles_at
                return wheel_snapshot((.8 if rolling else 0.,)*4, observed)
            def health(self, stationary=False):
                events.append(('health', stationary))
                if not stationary and not processes:
                    alignment_started[0] = True
                if (stationary and alignment_started[0] and alignment_settles_at is not None
                        and clock[0]-100. < alignment_settles_at):
                    raise coordinator.BaseMonitorError('NOT_STATIONARY_582')
                return self.snapshot()
            def reset_distance(self):
                pass

        def popen(argv, **_):
            part = argv[argv.index('--part')+1]
            path = Path(argv[argv.index('--folder')+1])
            process = processes[part] = Process(False)
            events.append(('spawn', part, clock[0]))
            original_write(path/f'{part}_state.json', ipc.stamped(phase='ready'))
            if part == 'arms':
                original_write(path/'arms_before.json', {'original_watchdogs': arm_result()['restored_watchdogs']})
            else:
                original_write(path/'hands_before.json', {'origins_raw': {}})
            return process

        def read(path):
            path = Path(path)
            if path.name in ('arms_state.json', 'hands_state.json'):
                part = path.name.split('_')[0]
                lease = original_read(path.parent/'lease.json')
                phase = lease['phase']
                if phase == 'finishing':
                    phase = 'finished'
                    process = processes[part]
                    process.done = True
                    result = arm_result() if part == 'arms' else {'freeze': {'confirmed': True}}
                    if fail_recovery and part == 'arms':
                        result = {'cleanup_error': 'simulated disable timeout'}
                    original_write(path.parent/f'{part}_result.json', result)
                elif phase == 'running':
                    if (part == 'arms' and state_read_advance is not None and not read_advanced[0]
                            and clock[0] >= lease['run_start']+state_read_advance[0]):
                        before_read = clock[0]-lease['run_start']
                        clock[0] = lease['run_start']+state_read_advance[1]
                        read_advanced[0] = True
                        events.append(('read_clock_advance', before_read, clock[0]-lease['run_start']))
                    phase = 'motion_complete' if clock[0] >= lease['run_start']+worker_complete_at else 'running'
                else:
                    phase = 'ready'
                return ipc.stamped(phase=phase)
            return original_read(path)

        def write(path, value):
            if Path(path).name == 'lease.json':
                events.append(('lease', value['phase'], value['continue']))
            original_write(path, value)

        def output(*args, **kwargs):
            events.append(('output', args[1], dict(kwargs)))

        def harmless_open(path, *args, **kwargs):
            if str(path).startswith('/tmp/svtrobo-'):
                return tempfile.TemporaryFile(mode='w+')
            return builtins.open(path, *args, **kwargs)

        def check_request(_):
            if alignment_cancel_at is not None and clock[0]-100. >= alignment_cancel_at:
                raise RuntimeError('F710 cancelled/disarmed/manual takeover')
            return {'sent_twist': [0., 0., 0.], 'steering_feedback': {
                'active': True, 'ready': clock[0]-100. >= ready_after, 'heading': 0.,
                'max_error': .04, 'feedback_age': .01, 'received_monotonic_s': clock[0], 'source_monotonic_s': clock[0]}}

        def read_odometry():
            if missing_odometry:
                raise OSError('Wheel odometry unavailable before start')
            odometry_reads[0] += 1
            record = distance_odometry(clock[0])
            if odometry_change_read is not None and odometry_reads[0] >= odometry_change_read:
                record['session_id'] = 'restarted-odometry'
            return record

        with ExitStack() as stack:
            stack.enter_context(patch.object(coordinator, 'read_distance_odometry', side_effect=read_odometry))
            stack.enter_context(patch.object(coordinator, 'check_distance_source', return_value=None))
            stack.enter_context(patch.object(coordinator, 'make_distance_controller', side_effect=lambda direction:
                                            DistanceFeedback(direction, events, distance_reached_at, distance_failure_at)))
            stack.enter_context(patch.object(coordinator, 'BaseMotionMonitor', Monitor))
            if not real_prepare:
                stack.enter_context(patch.object(coordinator, 'prepare_steering', return_value=0.))
            stack.enter_context(patch.object(coordinator, 'lock', return_value=None))
            stack.enter_context(patch.object(coordinator, 'open', harmless_open, create=True))
            stack.enter_context(patch.object(coordinator.fcntl, 'flock', return_value=None))
            stack.enter_context(patch.object(coordinator.subprocess, 'Popen', side_effect=popen))
            stack.enter_context(patch.object(coordinator, 'output', side_effect=output))
            stack.enter_context(patch.object(coordinator, 'duration', return_value=.08))
            stack.enter_context(patch.object(coordinator, 'sample', side_effect=lambda _, t:
                                            {'done': t >= .08, 'base_velocity': [0., 0., 0.]}))
            stack.enter_context(patch.object(ipc, 'check_request', side_effect=check_request))
            stack.enter_context(patch.object(ipc, 'read', side_effect=read))
            stack.enter_context(patch.object(ipc, 'write', side_effect=write))
            stack.enter_context(patch.object(coordinator.time, 'monotonic', side_effect=lambda: clock[0]))
            stack.enter_context(patch.object(coordinator.time, 'sleep', side_effect=lambda t: clock.__setitem__(0, clock[0]+max(t, .001))))
            stack.enter_context(patch.object(coordinator, 'recover_arm', side_effect=RuntimeError('simulated recovery failure')))
            result = coordinator.execute_request(request, self.folder)
        return result, events

    def test_workers_start_only_after_alignment_ready_and_zero_release_interval(self):
        result, events = self.run_session(real_prepare=True, ready_after=.20)
        self.assertTrue(result['completed'])
        spawns = [e for e in events if e[0] == 'spawn']
        self.assertEqual(len(spawns), 2)
        self.assertTrue(all(e[2]-100. >= .50 for e in spawns))
        first_spawn = next(i for i, e in enumerate(events) if e[0] == 'spawn')
        releases = [i for i, e in enumerate(events) if e[0] == 'output' and e[2].get('stage') == 'steering_release']
        self.assertTrue(releases)
        self.assertLess(max(releases), first_spawn)

    def test_microrolling_cannot_start_workers_before_stationary_and_release(self):
        result, events = self.run_session(real_prepare=True, ready_after=.20, alignment_settles_at=1.)
        self.assertTrue(result['completed'])
        spawns = [e for e in events if e[0] == 'spawn']
        self.assertEqual(len(spawns), 2)
        self.assertTrue(all(e[2]-100. >= 1.30 for e in spawns))

    def test_alignment_timeout_never_starts_limb_processes(self):
        result, events = self.run_session(real_prepare=True, ready_after=100.)
        self.assertFalse(result['completed'])
        self.assertEqual(result['error'], 'Steering actual alignment timeout')
        self.assertFalse(any(e[0] == 'spawn' for e in events))
        self.assertTrue(result['stop_confirmed'])

    def test_cancel_during_alignment_revokes_heading_before_cleanup_without_workers(self):
        result, events = self.run_session(real_prepare=True, ready_after=10., alignment_cancel_at=.10)
        self.assertFalse(result['completed'])
        self.assertIn('cancelled', result['error'])
        self.assertFalse(any(e[0] == 'spawn' for e in events))
        stopping = next(e for e in events if e[0] == 'output' and e[2].get('stage') == 'stopping')
        self.assertIsNone(stopping[2].get('steering_prepare_heading'))
        self.assertEqual(stopping[2].get('base_velocity', [0., 0., 0.]), [0., 0., 0.])

    def test_normal_finish_stops_base_before_releasing_limb_workers(self):
        result, events = self.run_session()
        self.assertTrue(result['completed'])
        self.assertTrue(result['stop_confirmed'])
        release = next(i for i, row in enumerate(events) if row[:2] == ('lease', 'finishing'))
        self.assertEqual(events[release-1], ('health', True))
        self.assertEqual(events[release-2][:2], ('output', 'running'))
        self.assertEqual(events[release-2][2]['stage'], 'waiting_for_stationary')
        self.assertEqual(events[-1][1], 'finished')
        outputs = [row for row in events if row[0] == 'output']
        first_running = next(i for i, row in enumerate(outputs) if row[1] == 'running')
        self.assertTrue(all(row[1] == 'running' for row in outputs[first_running:-1]))

    def test_completion_published_during_state_read_is_not_mistaken_for_premature(self):
        result, events = self.run_session(state_read_advance=(.05, .081))
        advance = next(row for row in events if row[0] == 'read_clock_advance')
        self.assertLess(advance[1], .08)
        self.assertGreater(advance[2], .08)
        self.assertTrue(result['completed'])
        self.assertTrue(result['stop_confirmed'])
        self.assertIsNone(result['error'])
        self.assertEqual(events[-1][1], 'finished')

    def test_genuinely_early_worker_completion_is_still_rejected(self):
        result, events = self.run_session(worker_complete_at=.04)
        self.assertFalse(result['completed'])
        self.assertEqual(result['error'], 'Premature worker completion')
        self.assertFalse(any(row[:2] == ('lease', 'finishing') for row in events))

    def test_state_read_crossing_action_deadline_cannot_hide_timeout(self):
        result, events = self.run_session(state_read_advance=(.05, 5.081))
        self.assertFalse(result['completed'])
        self.assertEqual(result['error'], 'Action exceeded fixed duration')
        self.assertFalse(any(row[:2] == ('lease', 'finishing') for row in events))

    def test_cleanup_failure_holds_nonterminal_guard_and_session_locks(self):
        result, events = self.run_session(fail_recovery=True)
        self.assertFalse(result['completed'])
        self.assertFalse(result['stop_confirmed'])
        self.assertTrue(result['fault_latched'])
        self.assertTrue(coordinator.FAULT_OWNERS)
        self.assertEqual(events[-1][1], 'preparing')
        self.assertFalse(events[-1][2]['stop_confirmed'])

    def test_completed_timer_cannot_pass_without_observed_base_travel(self):
        result, events = self.run_session(observed_distance=.0006)
        self.assertFalse(result['completed'])
        self.assertTrue(result['stop_confirmed'])
        self.assertIn('Base travel not observed', result['error'])
        self.assertEqual(events[-1][1], 'aborted')

    def test_completed_limbs_wait_for_distance_before_finishing(self):
        result, events = self.run_session(distance_reached_at=.30)
        self.assertTrue(result['completed'])
        waiting = [e for e in events if e[0] == 'output' and e[2].get('stage') == 'running'
                   and .08 < e[2].get('profile_t', 0.) < .30]
        self.assertTrue(waiting, 'Completed limbs must keep running lease while base has not arrived')
        self.assertTrue(all(e[1] == 'running' and e[2]['base_velocity'][0] > 0 for e in waiting))
        first_finish = next(e for e in events if e[0] == 'output' and e[2].get('stage') == 'finishing')
        self.assertGreaterEqual(first_finish[2]['profile_t'], .30)

    def test_early_distance_arrival_stays_zero_until_limbs_finish(self):
        result, events = self.run_session(distance_reached_at=.02)
        self.assertTrue(result['completed'])
        after_arrival = [e for e in events if e[0] == 'output' and e[2].get('profile_t', -1.) >= .02]
        self.assertTrue(after_arrival)
        self.assertTrue(all(e[2].get('base_velocity', [0., 0., 0.]) == [0., 0., 0.] for e in after_arrival))
        finish = next(e for e in after_arrival if e[2].get('stage') == 'finishing')
        self.assertGreaterEqual(finish[2]['profile_t'], .08)

    def test_missing_odometry_fails_before_steering_or_limb_start(self):
        result, events = self.run_session(missing_odometry=True, real_prepare=True)
        self.assertFalse(result['completed'])
        self.assertIn('odometry unavailable', result['error'])
        self.assertFalse(any(e[0] == 'spawn' for e in events))
        self.assertFalse(any(e[0] == 'output' and e[2].get('stage') == 'steering_alignment' for e in events))
        self.assertTrue(result['stop_confirmed'])

    def test_odometry_restart_during_preparation_fails_before_limb_start(self):
        result, events = self.run_session(odometry_change_read=2)
        self.assertFalse(result['completed'])
        self.assertIn('source changed during steering preparation', result['error'])
        self.assertFalse(any(e[0] == 'spawn' for e in events))

    def test_odometry_failure_does_not_fall_back_to_profile_velocity(self):
        result, events = self.run_session(distance_reached_at=.30, distance_failure_at=.10)
        self.assertFalse(result['completed'])
        self.assertEqual(result['error'], 'injected_odometry_loss')
        stop = next(i for i, e in enumerate(events) if e[0] == 'output' and e[2].get('stage') == 'stopping')
        self.assertTrue(all(e[2].get('base_velocity', [0., 0., 0.]) == [0., 0., 0.]
                            for e in events[stop:] if e[0] == 'output'))


if __name__ == '__main__':
    unittest.main()
