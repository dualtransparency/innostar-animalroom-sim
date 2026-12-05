"""Pure upper-body recovery evidence checks, with no files or robot transport."""
import copy
import math
from pathlib import Path
import socket
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import motion_upper_recovery as recovery

BOOT = 'offline-upper-proof'
NOW = 100.


def abort_evidence():
    identity = dict(session_id='session', request_id='execution', ticket_id='ticket',
                    plan_hash='hash', segment_index=1)
    baseline = {key: .01 for key in recovery.ARM_KEYS}
    baseline.update({'can0:1': .013923857480735435, 'can0:4': .086785687,
                     'can1:4': math.radians(15.8)})
    program = dict(reference=dict(boot_id=BOOT, native_arm_positions=dict(baseline)),
                   segments=[dict(arm_cue='left', elbow_delta_deg=25.),
                             dict(arm_cue='right', elbow_delta_deg=25.)])
    desired = dict(baseline, **{'can1:4': baseline['can1:4']+.30})
    states = {key: dict(position_rad=q, velocity_rad_s=0., reported_torque_Nm=0.,
                       mos_temperature_C=28., rotor_temperature_C=26.,
                       status_nibble=1, time=NOW-.02) for key, q in desired.items()}
    # Representative logged transient, embedded as numerical fixture only.
    states['can0:1'].update(position_rad=.01621271076523989,
                             velocity_rad_s=-.2527472527472554,
                             reported_torque_Nm=.0923076923)
    result = dict(identity, error='Speed: can0:1', abort_feedback=states)
    before = dict(baseline_rad=baseline)
    last = dict(identity, boot_id=BOOT, monotonic_s=NOW-.03, targets_rad=desired)
    return result, before, program, identity, last


def upper_snapshot(now, *, velocity=0., position=0., targets=None):
    targets = targets or {bus: [240]*6 for bus in recovery.SIDES}
    upper = dict(schema_version=1, kind='upper_body', boot_id=BOOT, online=True,
                 timestamp_source='host_receive', physical_mapping=dict(recovery.SIDES),
                 monotonic_ns=int(now*1e9), arms={}, hands={})
    for bus, side in recovery.SIDES.items():
        upper['arms'][side] = {str(joint): dict(valid=True, bus=bus,
            position_rad=position, velocity_rad_s=velocity, reported_torque_Nm=0.,
            mos_temperature_C=28., rotor_temperature_C=26., status_nibble=0,
            monotonic_ns=int(now*1e9)) for joint in range(1, 8)}
        upper['hands'][side] = dict(valid=True, bus=bus, can_id=recovery.HAND_IDS[bus],
            fields={field: dict(values=list(values), monotonic_ns=int(now*1e9))
                for field, values in [('position_raw', targets[bus]),
                                      ('temperature_raw', [28]*6), ('fault_raw', [0]*6)]})
    return upper


class NoHardwareTest(unittest.TestCase):
    def setUp(self):
        guard = patch.object(socket, 'socket', side_effect=AssertionError('No hardware in evidence tests'))
        guard.start();self.addCleanup(guard.stop)


class AbortClassificationTests(NoHardwareTest):
    def validate(self, evidence=None):
        result, before, program, identity, last = evidence or abort_evidence()
        return recovery.validate_speed_abort(result, before, program, identity, NOW, last)

    def test_bounded_logged_transients_are_classified_without_relaxing_worker_limit(self):
        for velocity in (-.2527472527472554, -.2087912087912116):
            evidence = abort_evidence()
            evidence[0]['abort_feedback']['can0:1']['velocity_rad_s'] = velocity
            self.assertEqual(self.validate(evidence), 'can0:1')

    def test_only_exact_isolated_speed_errors_qualify(self):
        for error in ('Torque: can0:1', 'Hold drift: can0:1', 'Speed: can0:8',
                      'Speed: can0:1 extra', 'Motion cancelled/manual takeover/not ready', None):
            with self.subTest(error=error):
                evidence = abort_evidence();evidence[0]['error'] = error
                with self.assertRaisesRegex(RuntimeError, 'isolated'):
                    self.validate(evidence)
        for velocity in (.20, .501, float('nan')):
            evidence = abort_evidence()
            evidence[0]['abort_feedback']['can0:1']['velocity_rad_s'] = velocity
            with self.assertRaises(RuntimeError):self.validate(evidence)

    def test_current_segment_defines_passive_elbows_even_if_another_segment_moves_them(self):
        for field, delta in [('position_rad', math.radians(2.1)), ('velocity_rad_s', .21)]:
            evidence = abort_evidence()
            evidence[0]['abort_feedback']['can0:4'][field] += delta
            with self.assertRaisesRegex(RuntimeError, 'hold drift|concurrent joint overspeed'):
                self.validate(evidence)
        evidence = abort_evidence()
        evidence[0]['abort_feedback']['can1:4']['velocity_rad_s'] = .45
        self.assertEqual(self.validate(evidence), 'can0:1')

    def test_second_uncommanded_joint_overspeed_or_drift_is_not_hidden(self):
        for field, value in [('velocity_rad_s', .3), ('position_rad', math.radians(3))]:
            evidence = abort_evidence();evidence[0]['abort_feedback']['can0:2'][field] = value
            with self.assertRaises(RuntimeError):self.validate(evidence)

    def test_native_limits_apply_to_passive_as_well_as_selected_program_elbows(self):
        for key in ('can0:4', 'can1:4'):
            with self.subTest(key=key):
                evidence = abort_evidence()
                evidence[1]['baseline_rad'][key] = .01
                evidence[2]['reference']['native_arm_positions'][key] = .01
                evidence[4]['targets_rad'][key] = .01
                evidence[0]['abort_feedback'][key]['position_rad'] = -1e-6
                with self.assertRaisesRegex(RuntimeError, 'native elbow limit'):
                    self.validate(evidence)
        evidence = abort_evidence()
        key = 'can0:4'
        evidence[1]['baseline_rad'][key] = -.006
        evidence[2]['reference']['native_arm_positions'][key] = -.006
        evidence[4]['targets_rad'][key] = -.006
        evidence[0]['abort_feedback'][key]['position_rad'] = -.006-(25/65535)*.5
        self.assertEqual(self.validate(evidence), 'can0:1')
        evidence[0]['abort_feedback'][key]['position_rad'] = -.006-(25/65535)*1.1
        with self.assertRaisesRegex(RuntimeError, 'native elbow limit'):self.validate(evidence)

    def test_selected_elbow_upper_bound_and_tracking_remain_hard(self):
        evidence = abort_evidence();key = 'can1:4'
        evidence[1]['baseline_rad'][key] = 2.4
        evidence[2]['reference']['native_arm_positions'][key] = 2.4
        evidence[4]['targets_rad'][key] = 2.43
        evidence[0]['abort_feedback'][key]['position_rad'] = 2.443462
        with self.assertRaisesRegex(RuntimeError, 'native elbow limit'):self.validate(evidence)
        evidence = abort_evidence()
        evidence[0]['abort_feedback'][key]['position_rad'] -= math.radians(5.1)
        with self.assertRaisesRegex(RuntimeError, 'tracking'):self.validate(evidence)

    def test_result_and_last_checked_state_are_bound_to_execution_and_segment(self):
        for slot in (0, 4):
            for key in ('session_id', 'request_id', 'ticket_id', 'plan_hash', 'segment_index'):
                with self.subTest(slot=slot, key=key):
                    evidence = abort_evidence();evidence[slot][key] = 'different'
                    with self.assertRaisesRegex(RuntimeError, 'identity'):
                        self.validate(evidence)
        for field, value in [('boot_id', 'old-boot'), ('monotonic_s', NOW-.251),
                             ('monotonic_s', NOW+.001), ('monotonic_s', float('nan'))]:
            evidence = abort_evidence();evidence[4][field] = value
            with self.assertRaisesRegex(RuntimeError, 'identity/freshness'):
                self.validate(evidence)

    def test_stale_faulted_hot_or_high_torque_abort_samples_never_qualify(self):
        for field, value in [('time', NOW-.251), ('time', NOW+.001),
                             ('status_nibble', 8), ('status_nibble', True),
                             ('mos_temperature_C', 50), ('rotor_temperature_C', 50),
                             ('reported_torque_Nm', 2.01), ('position_rad', float('inf'))]:
            with self.subTest(field=field, value=value):
                evidence = abort_evidence();evidence[0]['abort_feedback']['can0:2'][field] = value
                with self.assertRaises(RuntimeError):self.validate(evidence)
        evidence = abort_evidence();evidence[0]['cleanup_error'] = 'disable unconfirmed'
        with self.assertRaises(RuntimeError):self.validate(evidence)

    def test_missing_or_changed_reference_and_out_of_segment_targets_never_qualify(self):
        for mutation in ('missing_state', 'missing_target', 'nonfinite_target',
                         'changed_baseline', 'passive_target', 'active_target'):
            with self.subTest(mutation=mutation):
                evidence = abort_evidence()
                if mutation == 'missing_state':evidence[0]['abort_feedback'].pop('can0:7')
                elif mutation == 'missing_target':evidence[4]['targets_rad'].pop('can0:7')
                elif mutation == 'nonfinite_target':evidence[4]['targets_rad']['can0:7'] = math.nan
                elif mutation == 'changed_baseline':evidence[1]['baseline_rad']['can0:2'] += math.radians(2.1)
                elif mutation == 'passive_target':evidence[4]['targets_rad']['can0:4'] += .001
                else:evidence[4]['targets_rad']['can1:4'] += .5
                with self.assertRaises(RuntimeError):self.validate(evidence)


class FrozenHandEvidenceTests(NoHardwareTest):
    def fixture(self):
        identity = abort_evidence()[3]
        targets = {bus: [240]*6 for bus in recovery.SIDES}
        results = dict(arms=dict(identity), hands=dict(identity, no_write=False,
            error='Operator/process stop', freeze=dict(confirmed=True, targets=targets)))
        return results, dict(origins_raw=copy.deepcopy(targets)), identity

    def test_confirmed_freeze_is_copied_and_no_write_uses_recorded_origins(self):
        results, before, identity = self.fixture()
        value = recovery.stopped_worker_targets(results, before, identity, {'arms', 'hands'})
        self.assertEqual(value, before['origins_raw'])
        value['can0'][0] = 0
        self.assertEqual(results['hands']['freeze']['targets']['can0'][0], 240)
        results['hands'].update(no_write=True, freeze={})
        self.assertEqual(recovery.stopped_worker_targets(results, before, identity, {'arms', 'hands'}),
                         before['origins_raw'])
        self.assertEqual(recovery.stopped_worker_targets(results, before, identity, {'arms'}), {})

    def test_hand_fault_wrong_identity_cleanup_failure_or_missing_freeze_refuses_continuation(self):
        for mutation in ('wrong_result', 'cleanup', 'hand_fault', 'unconfirmed',
                         'missing_bus', 'float_target', 'oversized_target', 'missing_origin'):
            with self.subTest(mutation=mutation):
                results, before, identity = self.fixture();hand = results['hands']
                if mutation == 'wrong_result':hand['request_id'] = 'other'
                elif mutation == 'cleanup':hand['cleanup_error'] = 'freeze failed'
                elif mutation == 'hand_fault':hand['error'] = 'Hand tracking error'
                elif mutation == 'unconfirmed':hand['freeze']['confirmed'] = False
                elif mutation == 'missing_bus':hand['freeze']['targets'].pop('can1')
                elif mutation == 'float_target':hand['freeze']['targets']['can0'][0] = 240.
                elif mutation == 'oversized_target':hand['freeze']['targets']['can0'][0] = 256
                else:hand['no_write'] = True;before.clear()
                with self.assertRaises(RuntimeError):
                    recovery.stopped_worker_targets(results, before, identity, {'arms', 'hands'})


class StoppedProofTests(NoHardwareTest):
    def proof(self):
        return recovery.UpperStoppedProof(BOOT, NOW, {bus: [240]*6 for bus in recovery.SIDES})

    def observe(self, proof, offset, *, wheels=True, **fields):
        return proof.observe(upper_snapshot(NOW+offset, **fields), NOW+offset, wheels_stopped=wheels)

    def ready(self):
        proof = self.proof()
        for offset in (.1, .2, .3, .4, .5, .6, .7):self.observe(proof, offset)
        self.assertTrue(proof.ready)
        return proof

    def test_only_post_release_direct_disabled_feedback_can_start_stop_proof(self):
        proof = self.proof()
        with self.assertRaises(recovery.UpperProofPending):self.observe(proof, 0.)
        for key, value in [('boot_id', 'old'), ('paused_for_controller', True),
                           ('online', False), ('timestamp_source', 'controller')]:
            upper = upper_snapshot(NOW+.1);upper[key] = value
            with self.assertRaises(recovery.UpperProofPending):
                proof.observe(upper, NOW+.1, wheels_stopped=True)
        upper = upper_snapshot(NOW+.1);upper['arms']['left']['1']['status_nibble'] = 1
        with self.assertRaisesRegex(RuntimeError, 'not disabled'):
            proof.observe(upper, NOW+.1, wheels_stopped=True)

    def test_disabled_but_moving_arms_or_moving_wheels_cannot_confirm_stop(self):
        proof = self.proof()
        for offset in (.1, .2, .3, .4, .5, .6, .7):
            self.assertFalse(self.observe(proof, offset, velocity=.051))
        self.assertFalse(proof.ready);self.assertIsNone(proof.since)
        for offset in (.8, .9, 1., 1.1, 1.2, 1.3, 1.4):
            self.assertFalse(self.observe(proof, offset, wheels=False))
        self.assertFalse(proof.ready)

    def test_initial_torque_settling_restarts_full_unchanged_stop_interval(self):
        proof = self.proof()
        self.assertFalse(self.observe(proof, .1))
        self.assertFalse(self.observe(proof, .2))
        sample = upper_snapshot(NOW+.3)
        sample['arms']['left']['4']['reported_torque_Nm'] = .61
        sample['arms']['right']['4']['reported_torque_Nm'] = -.72
        with self.assertRaisesRegex(recovery.UpperProofPending, 'can0:4,can1:4'):
            proof.observe(sample, NOW+.3, wheels_stopped=True)
        self.assertFalse(proof.ready);self.assertIsNone(proof.since);self.assertIsNone(proof.arm_origin)
        for offset in (.4, .5, .6, .7, .8):
            sample = upper_snapshot(NOW+offset)
            sample['arms']['left']['4']['reported_torque_Nm'] = .60
            self.assertFalse(proof.observe(sample, NOW+offset, wheels_stopped=True))
        self.assertTrue(self.observe(proof, .91))

    def test_initial_high_torque_does_not_hide_later_joint_or_hand_hardware_faults(self):
        for fault in ('status', 'temperature', 'hand_fault', 'hand_temperature'):
            with self.subTest(fault=fault):
                proof = self.proof();sample = upper_snapshot(NOW+.1)
                sample['arms']['left']['1']['reported_torque_Nm'] = 1.2
                if fault == 'status':sample['arms']['right']['7']['status_nibble'] = 8
                elif fault == 'temperature':sample['arms']['right']['7']['mos_temperature_C'] = 50
                else:
                    field = 'fault_raw' if fault == 'hand_fault' else 'temperature_raw'
                    sample['hands']['right']['fields'][field]['values'][0] = 1 if fault == 'hand_fault' else 45
                with self.assertRaisesRegex(RuntimeError, 'not disabled|overtemperature|hardware health') as caught:
                    proof.observe(sample, NOW+.1, wheels_stopped=True)
                self.assertNotIsInstance(caught.exception, recovery.UpperProofPending)

    def test_high_torque_after_ready_still_fails_immediately(self):
        proof = self.ready();sample = upper_snapshot(NOW+.8)
        sample['arms']['left']['4']['reported_torque_Nm'] = .600001
        with self.assertRaisesRegex(RuntimeError, 'disabled arm torque can0:4') as caught:
            proof.observe(sample, NOW+.8, wheels_stopped=False)
        self.assertNotIsInstance(caught.exception, recovery.UpperProofPending)

    def test_continuous_half_second_fresh_samples_required_and_gap_restarts_proof(self):
        proof = self.proof()
        self.assertFalse(self.observe(proof, .1))
        self.assertFalse(self.observe(proof, .7), 'two isolated snapshots do not prove continuous stop')
        for offset in (.8, .9, 1., 1.1):self.assertFalse(self.observe(proof, offset))
        self.assertTrue(self.observe(proof, 1.21))

    def test_repeated_old_samples_and_missing_sample_reset_initial_stability(self):
        proof = self.proof();sample = upper_snapshot(NOW+.1)
        for offset in (.1, .2, .3):
            self.assertFalse(proof.observe(sample, NOW+offset, wheels_stopped=True))
        with self.assertRaises(recovery.UpperProofPending):
            proof.observe(sample, NOW+.4, wheels_stopped=True)
        self.assertFalse(proof.ready);self.assertIsNone(proof.since)
        self.assertFalse(self.observe(proof, .5))
        with self.assertRaises(recovery.UpperProofPending):
            proof.observe({}, NOW+.6, wheels_stopped=True)
        self.assertFalse(self.observe(proof, .7));self.assertFalse(self.observe(proof, .8))

    def test_resume_keeps_point_two_speed_and_two_degree_envelope(self):
        proof = self.ready()
        self.assertTrue(self.observe(proof, .8, wheels=False, velocity=.20, position=math.radians(1.99)))
        for field, value in [('velocity_rad_s', .201), ('position_rad', math.radians(2.01))]:
            proof = self.ready();sample = upper_snapshot(NOW+.8)
            sample['arms']['left']['1'][field] = value
            with self.assertRaisesRegex(RuntimeError, 'started moving|stopped envelope'):
                proof.observe(sample, NOW+.8, wheels_stopped=False)

    def test_post_resume_missing_or_stale_samples_or_observation_gap_are_immediate_failures(self):
        for mutation in ('missing', 'old_header', 'old_arm', 'old_hand', 'gap', 'clock_reverse'):
            with self.subTest(mutation=mutation):
                proof = self.ready();sample = upper_snapshot(NOW+.8);now = NOW+.8
                if mutation == 'missing':sample = {}
                elif mutation == 'old_header':sample['monotonic_ns'] = int((NOW+.4)*1e9)
                elif mutation == 'old_arm':sample['arms']['left']['1']['monotonic_ns'] = int((NOW+.4)*1e9)
                elif mutation == 'old_hand':sample['hands']['right']['fields']['position_raw']['monotonic_ns'] = int((NOW+.4)*1e9)
                elif mutation == 'gap':now = NOW+1.1;sample = upper_snapshot(now)
                else:now = NOW+.6;sample = upper_snapshot(now)
                with self.assertRaises(RuntimeError) as caught:
                    proof.observe(sample, now, wheels_stopped=False)
                self.assertNotIsInstance(caught.exception, recovery.UpperProofPending)

    def test_hand_position_health_and_post_release_field_identity_remain_checked(self):
        for mutation in ('position', 'temperature', 'fault', 'wrong_id', 'old_health', 'pre_release'):
            with self.subTest(mutation=mutation):
                proof = self.ready();sample = upper_snapshot(NOW+.8)
                hand = sample['hands']['left']
                if mutation == 'position':hand['fields']['position_raw']['values'][2] = 243
                elif mutation == 'temperature':hand['fields']['temperature_raw']['values'][2] = 45
                elif mutation == 'fault':hand['fields']['fault_raw']['values'][2] = 1
                elif mutation == 'wrong_id':hand['can_id'] = 0x27
                elif mutation == 'old_health':hand['fields']['temperature_raw']['monotonic_ns'] = int((NOW-1)*1e9)
                else:hand['fields']['fault_raw']['monotonic_ns'] = int(NOW*1e9)
                with self.assertRaises(RuntimeError):proof.observe(sample, NOW+.8, wheels_stopped=False)


if __name__ == '__main__':unittest.main()
