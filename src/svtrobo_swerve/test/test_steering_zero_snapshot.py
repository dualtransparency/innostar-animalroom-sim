"""Steering snapshot tests; all CAN sockets are fake, no robot access."""
import copy
import json
import math
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import steering_zero_snapshot as capture


class Clock:
    def __init__(self):
        self.now = 100.

    def mono(self):
        return self.now

    def wall(self):
        return 1_700_000_000_000_000_000 + round(self.now * 1e9)

    def sleep(self, duration):
        self.now += duration


def reply(motor, value, stamp, *, cid=None, parameter=capture.INDEX):
    cid = capture.EFF | (0x11 << 24) | (motor << 8) | capture.HOST if cid is None else cid
    frame = capture.FRAME.pack(cid, 8, struct.pack('<H2xf', parameter, value))
    ancillary = [(socket.SOL_SOCKET, capture.SO_TIMESTAMPNS,
                  capture.STAMP.pack(stamp // 1_000_000_000, stamp % 1_000_000_000))]
    return frame, ancillary, 0, ('can2',)


class FakeSocket:
    def __init__(self, clock, missing=False, drift=0.):
        self.clock, self.missing, self.drift = clock, missing, drift
        self.sent = []
        self.closed = False
        self.pending = None

    def setsockopt(self, *args):
        pass

    def bind(self, address):
        assert address == ('can2',)

    def settimeout(self, timeout):
        self.timeout = timeout

    def send(self, frame):
        cid, length, data = capture.FRAME.unpack(frame)
        motor = cid & 255
        assert frame == capture.read_request(motor), 'Only type 17 reads are permitted'
        assert length == 8 and (cid >> 24) & 31 == 0x11 and data == b'\x19\x70' + bytes(6)
        self.sent.append(frame)
        self.pending = motor
        return len(frame)

    def recvmsg(self, *args):
        if self.missing:
            self.clock.sleep(self.timeout)
            raise socket.timeout()
        self.clock.sleep(.001)
        value = {0x65: 6.1, 0x66: 1.94, 0x67: 3.72, 0x68: 5.78}[self.pending]
        value += self.drift * len(self.sent)
        return reply(self.pending, value, self.clock.wall())

    def close(self):
        self.closed = True


class SteeringSnapshotTests(unittest.TestCase):
    def setUp(self):
        guard = patch.object(socket, 'socket', side_effect=AssertionError('Hardware access forbidden'))
        guard.start()
        self.addCleanup(guard.stop)
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.params = Path(self.temp.name) / 'params.yaml'
        self.params.write_text('/**:\n  ros__parameters:\n    robot:\n'
            '      fl_motor_start_angle: 6.07\n      fr_motor_start_angle: 8.1967\n'
            '      rl_motor_start_angle: 3.7062\n      rr_motor_start_angle: 12.0477\n')
        self.clock = Clock()
        self.fake = FakeSocket(self.clock)
        self.checked = []

    def services(self):
        self.checked.append(True)
        return {name: dict(Id=name, LoadState='loaded', ActiveState='inactive', SubState='dead',
                           MainPID='0', ControlPID='0') for name in capture.SERVICES}

    def run_capture(self, pair='all', **overrides):
        kwargs = dict(pair=pair, duration_s=2., params_path=self.params,
                      socket_factory=lambda *args: self.fake, check_services=self.services,
                      boot_reader=lambda: 'boot-1', clock=self.clock.mono,
                      wall_clock_ns=self.clock.wall, sleep=self.clock.sleep)
        kwargs.update(overrides)
        return capture.capture(**kwargs)

    def test_capture_only_reads_and_preserves_configuration(self):
        before = self.params.read_bytes()
        result = self.run_capture()
        self.assertTrue(result['stable'])
        self.assertGreaterEqual(len(result['samples']), 20)
        self.assertEqual(len(self.checked), 2)
        self.assertTrue(self.fake.closed)
        self.assertEqual(before, self.params.read_bytes())
        self.assertFalse(result['calibration_applied'])
        self.assertFalse(result['operator_alignment_verified'])
        self.assertFalse(result['motor_disable_verified'])
        self.assertEqual(set(result['candidate_zeros_rad']), set(capture.MOTORS))
        self.assertAlmostEqual(result['candidate_zeros_rad']['fr_motor_start_angle'], 1.94+2*math.pi, places=6)
        json.dumps(result, allow_nan=False)

    def test_front_and_rear_only_request_selected_ids(self):
        for pair, ids in [('front', {0x65, 0x66}), ('rear', {0x67, 0x68})]:
            with self.subTest(pair=pair):
                self.fake = FakeSocket(self.clock)
                result = self.run_capture(pair)
                self.assertEqual({capture.FRAME.unpack(frame)[0] & 255 for frame in self.fake.sent}, ids)
                self.assertEqual(set(result['summary']), set(capture.PAIRS[pair]))

    def test_live_service_rejection_happens_before_device_open(self):
        factory = Mock(side_effect=AssertionError('Must not open'))
        check = Mock(side_effect=ValueError('Control service is not fully stopped'))
        with self.assertRaisesRegex(ValueError, 'not fully stopped'):
            self.run_capture(check_services=check, socket_factory=factory)
        factory.assert_not_called()

    def test_stopped_service_parser_rejects_missing_running_and_failed_units(self):
        rows = self.services()
        def run(**changes):
            changed = copy.deepcopy(rows)
            changed[capture.SERVICES[0]].update(changes)
            return Mock(return_value=subprocess.CompletedProcess([], 0,
                '\n\n'.join('\n'.join(k+'='+v for k,v in r.items()) for r in changed.values()), ''))
        self.assertEqual(set(capture.require_stopped_services(run())), set(capture.SERVICES))
        for changes in ({'ActiveState': 'active'}, {'ActiveState': 'failed'}, {'MainPID': '7'},
                        {'ControlPID': '7'}, {'SubState': 'stop-sigterm'}, {'LoadState': 'not-found'}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                capture.require_stopped_services(run(**changes))
        with self.assertRaises(ValueError):
            capture.require_stopped_services(Mock(return_value=subprocess.CompletedProcess([], 0, '', '')))

    def test_services_restarting_at_end_invalidates_candidate(self):
        check = Mock(side_effect=[self.services(), ValueError('Control service is not fully stopped')])
        with self.assertRaisesRegex(ValueError, 'not fully stopped'):
            self.run_capture(check_services=check)
        self.assertTrue(self.fake.closed)

    def test_timeout_closes_socket_and_never_retries_request(self):
        self.fake.missing = True
        with self.assertRaises(TimeoutError):
            self.run_capture()
        self.assertTrue(self.fake.closed)
        self.assertEqual(len(self.fake.sent), 1)

    def test_unstable_capture_has_no_applicable_zero_candidate(self):
        self.fake.drift = .001
        result = self.run_capture()
        self.assertFalse(result['stable'])
        self.assertEqual(result['candidate_zeros_rad'], {})
        self.assertGreater(result['summary']['fl_motor_start_angle']['span_rad'], .003)

    def test_boot_change_invalidates_capture_and_closes_socket(self):
        boot = Mock(side_effect=['boot-1', 'boot-1', 'boot-2'])
        with self.assertRaisesRegex(ValueError, 'Boot changed'):
            self.run_capture(boot_reader=boot)
        self.assertTrue(self.fake.closed)

    def test_source_parameter_change_invalidates_capture(self):
        def services():
            if len(self.checked) == 1:
                self.params.write_text(self.params.read_text()+'# changed\n')
            return self.services()
        with self.assertRaisesRegex(ValueError, 'params changed'):
            self.run_capture(check_services=services)

    def test_duration_limits_are_checked_before_socket_open(self):
        factory = Mock(side_effect=AssertionError('Must not open'))
        for duration in (0., 1.99, 5.01, True, math.nan, math.inf):
            with self.subTest(duration=duration), self.assertRaises(ValueError):
                self.run_capture(duration_s=duration, socket_factory=factory)
        factory.assert_not_called()

    def test_reply_rejects_wrong_type_motor_host_parameter_flags_and_nan(self):
        stamp = self.clock.wall()
        good = reply(0x65, 1., stamp)
        good_id = capture.FRAME.unpack(good[0])[0]
        bad = [reply(0x66, 1., stamp), reply(0x65, 1., stamp, parameter=0x7016),
               reply(0x65, 1., stamp, cid=good_id & ~capture.EFF),
               reply(0x65, 1., stamp, cid=good_id | capture.RTR),
               reply(0x65, 1., stamp, cid=good_id | capture.ERR),
               reply(0x65, 1., stamp, cid=(good_id & ~255) | 0xFE),
               reply(0x65, 1., stamp, cid=capture.EFF | (2 << 24) | (0x65 << 8) | 255),
               reply(0x65, math.nan, stamp), reply(0x65, math.inf, stamp)]
        for frame, anc, flags, _ in bad:
            with self.assertRaises(ValueError):
                capture.decode_reply(frame, anc, flags, 0x65, stamp-100, stamp+100)
        for flags in (socket.MSG_DONTROUTE, socket.MSG_TRUNC, socket.MSG_CTRUNC):
            with self.assertRaises(ValueError):
                capture.decode_reply(good[0], good[1], flags, 0x65, stamp-100, stamp+100)
        with self.assertRaises(ValueError):
            capture.decode_reply(good[0][:-1], good[1], 0, 0x65, stamp-100, stamp+100)

    def test_kernel_timestamp_must_be_from_the_current_request(self):
        stamp = self.clock.wall(); frame, anc, flags, _ = reply(0x65, 1., stamp)
        self.assertEqual(capture.decode_reply(frame, anc, flags, 0x65, stamp-100, stamp+100)['raw_angle_rad'], 1.)
        for start, end in ((stamp+1, stamp+100), (stamp-100, stamp-1)):
            with self.assertRaisesRegex(ValueError, 'request_window'):
                capture.decode_reply(frame, anc, flags, 0x65, start, end)
        for ancillary in ([], anc+anc):
            with self.assertRaisesRegex(ValueError, 'kernel_timestamp'):
                capture.decode_reply(frame, ancillary, flags, 0x65, stamp-100, stamp+100)

    def test_wrap_boundary_is_continuous_near_prior_zero(self):
        samples=[]
        for n in range(20):
            samples.append({'motors':{name:dict(raw_angle_rad=.0002 if n%2 else 2*math.pi-.0002,
                                               kernel_timestamp_ns=n+1) for name in capture.PAIRS['front']}})
        summary=capture.summarize_samples(samples,{name:2*math.pi for name in capture.PAIRS['front']},'front')
        for row in summary.values():
            self.assertTrue(row['stable'])
            self.assertAlmostEqual(row['mean_near_previous_zero_rad'],2*math.pi)
            self.assertAlmostEqual(row['span_rad'],.0004)

    def test_insufficient_or_duplicated_samples_are_not_stable_evidence(self):
        result=self.run_capture('front');samples=result['samples']
        references,_=capture.load_parameters(self.params)
        with self.assertRaisesRegex(ValueError,'20 complete'):
            capture.summarize_samples(samples[:19],references,'front')
        with self.assertRaisesRegex(ValueError,'Repeated or reversed'):
            capture.summarize_samples([samples[0]]*20,references,'front')

    def test_candidate_save_never_overwrites_config_or_previous_record(self):
        result=self.run_capture('front');output=Path(self.temp.name)/'front.json'
        before=self.params.read_bytes()
        capture.save_candidate(output,result,self.params)
        self.assertEqual(json.loads(output.read_text())['source_params_sha256'],result['source_params_sha256'])
        self.assertEqual(before,self.params.read_bytes())
        for dest in (output,self.params,Path(self.temp.name)/'bad.yaml'):
            with self.assertRaises(ValueError):
                capture.save_candidate(dest,result,self.params)
        self.assertNotIn(b'\r',output.read_bytes())


if __name__=='__main__':
    unittest.main()
