"""Mocked ROS checks for the extended steering message; no hardware access."""
from array import array
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import test_f710_social as support


class SteeringVectorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.module = support.load_teleop()

    def setUp(self): support.CallbackTests.setUp(self)

    def status(self, values):
        with patch.object(self.module.time, 'monotonic', return_value=10.1):
            self.node._on_steering_prepare_status(SimpleNamespace(data=values))
        return self.node._steering_feedback

    def test_publish_legacy_independent_and_cancel_share_existing_publisher(self):
        publish = self.node._publish_steering_prepare
        publish(.3)
        self.assertEqual(self.node.steering_prepare_pub.messages[-1].data, [1., .3])
        publish(headings=(-.5, .5, .5, -.5))
        self.assertEqual(self.node.steering_prepare_pub.messages[-1].data, [2., -.5, .5, .5, -.5])
        publish()
        self.assertEqual(self.node.steering_prepare_pub.messages[-1].data, [0., 0.])
        self.assertEqual(len(self.node.steering_prepare_pub.messages), 3)
        self.assertEqual(len(self.node.cmd_vel_pub.messages), 0)

    def test_invalid_or_ambiguous_prepare_is_cancel(self):
        for values in ([0., 0., 0.], [0., 0., 0., 0., 0.], '0000',
                       [True, 0., 0., 0.], [0., math.nan, 0., 0.],
                       [0., 0., math.inf, 0.], [math.pi+.001, 0., 0., 0.]):
            with self.subTest(values=values):
                self.node._publish_steering_prepare(headings=values)
                self.assertEqual(self.node.steering_prepare_pub.messages[-1].data, [0., 0.])
        self.node._publish_steering_prepare(.2, headings=[0., 0., 0., 0.])
        self.assertEqual(self.node.steering_prepare_pub.messages[-1].data, [0., 0.])

    def test_legacy_six_fields_keep_existing_contract(self):
        observed = self.status(array('d', [1., 1., .5, .01, .04, 9.8]))
        self.assertEqual(observed, dict(active=True, ready=True, heading=.5,
            max_error=.01, feedback_age=.04, source_monotonic_s=9.8, received_monotonic_s=10.1))

    def test_common_extended_metadata_and_wrap_equivalence(self):
        observed = self.status([1., 1., .5, .01, .04, 9.8, 1., .5, .5, .5, .5])
        self.assertEqual(observed['mode'], 1)
        self.assertEqual(observed['target_headings'], [.5]*4)
        self.assertEqual(observed['source_monotonic_s'], 9.8)
        observed = self.status([1., 1., math.pi, .01, .04, 9.8, 1., -math.pi, math.pi, -math.pi, math.pi])
        self.assertIsNotNone(observed)

    def test_independent_metadata_preserves_targets_and_source_time(self):
        q = math.pi/4
        observed = self.status(array('d', [1., 1., 0., .01, .04, 9.8, 2., -q, q, q, -q]))
        self.assertEqual(observed['mode'], 2)
        self.assertEqual(observed['target_headings'], [-q, q, q, -q])
        self.assertEqual(observed['source_monotonic_s'], 9.8)
        self.assertEqual(observed['received_monotonic_s'], 10.1)
        self.assertTrue(observed['ready'])

    def test_invalid_extended_frame_clears_previous_feedback(self):
        valid = [1., 1., 0., .01, .04, 9.8, 2., -.5, .5, .5, -.5]
        for index, value in ((0, False), (1, 2.), (2, .1), (6, 0.), (6, 3.), (6, True),
                             (7, math.nan), (8, math.inf), (9, math.pi+.1), (10, True)):
            with self.subTest(index=index, value=value):
                self.assertIsNotNone(self.status(valid))
                broken = list(valid); broken[index] = value
                self.assertIsNone(self.status(broken))
        self.assertIsNone(self.status(valid[:-1]))
        self.assertIsNone(self.status(valid+[0.]))
        self.assertIsNone(self.status([1., 1., 0., .01, .04, 9.8, 1., 0., .1, 0., 0.]))


if __name__ == '__main__': unittest.main()
