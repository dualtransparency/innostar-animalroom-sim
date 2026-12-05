"""Pure range-based velocity limits: no files, devices or control requests."""
import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from route_speed_limit import route_speed_limit
from test_route_obstacle_guard import distance,odometry


class RouteSpeedLimitTests(unittest.TestCase):
    def segment(self,**changes):
        return dict(base_type='translate',dx_m=1.,dy_m=0.,speed_limit_m_s=.5,**changes)

    def test_unknown_travel_range_reduces_speed_without_pausing(self):
        status=route_speed_limit(self.segment(),odometry(10),{},'boot',10)
        self.assertEqual(status['speed_limit_m_s'],.1)
        self.assertEqual(status['unknown_travel_directions'],['front'])
        self.assertEqual(status['brake_required_directions'],[])

    def test_fresh_distant_observation_allows_requested_limit(self):
        status=route_speed_limit(self.segment(),odometry(10),distance(10,{'front':3.}),'boot',10)
        self.assertEqual(status['speed_limit_m_s'],.5)
        self.assertEqual(status['brake_required_directions'],[])

    def test_unverified_direction_cannot_authorize_high_speed(self):
        for verified in (False, None, 'true', 1):
            ranges=distance(10,{'front':3.})
            if verified is None:ranges.pop('direction_mapping_verified',None)
            else:ranges['direction_mapping_verified']=verified
            status=route_speed_limit(self.segment(),odometry(10),ranges,'boot',10)
            self.assertEqual(status['speed_limit_m_s'],.1)
            self.assertEqual(status['unknown_travel_directions'],['front'])

    def test_partial_side_sensor_failure_does_not_restrict_forward_clearance(self):
        ranges=distance(10,{'front':3.});ranges['sensors']['left']['valid']=False
        status=route_speed_limit(self.segment(),odometry(10),ranges,'boot',10)
        self.assertEqual(status['speed_limit_m_s'],.5)

    def test_valid_close_sample_requests_braking_before_five_samples(self):
        for speed,metres in ((0.,.34),(.5,1.)):
            odom=odometry(10);odom.update(vx_m_s=speed,vy_m_s=0.)
            status=route_speed_limit(self.segment(),odom,distance(10,{'front':metres}),'boot',10)
            self.assertEqual(status['brake_required_directions'],['front'])
            self.assertGreaterEqual(status['safe_release_m']['front'],.45)
            self.assertLess(status['speed_limit_m_s'],.5)

    def test_old_wrong_boot_invalid_and_malformed_distance_never_become_clear(self):
        valid=distance(10,{'front':3.})
        variants=[{},dict(valid,boot_id='old'),distance(9),dict(valid,sensors=[])]
        bad=copy.deepcopy(valid);bad['sensors']['front']['status_code']=2;variants.append(bad)
        for record in variants:
            status=route_speed_limit(self.segment(),odometry(10),record,'boot',10)
            self.assertEqual(status['speed_limit_m_s'],.1)
            self.assertEqual(status['brake_required_directions'],[])

    def test_diagonal_needs_both_travel_components_and_never_increases_request(self):
        segment=self.segment();segment.update(dx_m=1.,dy_m=-1.,speed_limit_m_s=.05)
        ranges=distance(10,{'front':3.,'right':3.});ranges['sensors']['right']['valid']=False
        status=route_speed_limit(segment,odometry(10),ranges,'boot',10)
        self.assertEqual(status['travel_directions'],['front','right'])
        self.assertEqual(status['speed_limit_m_s'],.05)

    def test_rotation_keeps_its_existing_independent_cap(self):
        segment={'base_type':'rotate','speed_limit_m_s':.05}
        status=route_speed_limit(segment,odometry(10),{},'boot',10)
        self.assertEqual(status['speed_limit_m_s'],.05)
        self.assertFalse(status['brake_required_directions'])


if __name__=='__main__':unittest.main()
