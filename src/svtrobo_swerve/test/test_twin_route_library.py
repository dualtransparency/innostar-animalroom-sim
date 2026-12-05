"""Route persistence and explicit local re-anchoring; no robot interfaces."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from twin_route_library import (make_route_record, place_route_record, validate_route_record,
                                reference_pose, save_route, load_route, list_routes,
                                interrupted_route_record,load_interrupted_route)
from twin_dashboard import waypoint_proposal


def snapshot(x=0., y=0., yaw=0., valid=True):
    return {'base_pose': {'valid': valid, 'xyz': [x,y,0.],
            'quaternion_wxyz': [math.cos(yaw/2),0.,0.,math.sin(yaw/2)],
            'identity': {'session_id':'session','boot_id':'boot','calibration_id':'cal'}}}


class RouteLibraryTests(unittest.TestCase):
    def test_half_metre_speed_limit_round_trips_without_raising_legacy_low_request(self):
        for speed in (.5,.02):
            record=make_route_record('速度上限',[[1.,0.]],snapshot(),speed=speed)
            with tempfile.TemporaryDirectory() as folder:
                self.assertEqual(load_route(save_route(folder,record))['speed_m_s'],speed)
        with self.assertRaises(ValueError):make_route_record('过高',[[1.,0.]],snapshot(),speed=.5001)

    def checkpoint(self):
        snap=snapshot(1.,2.,math.pi/2)
        snap.update(boot_id='boot',captured_monotonic_ns=10_000_000_000)
        snap['base_pose']['source_stamp_ns']=9_900_000_000
        checkpoint=dict(schema_version=1,kind='interrupted_route',boot_id='boot',
            odometry_identity=dict(snap['base_pose']['identity']),next_segment_index=2,
            remaining_targets_xyyaw=[[1.,2.,0.],[1.,2.005,.2],[1.4,2.,.4],[1.4,2.,.5],[1.4,2.5,.5]],
            automatic_resume_allowed=False,stop_confirmed=True,requires_new_preview=True,
            upper_body_cue='gentle_wave',original_plan_hash='a'*64)
        return checkpoint,snap

    def test_checkpoint_preserves_absolute_targets_not_old_shape_relocation(self):
        checkpoint,snap=self.checkpoint();record=interrupted_route_record(checkpoint,snap)
        actual=place_route_record(record,snap)
        for a,b in zip(actual,[[1.4,2.],[1.4,2.5]]):self.assertLess(math.dist(a,b),1e-9)
        self.assertEqual(len(actual),2)
        self.assertEqual(record['upper_body_cue'],'gentle_wave')

    def test_checkpoint_requires_stop_and_same_boot_odometry(self):
        checkpoint,snap=self.checkpoint()
        for change in ({'stop_confirmed':False},{'automatic_resume_allowed':True},
                       {'requires_new_preview':False},{'boot_id':'old'},
                       {'odometry_identity':{'boot_id':'boot','session_id':'old','calibration_id':'cal'}}):
            with self.assertRaises(ValueError):interrupted_route_record(dict(checkpoint,**change),snap)

    def test_checkpoint_rejects_stale_current_pose(self):
        checkpoint,snap=self.checkpoint()
        for stamp in (None,8_000_000_000,10_100_000_000):
            snap['base_pose']['source_stamp_ns']=stamp
            with self.assertRaises(ValueError):interrupted_route_record(checkpoint,snap)

    def test_checkpoint_drops_repeated_turn_targets_and_already_arrived(self):
        checkpoint,snap=self.checkpoint()
        checkpoint['remaining_targets_xyyaw']=[[1.,2.,.5],[1.,2.,1.]]
        with self.assertRaises(ValueError):interrupted_route_record(checkpoint,snap)
        checkpoint['remaining_targets_xyyaw']=[[math.nan,2.,0.]]
        with self.assertRaises(ValueError):interrupted_route_record(checkpoint,snap)

    def test_checkpoint_file_is_imported_as_plain_template_only(self):
        checkpoint,snap=self.checkpoint()
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'interrupted_route.json';path.write_text(json.dumps(checkpoint))
            record=load_interrupted_route(path,snap)
            self.assertEqual(record['kind'],'local_route_template')
            self.assertNotIn('original_plan_hash',record)
            self.assertNotIn('automatic_resume_allowed',record)

    def test_shape_is_relative_to_body_heading_and_reanchors_at_current_pose(self):
        old=snapshot(10.,20.,math.pi/2)
        record=make_route_record('走廊',[ [10.,24.], [9.,24.] ],old)
        self.assertAlmostEqual(record['points_body_xy_m'][0][0],4.)
        self.assertAlmostEqual(record['points_body_xy_m'][1][1],1.)
        points=place_route_record(record,snapshot(-1.,-2.,math.pi))
        self.assertAlmostEqual(points[0][0],-5.);self.assertAlmostEqual(points[0][1],-2.)
        self.assertAlmostEqual(points[1][0],-5.);self.assertAlmostEqual(points[1][1],-3.)

    def test_round_trip_does_not_move_input_or_store_execution_lease(self):
        points=[[4.,0.],[4.,1.]];original=copy.deepcopy(points)
        record=make_route_record('路线',points,snapshot(),speed=.08,upper_body_cue='gentle_wave')
        self.assertEqual(points,original)
        self.assertEqual(place_route_record(record,snapshot()),points)
        self.assertEqual(record['upper_body_cue'],'gentle_wave')
        for key in ('session_id','boot_id','request_id','ticket_id','execute','reference_odom_identity'):
            self.assertNotIn(key,record)

    def test_old_three_metre_and_one_metre_limits_are_absent(self):
        record=make_route_record('长路线',[[4.,0.],[4.,3.],[0.,3.]],snapshot())
        self.assertEqual(len(record['points_body_xy_m']),3)

    def test_invalid_origin_is_never_replaced_by_cad_zero(self):
        for start in (None,{},snapshot(valid=False),{'base_pose':{'valid':True,'xyz':[0,0,0],'quaternion_wxyz':[0,0,0,0]}}):
            with self.assertRaises(ValueError):make_route_record('路线',[[1,0]],start)

    def test_invalid_and_unbounded_points_rejected(self):
        for points in ([],[[math.nan,0]],[[1e300,0]],[[0]],[[0,0]]*257):
            with self.assertRaises(ValueError):make_route_record('路线',points,snapshot())

    def test_import_cannot_smuggle_execution_fields(self):
        record=make_route_record('路线',[[1,0]],snapshot())
        for changed in (dict(record,execute=True),dict(record,schema_version=True),
                        dict(record,coordinate_frame='world'),dict(record,upper_body_cue='lift'),
                        dict(record,name='\n'),dict(record,speed_m_s=math.inf)):
            with self.assertRaises(ValueError):validate_route_record(changed)

    def test_atomic_named_save_and_directory_independent_display_name(self):
        with tempfile.TemporaryDirectory() as folder:
            record=make_route_record('../../走廊',[[1,0]],snapshot())
            path=save_route(folder,record)
            self.assertEqual(path.parent,Path(folder))
            self.assertEqual(load_route(path),record)
            record['points_body_xy_m']=[[2.,0.]]
            self.assertEqual(save_route(folder,record),path)
            self.assertEqual(load_route(path),record)
            self.assertEqual(list_routes(folder),[('../../走廊',path)])
            self.assertEqual(list(Path(folder).glob('*.tmp')),[])

    def test_oversize_or_corrupt_library_entries_cannot_load(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'bad.json';path.write_text('x'*131073)
            with self.assertRaises(ValueError):load_route(path)
            self.assertEqual(list_routes(folder),[])

    def test_waypoint_proposal_carries_current_identity_and_selected_cue(self):
        start=snapshot(10.,3.,.2)
        proposal=waypoint_proposal([[11.,3.]],start,upper_body_cue='gentle_wave')
        self.assertEqual(proposal['motion']['upper_body_cue'],'gentle_wave')
        self.assertEqual(proposal['motion']['reference_odom_identity'],start['base_pose']['identity'])
        self.assertAlmostEqual(proposal['motion']['reference_pose_xyyaw'][2],.2)


if __name__=='__main__':unittest.main()
