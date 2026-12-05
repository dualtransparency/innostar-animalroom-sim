"""Offline native-view contract sampling, no MuJoCo process/device/API."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from facility_execution import load_profile,make_lab_plan
from facility_execution_preview import LabExecutionRun,summary,save_plan,load_plan

class PreviewTests(unittest.TestCase):
    def test_preview_finishes_at_anchor_and_shows_native_semantic_gesture(self):
        plan=make_lab_plan(load_profile(),start_pose=[2.,3.,.4]);run=LabExecutionRun(plan)
        first=run.frame();initial=first['joints']['openarm_right_joint4'];largest=0.;kinds=set()
        for _ in range(10000):
            run.advance(.1);frame=run.frame();kinds.add(run.status()['operation_kind'])
            largest=max(largest,abs(frame['joints']['openarm_right_joint4']-initial))
            if run.state=='completed':break
        self.assertEqual(run.state,'completed');self.assertGreater(largest,math.radians(18.))
        for a,b in zip(run.frame()['base_pose']['xyz'][:2],[2.,3.]):self.assertAlmostEqual(a,b)
        self.assertTrue({'navigate','aim','gesture','dwell','capture'}<=kinds)
        self.assertEqual(len(run._capture_records),4)
        self.assertFalse(run.status()['measured_sensor_data']);self.assertEqual(run.capture_pending,[])

    def test_pause_and_obstacle_hold_preserve_operation_and_resume_after_clear(self):
        run=LabExecutionRun(make_lab_plan());run.advance(.1);before=run.elapsed_s
        run.pause();run.advance(1.);self.assertEqual(run.elapsed_s,before);run.resume()
        run.add_obstacle({'id':'pedestrian','x':.7,'y':0.,'radius_m':.18})
        run.advance(.1);self.assertEqual(run.state,'blocked');held=run.elapsed_s;op=run.status()['operation_id']
        run.advance(.1);self.assertEqual(run.elapsed_s,held)
        run.clear_obstacles()
        for _ in range(4):run.advance(.1)
        self.assertEqual(run.state,'blocked');self.assertEqual(run.elapsed_s,held)
        run.advance(.1);self.assertEqual(run.state,'running');self.assertGreater(run.elapsed_s,held)
        self.assertEqual(run.status()['operation_id'],op)
        run.stop();self.assertEqual(run.state,'stopped')

    def test_saved_plan_remains_proposal_and_roundtrips(self):
        plan=make_lab_plan();info=summary(plan);self.assertGreater(info['duration_s'],50.)
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'plan.json';save_plan(path,plan)
            self.assertEqual(load_plan(path),plan)
            run=LabExecutionRun(plan,result_dir=Path(td)/'results');run.stop()
            self.assertTrue(run.result_path.is_file());self.assertFalse(run.status()['physical_execution_available'])

if __name__=='__main__':unittest.main()
