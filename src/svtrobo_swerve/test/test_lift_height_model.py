"""Measured scale/soft-limit reasoning only; no ROS or robot devices."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from lift_height_model import (validate_lift_calibration, load_lift_calibration,
                               calibration_status, height_from_turns, plan_lift_target)


def calibration(complete=False, reverse=False):
    points=[dict(motor_turns=53.03,height_m=0.,source='test fixture lower reference',evidence_path='evidence.json')]
    if complete:points.append(dict(motor_turns=43.03 if reverse else 63.03,height_m=.1,
        source='test fixture independent measured point',evidence_path='evidence.json'))
    return dict(schema_version=1,kind='lift_height_calibration',calibration_id='fixture',
        encoder_reference=dict(mode='boot_bound',boot_id='boot'), travel_limit_m=.26,
        soft_margin_m=.01,physical_verified=complete,points=points)


class LiftHeightTests(unittest.TestCase):
    def test_one_point_remembers_low_reference_but_never_invents_scale(self):
        document=calibration();status=calibration_status(document,'boot')
        self.assertFalse(status['height_calibrated']);self.assertIsNone(status['metres_per_motor_turn'])
        self.assertEqual(status['lower_reference']['motor_turns'],53.03)
        with self.assertRaisesRegex(ValueError,'second_measured_height_point_missing'):
            height_from_turns(53.03,document,boot_id='boot')
        with self.assertRaises(ValueError):plan_lift_target(53.03,.02,document,boot_id='boot')

    def test_two_point_signed_scale_and_boot_identity(self):
        for reverse,turns in ((False,58.03),(True,48.03)):
            cfg=calibration(True,reverse)
            self.assertAlmostEqual(height_from_turns(turns,cfg,boot_id='boot'),.05)
            self.assertFalse(calibration_status(cfg,'next-boot')['height_calibrated'])
            with self.assertRaisesRegex(ValueError,'boot_changed'):height_from_turns(turns,cfg,boot_id='next-boot')

    def test_soft_limits_and_small_steps_never_silently_clip(self):
        cfg=calibration(True);target=plan_lift_target(58.03,.02,cfg,boot_id='boot')
        self.assertAlmostEqual(target['target_motor_turns'],60.03)
        self.assertAlmostEqual(target['target_height_m'],.07)
        self.assertFalse(target['physical_execution_available'])
        for turns,delta in ((53.03,-.01),(77.03,.02),(58.03,.021),(58.03,float('nan'))):
            with self.assertRaises(ValueError):plan_lift_target(turns,delta,cfg,boot_id='boot')

    def test_bad_measurement_and_claimed_single_point_scale_rejected(self):
        cfg=calibration()
        with self.assertRaises(ValueError):validate_lift_calibration(dict(cfg,physical_verified=True))
        cfg=calibration(True)
        for key,value in (('motor_turns',53.03),('height_m',0.),('height_m',.27),('height_m',True),('source','')):
            item=copy.deepcopy(cfg);item['points'][1][key]=value
            with self.assertRaises(ValueError):validate_lift_calibration(item)
        for turns in (float('inf'),float('nan'),True,0.,100.):
            with self.assertRaises(ValueError):height_from_turns(turns,cfg,boot_id='boot')

    def test_missing_verification_keeps_two_point_hypothesis_unqualified(self):
        cfg=calibration(True);cfg['physical_verified']=False
        self.assertFalse(calibration_status(cfg,'boot')['height_calibrated'])
        with self.assertRaises(ValueError):plan_lift_target(58.03,.01,cfg,boot_id='boot')

    def test_load_requires_saved_nonempty_evidence_and_does_not_mutate(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);path=root/'lift.json';cfg=calibration();before=copy.deepcopy(cfg)
            path.write_text(json.dumps(cfg))
            with self.assertRaises(ValueError):load_lift_calibration(path,evidence_root=root)
            (root/'evidence.json').write_text('{"fixture":true}')
            loaded=load_lift_calibration(path,evidence_root=root)
            self.assertEqual(loaded,before);loaded['points'][0]['motor_turns']=0
            self.assertEqual(cfg,before)


if __name__=='__main__':unittest.main()
