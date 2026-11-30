"""Exercise AUTO/MANUAL/PAUSE through the real wheel/physics control loop."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from contextlib import redirect_stdout
import io
import numpy as np
from sim import run_inspection as runner

class ScriptedControls:
    def __init__(self,*args,**kwargs):
        self.alive=True;self.camera_follow=True;self.frame=0;self.mode='auto'
    def set_joint_state(self,joints):pass
    def set_night(self,night):pass
    def poll_controls(self):
        self.frame+=1
        self.mode='manual' if 40<=self.frame<160 else 'auto'
        return dict(mode=self.mode,paused=60<=self.frame<70,
                    twist=(.1,0.) if self.mode=='manual' else (0.,0.),
                    joint_targets={'torso_lift':.7,'head_pan':1.,'head_tilt':.3},camera_follow=True)
    def close(self):self.alive=False

class ControlIntegrationTests(unittest.TestCase):
    def test_manual_joints_and_pause_then_auto_replan(self):
        snapshots=[];instances=[];original=runner.truth_pose
        def factory(*args,**kwargs):
            views=ScriptedControls();instances.append(views);return views
        def observe(model,data,body):
            if instances:
                snapshots.append((instances[0].frame,float(data.time),
                    float(data.qpos[model.joint('torso_lift').qposadr[0]]),
                    float(data.qpos[model.joint('head_pan').qposadr[0]])))
            return original(model,data,body)
        with tempfile.TemporaryDirectory(prefix='innostar-control-test-') as folder:
            with patch('sim.multimodal.MultiModalSensors',side_effect=factory),patch.object(runner,'truth_pose',side_effect=observe),redirect_stdout(io.StringIO()):
                code=runner.main(['--headless','--capture-evidence','--max-targets','1','--max-time','5','--output',folder])
            result=json.loads((Path(folder)/'inspection_results.json').read_text())
        self.assertEqual(code,2)  # intentionally stopped before a target completes
        self.assertEqual(result['targets_visited'],0)
        self.assertFalse(result['unexpected_contact_pairs'])
        self.assertFalse(result['robot_self_contact_pairs'])
        self.assertEqual(result['solver_warning_count'],0)
        a=np.asarray(snapshots)
        self.assertLess(np.ptp(a[(a[:,0]>=60)&(a[:,0]<70),1]),1e-10)
        manual=a[(a[:,0]>=150)&(a[:,0]<160)]
        self.assertGreater(manual[-1,2],.38)
        self.assertLess(manual[-1,2],.48)
        self.assertLess(abs(manual[-1,3]-1.),.04)
        self.assertLess(abs(a[-1,2]-manual[-1,2]),.02)  # AUTO preserves elevator height during travel
        self.assertLess(abs(a[-1,3]),.04)  # Pan restores the safe navigation pose

if __name__=='__main__':unittest.main()
