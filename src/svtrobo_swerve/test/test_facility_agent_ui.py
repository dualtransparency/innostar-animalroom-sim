"""Offline Facility agent UI/child-process tests; no model API or robot access."""
import copy
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))
from PySide6.QtCore import QThread, Signal
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication, QWidget
from animalroom_agent_ui import AgentWorker, FacilityAgentController


PLAN = {'kind': 'dengo_inspection_mission', 'source': 'simulation',
        'hardware_execution_eligible': False, 'plan_hash': 'test-plan', 'target': {'id': 'A'}}
RESULT = dict(status='planned', source='local', reason='A known target was selected',
              plan=PLAN, metrics={'model_requests': 0}, decision={'target_ids': ['A']})


class FakeWorker(QThread):
    result = Signal(object)
    failed = Signal(str)

    def __init__(self, request, parent=None):
        super().__init__(parent)
        self.request = copy.deepcopy(request)
        self.release = threading.Event()
        self.cancelled = False
        self.answer = copy.deepcopy(RESULT)

    def cancel(self):
        self.cancelled = True
        self.release.set()

    def run(self):
        self.release.wait(2.)
        # Deliberately deliver a late success after cancellation: caller must
        # reject it using request generation, not merely rely on worker exit.
        self.result.emit(self.answer)


class FakeOutcomeWorker(FakeWorker):
    def __init__(self, request, parent=None, *, timeout_s=4.):
        super().__init__(request, parent)
        self.answer = dict(status='recorded', source='local')
        self.release.set()


class AgentUiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def wait(self, predicate, maximum=3.):
        deadline = time.monotonic()+maximum
        while not predicate() and time.monotonic()<deadline:
            self.app.processEvents()
            time.sleep(.005)
        self.assertTrue(predicate())
        self.app.processEvents()

    def workspace(self):
        frame = {'joints': {}, 'base_pose': {'xyz': [1., 2., 0.], 'quaternion_wxyz': [1., 0., 0., 0.]}}
        window = QWidget()
        w = NS(window=window, active=True, busy=False, scenario='dog', run=None,
               previewing=False, plan=None, execution_frame=frame,
               execution_doors={}, obstacles=[], measured_snapshot={}, last_image=None,
               pose=NS(frame=lambda:copy.deepcopy(frame)), last_render=0.)
        w.panel = NS(queued_target_ids=lambda:[], selected_target_id=lambda:'A')
        w.calls = []
        w.stop = lambda:w.calls.append('stop_simulation')
        def planned(plan):
            w.calls.append('load_plan');w.plan=copy.deepcopy(plan);w.run=None
        w._planned = planned
        w._job = lambda function,callback:callback(function())
        self.addCleanup(window.close)
        return w

    def controller(self, w):
        requests = []
        outcomes = []
        def factory(request, parent):
            requests.append(copy.deepcopy(request))
            return FakeWorker(request, parent)
        def outcome_factory(request, parent, **kwargs):
            outcomes.append(copy.deepcopy(request))
            return FakeOutcomeWorker(request, parent, **kwargs)
        controller = FacilityAgentController(w, worker_factory=factory,
                    outcome_factory=outcome_factory, plan_validator=lambda plan:plan,
                    clock=lambda:self.now)
        controller.test_outcomes = outcomes
        self.now = 100.
        controller.panel.intent.setPlainText('Inspect cage A')
        self.addCleanup(controller.panel.close)
        self.addCleanup(controller.close)
        return controller, requests

    def test_no_startup_request_and_explicit_locally_validated_load(self):
        w = self.workspace();c, requests = self.controller(w)
        self.assertTrue(c.panel.cloud.isChecked())
        self.assertEqual(requests, [])
        c.request()
        self.assertFalse(w.busy)
        self.assertEqual(w.calls, [])
        self.assertNotIn('images', requests[0])
        c.job.release.set();self.wait(lambda:c.job is None)
        self.assertEqual(w.calls, [])
        self.assertTrue(c.panel.load_button.isEnabled())
        c.panel.load_button.click()
        self.assertEqual(w.calls, ['stop_simulation', 'load_plan'])
        self.assertFalse(c.panel.load_button.isEnabled())
        self.assertNotIn('run', w.calls)

    def test_late_origin_change_and_cancel_reject_result(self):
        w=self.workspace();c,_=self.controller(w)
        c.request();w.execution_frame['base_pose']['xyz'][0]+=.02
        c.job.release.set();self.wait(lambda:c.job is None)
        self.assertIsNone(c.proposal)
        self.assertIn('discarded', c.panel.status.text())
        c.request();c.cancel();self.wait(lambda:c.job is None)
        self.assertIsNone(c.proposal)
        self.assertEqual(w.calls, [])

    def test_context_changes_revoke_load_and_running_task_is_unchanged(self):
        w=self.workspace();c,_=self.controller(w)
        c.request();c.job.release.set();self.wait(lambda:c.job is None)
        w.obstacles=[{'id':'new','x':2.,'y':2.,'radius_m':.2}]
        c.load_proposal();self.assertIsNone(c.proposal);self.assertEqual(w.calls, [])
        w.run=NS(run_id='sim-one', status=lambda:{'state':'running','target_id':'A'})
        c.request();c.job.release.set();self.wait(lambda:c.job is None)
        self.assertFalse(c.panel.load_button.isEnabled())
        c.load_proposal();self.assertEqual(w.calls, [])

    def test_execution_profile_and_alignment_change_discard_late_agent_result(self):
        from facility_execution import load_profile
        w=self.workspace();profile=load_profile('lab')
        w.execution_assist=NS(profile=lambda:profile,reference_pose=lambda:[0.,0.,0.],
                              alignment={'alignment_hash':'a'*64})
        c,requests=self.controller(w);c.request()
        self.assertEqual(requests[-1]['context']['execution_environment']['profile']['profile_id'],'lab')
        w.execution_assist.alignment={'alignment_hash':'b'*64}
        c.job.release.set();self.wait(lambda:c.job is None)
        self.assertIsNone(c.proposal);self.assertIn('discarded',c.panel.status.text())

    def test_lab_remaining_targets_use_completed_ids_not_operation_index(self):
        from facility_execution import load_profile
        w=self.workspace();w.scenario='lab'
        w.execution_assist=NS(profile=lambda:load_profile('lab'),reference_pose=lambda:[0.,0.,0.],alignment=None)
        w.run=NS(run_id='lab',status=lambda:{'state':'running','current_index':12,'completed_target_ids':['LAB-1']},
                 plan={'kind':'dengo_lab_mission','target_ids':['LAB-1','LAB-2','LAB-RETURN']})
        c,_=self.controller(w)
        self.assertEqual(c._request_context()['remaining_target_ids'],['LAB-2','LAB-RETURN'])

    def test_blocked_assistance_arms_on_goal_and_deduplicates(self):
        w=self.workspace();c,requests=self.controller(w)
        status={'state':'blocked','current_target_id':'A','obstacle_revision':1,
                'blocked_reason':'No route after local attempts','replan_count':2}
        w.run=NS(run_id='sim-one',status=lambda:dict(status))
        c.observe(status);self.assertEqual(requests, [])
        c.request();c.job.release.set();self.wait(lambda:c.job is None)
        c.observe(status);self.assertEqual(len(requests),2)
        self.assertEqual(requests[-1]['event'],'local_blocked')
        c.job.release.set();self.wait(lambda:c.job is None)
        self.now+=40
        for _ in range(30):c.observe(status)
        self.assertEqual(len(requests),2)
        status['obstacle_revision']=2;c.observe(status)
        self.assertEqual(len(requests),3)
        c.job.release.set();self.wait(lambda:c.job is None)
        c.panel.cloud.setChecked(False);status['obstacle_revision']=3;self.now+=40;c.observe(status)
        self.assertEqual(len(requests),3)

    def test_explicit_visual_intent_only_attaches_bounded_simulation_image(self):
        w=self.workspace();c,requests=self.controller(w)
        image=QImage(960,540,QImage.Format.Format_RGB888);image.fill(0xABCDEF)
        w.last_image=image;w.last_render=time.monotonic()
        c.request();c.job.release.set();self.wait(lambda:c.job is None)
        self.assertNotIn('images',requests[-1])
        c.request(intent='Review this scene view image')
        images=requests[-1]['images'];self.assertEqual(len(images),1)
        self.assertEqual(images[0]['source'],'simulation_capture')
        self.assertEqual(images[0]['mime_type'],'image/jpeg')
        self.assertLess(len(json.dumps(requests[-1]).encode()),128*1024)
        c.job.release.set();self.wait(lambda:c.job is None)

    def test_intent_limit_and_all_remaining_patrol_targets(self):
        w=self.workspace();c,requests=self.controller(w)
        c.request(intent='x'*1201)
        self.assertEqual(requests,[])
        self.assertIn('1200',c.panel.status.text())
        status={'state':'blocked','current_target_id':'B','current_index':1}
        w.run=NS(run_id='patrol-one', status=lambda:dict(status),
                 plan={'kind':'dengo_patrol_mission','target_ids':['A','B','C','D']})
        context=c._request_context()
        self.assertEqual(context['remaining_target_ids'],['B','C','D'])
        self.assertEqual(context['mission']['remaining_target_ids'],['B','C','D'])
        self.assertEqual(context['mission']['run_id'],'patrol-one')

    def test_memory_outcomes_are_bound_to_loaded_plan_and_exact_run(self):
        w=self.workspace();c,_=self.controller(w)
        c.request();c.job.answer['task_id']='a'*32
        c.job.release.set();self.wait(lambda:c.job is None)
        self.assertEqual(c.test_outcomes,[])
        c.load_proposal();self.wait(lambda:c.outcome_job is None)
        self.assertEqual(c.test_outcomes[-1]['state'],'planned')
        status={'state':'running'}
        run=NS(run_id='preview-one',plan=copy.deepcopy(PLAN),status=lambda:dict(status))
        w.run=run;c.run_started(run,PLAN,True)
        self.wait(lambda:c.outcome_job is None)
        self.assertNotIn('simulation_completed',[r['state'] for r in c.test_outcomes])
        # Same plan in a different run must not consume the active evidence.
        w.run=NS(run_id='other',plan=copy.deepcopy(PLAN),status=lambda:dict(status))
        c.observe({'state':'completed'})
        self.assertNotIn('previewed',[r['state'] for r in c.test_outcomes])
        w.run=run;status['state']='completed';c.observe(dict(status))
        self.wait(lambda:c.outcome_job is None)
        self.assertEqual(c.test_outcomes[-1]['state'],'previewed')
        status['state']='running';run.run_id='simulation-one';c.run_started(run,PLAN,False)
        self.wait(lambda:c.outcome_job is None)
        self.assertEqual(c.test_outcomes[-1]['state'],'simulated')
        status.update(state='completed',pending_captures=1);c.observe(dict(status))
        self.assertEqual(c.test_outcomes[-1]['state'],'simulated')
        status['pending_captures']=0;c.run_stopped()
        self.wait(lambda:c.outcome_job is None)
        self.assertEqual(c.test_outcomes[-1]['state'],'simulation_completed')
        self.assertTrue(all(r['task_id']=='a'*32 and r['operation']=='record_outcome'
                            for r in c.test_outcomes))
        self.assertEqual(w.calls,['stop_simulation','load_plan'])

    def test_memory_cancellation_failure_and_bounded_serial_queue(self):
        w=self.workspace();c,requests=self.controller(w)
        c.loaded_task={'task_id':'b'*32,'plan_hash':PLAN['plan_hash'],'scenario':'dog'}
        status={'state':'running'}
        run=NS(run_id='simulation-two',plan=copy.deepcopy(PLAN),status=lambda:dict(status))
        w.run=run
        c.run_started(run,dict(PLAN,plan_hash='unrelated'),False)
        self.assertEqual(c.test_outcomes,[])
        c.run_started(run,PLAN,False);self.wait(lambda:c.outcome_job is None)
        c.run_failed('offline renderer failure');self.wait(lambda:c.outcome_job is None)
        self.assertEqual(c.test_outcomes[-1]['state'],'failed')
        status['state']='stopped';c.run_stopped();self.wait(lambda:c.outcome_job is None)
        self.assertEqual(c.test_outcomes[-1]['state'],'cancelled')
        c.request();self.assertEqual(len(requests),1)
        count=len(c.test_outcomes)
        for i in range(20):c._record_outcome(f'{i:032x}','previewed','A bounded local record')
        self.assertEqual(len(c.test_outcomes),count)
        self.assertEqual(len(c.outcome_queue),16)
        c._record_outcome(f'{19:032x}','simulation_completed','Latest state of same task')
        self.assertEqual(len(c.outcome_queue),16)
        self.assertEqual(c.outcome_queue[-1]['state'],'simulation_completed')
        c.job.release.set();self.wait(lambda:c.job is None)
        self.wait(lambda:c.outcome_job is None and not c.outcome_queue)
        self.assertEqual(len(c.test_outcomes),count+16)
        self.assertFalse(w.busy)

    def test_actual_fake_subprocess_protocol_timeout_and_output_bound(self):
        with tempfile.TemporaryDirectory() as folder:
            script=Path(folder)/'fake_worker.py'
            script.write_text('import json,sys\nr=json.load(sys.stdin)\nprint(json.dumps({"status":"needs_input","source":"local","reason":r["intent"],"plan":None,"metrics":{},"decision":{}}))\n')
            job=AgentWorker({'intent':'Known test text'},command=[sys.executable,str(script)],timeout_s=2.)
            values=[];errors=[];job.result.connect(values.append);job.failed.connect(errors.append)
            job.start();self.wait(lambda:not job.isRunning());self.assertEqual(errors,[])
            self.assertEqual(values[0]['reason'],'Known test text')
            script.write_text('import time\ntime.sleep(10)\n')
            job=AgentWorker({'intent':'timeout'},command=[sys.executable,str(script)],timeout_s=.15)
            errors=[];job.failed.connect(errors.append);job.start();self.wait(lambda:not job.isRunning())
            self.assertIn('timed out',errors[0])
            script.write_text('import sys\nsys.stdout.write("x"*(5*1024*1024))\n')
            job=AgentWorker({'intent':'output cap'},command=[sys.executable,str(script)],timeout_s=2.)
            errors=[];job.failed.connect(errors.append);job.start();self.wait(lambda:not job.isRunning())
            self.assertIn('output limit',errors[0])


if __name__ == '__main__':
    unittest.main()
