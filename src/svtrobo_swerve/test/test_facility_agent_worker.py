"""Worker degraded-memory path stays local and makes no provider request."""
import contextlib
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from facility_agent_worker import main

class WorkerTests(unittest.TestCase):
    def run_without_memory(self,request):
        output=io.StringIO()
        with patch('sys.stdin',SimpleNamespace(buffer=io.BytesIO(json.dumps(request).encode()))), \
             patch('facility_agent_memory.AgentMemory',side_effect=PermissionError('fixture')), \
             patch('facility_agent_cloud.CloudReasoner',side_effect=AssertionError('No cloud in degraded-memory mode')), \
             contextlib.redirect_stdout(output):
            main()
        return json.loads(output.getvalue())

    def test_exact_goal_works_without_memory_database(self):
        result=self.run_without_memory({'scenario':'dog','intent':'inspect OBS-1308-L-U-1','context':{}})
        self.assertEqual(result['status'],'planned');self.assertEqual(result['source'],'local')
        self.assertFalse(result['metrics']['cloud_called']);self.assertIn('memory_warning',result)

    def test_semantic_goal_cannot_bypass_persistent_budget_failure(self):
        result=self.run_without_memory({'scenario':'dog','intent':'Choose a useful cage','context':{}})
        self.assertEqual(result['status'],'needs_input');self.assertIsNone(result['plan'])
        self.assertFalse(result['physical_execution_performed'])

    def test_outcome_write_failure_does_not_claim_recorded(self):
        result=self.run_without_memory({'operation':'record_outcome','task_id':'a'*32,'state':'cancelled','summary':'fixture'})
        self.assertEqual(result['status'],'not_found')

if __name__=='__main__':unittest.main()
