"""Service-PATH regression checks with temporary files and fake subprocesses."""
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import codex_twin_planner as planner
import codex_recovery_selector as selector
from test_codex_twin_planner import FakeProcess as PlannerProcess
from test_codex_recovery_selector import FakeProcess as SelectorProcess, Clock, request
from test_twin_motion_plan import snapshot


class ExecutableResolutionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.home = Path(self.tmp.name)
        self.cli = self.home/'.local/bin/codex'
        self.cli.parent.mkdir(parents=True)
        self.cli.write_text('# offline fixture, never executed\n')
        self.cli.chmod(0o755)
        self.environment = patch.dict(os.environ, dict(HOME=str(self.home),
            PATH='/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin',
            CODEX_HOME='fixture-must-not-be-copied'), clear=True)
        self.environment.start(); self.addCleanup(self.environment.stop)

    def test_minimal_service_path_uses_user_standalone_entrypoint(self):
        with patch.object(planner.shutil, 'which', return_value=None) as which:
            self.assertEqual(planner.resolve_executable(), str(self.cli))
        which.assert_called_once_with('codex')
        self.assertEqual(os.environ['HOME'], str(self.home))
        self.assertEqual(os.environ['CODEX_HOME'], 'fixture-must-not-be-copied')

    def test_path_takes_precedence_and_explicit_path_or_name_is_checked(self):
        other = self.home/'other-codex';other.write_text('offline fixture');other.chmod(0o755)
        with patch.object(planner.shutil, 'which', return_value=str(other)) as which:
            self.assertEqual(planner.resolve_executable(), str(other))
            self.assertEqual(planner.resolve_executable(self.cli), str(self.cli))
            self.assertEqual(planner.resolve_executable('selected-codex'), str(other))
        self.assertEqual(which.call_args.args, ('selected-codex',))

    def test_bad_explicit_path_does_not_silently_select_a_different_cli(self):
        self.assertIsNone(planner.resolve_executable(self.home/'missing'))
        with patch.object(planner.shutil, 'which', return_value=None):
            self.assertIsNone(planner.resolve_executable('missing-codex'))

    def test_fallback_must_be_executable_file_not_directory_or_broken_link(self):
        with patch.object(planner.shutil, 'which', return_value=None):
            self.cli.chmod(0o644)
            self.assertIsNone(planner.resolve_executable())
            self.cli.unlink(); self.cli.mkdir()
            self.assertIsNone(planner.resolve_executable())
            self.cli.rmdir(); self.cli.symlink_to(self.home/'missing')
            self.assertIsNone(planner.resolve_executable())

    def test_standalone_symlink_is_resolved_to_executable_release(self):
        binary = self.home/'standalone/bin/codex';binary.parent.mkdir(parents=True)
        self.cli.rename(binary);self.cli.symlink_to(binary)
        with patch.object(planner.shutil, 'which', return_value=None):
            self.assertEqual(planner.resolve_executable(), str(binary))

    def test_both_callers_launch_fallback_without_changing_login_environment(self):
        for caller in ('planner', 'selector'):
            with self.subTest(caller=caller):
                instances = []
                def factory(*args, **kwargs):
                    cls = PlannerProcess if caller == 'planner' else SelectorProcess
                    proc = cls(*args, **kwargs);instances.append(proc);return proc
                with patch.object(planner.shutil, 'which', return_value=None):
                    if caller == 'planner':
                        unused, metadata, unused_state = planner.request_proposal('邀请', snapshot(),
                            self.home/'audit', popen_factory=factory)
                        self.assertTrue(metadata['completed'])
                    else:
                        unused, metadata = selector.request_selection(request(), clock=Clock(),
                            popen_factory=factory)
                        self.assertTrue(metadata['accepted'])
                self.assertEqual(len(instances), 1)
                self.assertEqual(instances[0].command[0], str(self.cli))
                self.assertEqual(instances[0].kwargs['env']['HOME'], str(self.home))
                self.assertEqual(instances[0].kwargs['env']['PATH'], os.environ['PATH'])
                self.assertNotIn('CODEX_HOME', instances[0].kwargs['env'])
                self.assertFalse(instances[0].kwargs['shell'])
                self.assertEqual(os.environ['CODEX_HOME'], 'fixture-must-not-be-copied')

    def test_missing_cli_diagnostic_identifies_service_search_failure(self):
        self.cli.unlink()
        with patch.object(planner.shutil, 'which', return_value=None):
            with self.assertRaisesRegex(RuntimeError, 'service PATH'):
                planner.request_proposal('邀请', snapshot(), self.home/'audit', popen_factory=PlannerProcess)
            decision, metadata = selector.request_selection(request(), clock=Clock(), popen_factory=SelectorProcess)
            self.assertEqual(decision['candidate_id'], 'hold')
            self.assertFalse(metadata['accepted'])
            self.assertIn('service PATH', metadata['rejection_reason'])


if __name__ == '__main__':
    unittest.main()
