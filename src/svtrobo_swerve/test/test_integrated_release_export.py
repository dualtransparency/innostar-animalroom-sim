"""Offline integrated-source exports, including pinned scene bytes, without Git/network."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import animalroom_provenance as provenance
import export_stable_snapshot as exporter
import restore_release_dependencies as restore


class IntegratedExportTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.base=Path(self.temp.name)
        self.root=self.base/'source'
        self.root.mkdir()

    def put(self, name, content=b'fixture\n'):
        path=self.root/name
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_bytes(content)
        return path

    def vendor(self):
        prefix=Path(exporter.UPSTREAM['path'])
        files={name:b'fixture\n' for name in provenance.REQUIRED_FILES}
        files.update({'README.md':b'Pinned original scene readme\n',
                      '.gitignore':b'artifacts/\n',
                      'robot/vendor/aloha/assets/tablelegs.obj':b'v 0 0 0\n',
                      'scripts/example.py':b'print("keep source bytes")\r\n'})
        for name,content in files.items():
            self.put(prefix/name,content)
        manifest=dict(schema_version=1,repository=provenance.REPOSITORY,
                      commit=provenance.EXPECTED_COMMIT,
                      files={name:hashlib.sha256(content).hexdigest() for name,content in files.items()})
        self.put(prefix/provenance.MANIFEST_NAME,(json.dumps(manifest)+'\n').encode())
        return self.root/prefix

    def export_fixture(self, destination):
        with patch.object(exporter,'ROOT',self.root), \
                patch.object(exporter.subprocess,'check_output',return_value='f'*40+'\n'), \
                patch.object(restore.subprocess,'run',side_effect=AssertionError('no child process')), \
                patch.object(restore.urllib.request,'urlopen',side_effect=AssertionError('no network')):
            return exporter.export(destination)

    def test_vendor_export_preserves_both_projects_and_has_no_self_submodule(self):
        self.vendor()
        self.put('README.md',b'Integrated user-owned project\n')
        self.put('docs/release_README.md',b'Older Dengo-only readme\n')
        self.put('docs/vendor_chassis_README.md',b'Original chassis docs\n')
        self.put('.gitignore',b'artifacts/\n')
        for name in ('sim/patrol.py','robot/robot.xml','config/rooms.json','tests/test_original.py',
                     'examples/compose_robot.py','.github/workflows/test.yml','Makefile',
                     'NOTICE.md','requirements.txt','requirements-build.txt','constraints.txt',
                     'scripts/current.py','src/current.py'):
            self.put(name)
        self.put('src/local.key',b'must not export')
        self.put('config/.env',b'must not export')
        self.put('sim/__pycache__/local.pyc',b'must not export')
        self.put('external/tiny1c_sdk/libiruvc.so',b'optional binary')
        self.put('robot/vendor/aloha/assets/tablelegs.obj',b'v 0 0 0\n')
        self.put('2DOFMotors/firmware/compiled.obj',b'compiled object')
        password=self.put(exporter.PASSWORD_FILE,b'PASSWORD: "local-secret"\n')
        target=self.base/'export'
        report=self.export_fixture(target)
        self.assertEqual(report['submodules'],[])
        self.assertEqual(report['vendored_dependencies'][0]['commit'],provenance.EXPECTED_COMMIT)
        self.assertFalse((target/'.gitmodules').exists())
        self.assertTrue((target/'robot/vendor/aloha/assets/tablelegs.obj').is_file())
        self.assertFalse((target/'2DOFMotors/firmware/compiled.obj').exists())
        self.assertEqual((target/'README.md').read_bytes(),b'Integrated user-owned project\n')
        for name in ('sim/patrol.py','robot/robot.xml','config/rooms.json','tests/test_original.py',
                     'examples/compose_robot.py','.github/workflows/test.yml','Makefile',
                     'NOTICE.md','requirements.txt','requirements-build.txt','constraints.txt',
                     'scripts/current.py','src/current.py'):
            self.assertTrue((target/name).is_file(),name)
        for name in ('src/local.key','config/.env','sim/__pycache__/local.pyc',
                     'external/tiny1c_sdk/libiruvc.so'):
            self.assertFalse((target/name).exists(),name)
        source_vendor=self.root/exporter.UPSTREAM['path']
        dest_vendor=target/exporter.UPSTREAM['path']
        self.assertEqual(provenance.verify_vendored(dest_vendor),provenance.verify_vendored(source_vendor))
        self.assertEqual((dest_vendor/'scripts/example.py').read_bytes(),b'print("keep source bytes")\r\n')
        self.assertIn('local-secret',password.read_text())
        self.assertNotIn('local-secret',(target/exporter.PASSWORD_FILE).read_text())
        for entry in report['files']:
            self.assertEqual(exporter.digest(target/entry['path']),entry['sha256'])

    def test_legacy_export_retains_original_submodule_and_release_readme(self):
        self.put('README.md',b'Vendor README\n')
        self.put('docs/release_README.md',b'Dengo release\n')
        target=self.base/'legacy-export'
        report=self.export_fixture(target)
        self.assertEqual(report['submodules'],[exporter.UPSTREAM])
        self.assertEqual(report['vendored_dependencies'],[])
        self.assertIn(exporter.UPSTREAM['url'],(target/'.gitmodules').read_text())
        self.assertEqual((target/'README.md').read_bytes(),b'Dengo release\n')

    def test_changed_vendor_fails_before_creating_export(self):
        repo=self.vendor()
        (repo/'sim/animal_motion.py').write_text('changed\n')
        target=self.base/'invalid-export'
        with self.assertRaisesRegex(ValueError,'hash mismatch'):
            self.export_fixture(target)
        self.assertFalse(target.exists())

    def test_valid_vendor_fetch_is_read_only_without_git_or_network(self):
        repo=self.vendor()
        before={str(p.relative_to(repo)):p.read_bytes() for p in repo.rglob('*') if p.is_file()}
        with patch.object(restore.subprocess,'run',side_effect=AssertionError('no process')), \
                patch.object(restore.urllib.request,'urlopen',side_effect=AssertionError('no network')):
            restore.fetch_animalroom(self.root)
            state=restore.check(self.root)['animalroom']
        self.assertTrue(state['available'])
        self.assertEqual(state['storage'],'vendored')
        self.assertIsNone(state['restore_command'])
        self.assertEqual(before,{str(p.relative_to(repo)):p.read_bytes() for p in repo.rglob('*') if p.is_file()})

    def test_invalid_vendor_fetch_never_replaces_local_sources(self):
        repo=self.vendor()
        path=repo/'sim/animal_motion.py'
        path.write_bytes(b'local changes\n')
        with patch.object(restore.subprocess,'run',side_effect=AssertionError('no process')), \
                patch.object(restore.urllib.request,'urlopen',side_effect=AssertionError('no network')):
            with self.assertRaisesRegex(ValueError,'hash mismatch'):
                restore.fetch_animalroom(self.root)
        self.assertEqual(path.read_bytes(),b'local changes\n')


if __name__=='__main__':unittest.main()
