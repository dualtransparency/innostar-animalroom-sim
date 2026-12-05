"""Pinned vendored scene identity, cache invalidation and Gitfile planning."""
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
import animalroom_provenance as provenance
import animalroom_mission as mission
from animalroom_scene import _read_revision, scenario_resources


class VendoredProvenanceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.base = Path(self.temp.name)
        self.repo = self.base/'vendor'
        self.repo.mkdir()
        self.scene = dict(bounds=[-2., -2., 2., 2.], robot_spawn=[0., 0., 0.],
                          boxes=[], doors=[], rooms=[], inspection_targets=[])
        self.document = self.make_vendor(self.repo)
        provenance._VERIFIED.clear()

    def make_vendor(self, folder):
        files = {}
        for name in provenance.REQUIRED_FILES:
            target = folder/name
            target.parent.mkdir(parents=True, exist_ok=True)
            raw = json.dumps(self.scene).encode() if name.endswith('.json') else b'original source\n'
            target.write_bytes(raw)
            files[name] = hashlib.sha256(raw).hexdigest()
        doc = dict(schema_version=1, repository=provenance.REPOSITORY,
                   commit=provenance.EXPECTED_COMMIT, files=files)
        (folder/provenance.MANIFEST_NAME).write_text(json.dumps(doc))
        return doc

    def write_manifest(self):
        (self.repo/provenance.MANIFEST_NAME).write_text(json.dumps(self.document))

    def test_valid_vendor_keeps_original_revision_and_resource_paths(self):
        self.assertEqual(_read_revision(self.repo), provenance.EXPECTED_COMMIT)
        for name in ('dog', 'monkey'):
            value = scenario_resources(name, repository=self.repo)
            self.assertEqual(value['revision'], provenance.EXPECTED_COMMIT)
            self.assertEqual(value['repository'], self.repo)
            self.assertTrue(value['environment'].is_file())
        self.assertFalse((self.repo/'.git').exists())

    def test_repeated_reads_cache_hashes_not_source_identity(self):
        with patch.object(provenance, '_sha256_file', wraps=provenance._sha256_file) as hashing:
            provenance.read_revision(self.repo)
            expected_calls = hashing.call_count
            self.assertEqual(expected_calls, len(self.document['files']))
            for _ in range(8):
                provenance.read_revision(self.repo)
            self.assertEqual(hashing.call_count, expected_calls)
            path = self.repo/'sim/agents.py'
            before = path.stat()
            path.write_bytes(b'changed! source\n')  # Same byte count; mtime is restored below.
            self.assertEqual(path.stat().st_size, before.st_size)
            os.utime(path, ns=(before.st_atime_ns, before.st_mtime_ns))
            with self.assertRaisesRegex(ValueError, 'hash mismatch'):
                provenance.read_revision(self.repo)

    def test_inode_replacement_invalidates_cache(self):
        provenance.read_revision(self.repo)
        path = self.repo/'sim/agents.py'
        replacement = self.base/'replacement'
        replacement.write_bytes(b'altered source\n')
        replacement.replace(path)
        with self.assertRaisesRegex(ValueError, 'hash mismatch'):
            provenance.read_revision(self.repo)

    def test_missing_source_does_not_reuse_verified_cache(self):
        provenance.read_revision(self.repo)
        (self.repo/'sim/animal_motion.py').unlink()
        with self.assertRaises(OSError):
            provenance.read_revision(self.repo)

    def test_unpinned_manifest_identity_is_rejected(self):
        for key, bad in (('repository', 'https://example.invalid/scene.git'),
                         ('commit', '0'*40), ('schema_version', 2), ('schema_version', True)):
            with self.subTest(key=key, value=bad):
                old = self.document[key]
                self.document[key] = bad
                self.write_manifest()
                with self.assertRaisesRegex(ValueError, 'identity'):
                    provenance.read_revision(self.repo)
                self.document[key] = old

    def test_empty_or_incomplete_manifest_does_not_claim_verified_identity(self):
        self.document['files'].pop('sim/agents.py')
        self.write_manifest()
        with self.assertRaisesRegex(ValueError, 'required runtime'):
            provenance.read_revision(self.repo)

    def test_unsafe_paths_and_invalid_digests_are_rejected(self):
        for name in ('.', '../outside', '/tmp/outside', 'assets/../outside', 'assets//scene.json',
                     'assets/./extra', 'assets\\extra', '.git/HEAD', provenance.MANIFEST_NAME):
            with self.subTest(path=name):
                self.document['files'][name] = '0'*64
                self.write_manifest()
                with self.assertRaises(ValueError):
                    provenance.read_revision(self.repo)
                self.document['files'].pop(name)
        self.document['files']['sim/agents.py'] = 'bad hash'
        self.write_manifest()
        with self.assertRaisesRegex(ValueError, 'SHA-256'):
            provenance.read_revision(self.repo)

    def test_file_and_parent_symlinks_rejected_even_after_cache_hit(self):
        provenance.read_revision(self.repo)
        path = self.repo/'assets/scene.json'
        saved = self.base/'saved_scene.json'
        path.rename(saved)
        path.symlink_to(saved)
        with self.assertRaisesRegex(ValueError, 'symlink'):
            provenance.read_revision(self.repo)
        path.unlink()
        saved.rename(path)
        assets = self.repo/'assets'
        moved = self.base/'saved_assets'
        assets.rename(moved)
        assets.symlink_to(moved, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, 'symlink'):
            provenance.read_revision(self.repo)

    def test_root_and_manifest_symlinks_rejected(self):
        link = self.base/'alias'
        link.symlink_to(self.repo, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, 'real directory'):
            provenance.read_revision(link)
        marker = self.repo/provenance.MANIFEST_NAME
        saved = self.base/'marker'
        marker.rename(saved)
        marker.symlink_to(saved)
        with self.assertRaisesRegex(ValueError, 'symlink'):
            provenance.read_revision(self.repo)

    def test_vendor_git_metadata_cannot_bypass_hash_verification(self):
        (self.repo/'.git').mkdir()
        (self.repo/'.git/HEAD').write_text(provenance.EXPECTED_COMMIT)
        with self.assertRaisesRegex(ValueError, 'Git metadata'):
            provenance.read_revision(self.repo)

    def test_duplicate_manifest_key_is_rejected(self):
        marker = self.repo/provenance.MANIFEST_NAME
        text = marker.read_text().replace('"schema_version": 1', '"schema_version": 1, "schema_version": 1')
        marker.write_text(text)
        with self.assertRaisesRegex(ValueError, 'Duplicate'):
            provenance.read_revision(self.repo)

    def test_cache_has_bounded_checkout_count(self):
        for index in range(provenance._CACHE_LIMIT+3):
            folder = self.base/str(index)
            folder.mkdir()
            self.make_vendor(folder)
            provenance.read_revision(folder)
        self.assertEqual(len(provenance._VERIFIED), provenance._CACHE_LIMIT)

    def test_mission_projection_uses_verified_vendor_and_rejects_tampering(self):
        with patch.object(mission, 'UPSTREAM', self.repo):
            scene, digest = mission._load_scene('dog')
            self.assertEqual(scene['bounds'], self.scene['bounds'])
            path = self.repo/'assets/dogroom/scene.json'
            self.assertEqual(digest, hashlib.sha256(path.read_bytes()).hexdigest())
            path.write_text(json.dumps(dict(self.scene, robot_spawn=[1., 0., 0.])))
            with self.assertRaisesRegex(ValueError, 'hash mismatch'):
                mission._load_scene('dog')

    def test_mission_projection_accepts_gitfile_with_pinned_revision(self):
        (self.repo/provenance.MANIFEST_NAME).unlink()
        metadata = self.base/'metadata'
        metadata.mkdir()
        (metadata/'HEAD').write_text(provenance.EXPECTED_COMMIT)
        (self.repo/'.git').write_text('gitdir: ../metadata\n')
        with patch.object(mission, 'UPSTREAM', self.repo):
            scene, _ = mission._load_scene('dog')
            self.assertEqual(scene['robot_spawn'], self.scene['robot_spawn'])
            (metadata/'HEAD').write_text('0'*40)
            with self.assertRaisesRegex(ValueError, 'revision'):
                mission._load_scene('dog')


if __name__ == '__main__':
    unittest.main()
