"""Pinned checkout identity tests without native MuJoCo, Git or network calls."""
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from animalroom_scene import _read_revision, scenario_resources, EXPECTED_COMMIT


class GitLayoutTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);self.repo=self.root/'checkout';self.repo.mkdir()

    def metadata(self, location):
        location.mkdir(parents=True);return location

    def test_ordinary_detached_clone(self):
        git=self.metadata(self.repo/'.git');(git/'HEAD').write_text(EXPECTED_COMMIT+'\n')
        self.assertEqual(_read_revision(self.repo),EXPECTED_COMMIT)

    def test_relative_submodule_pointer(self):
        git=self.metadata(self.root/'.git/modules/check')
        (self.repo/'.git').write_text('gitdir: ../.git/modules/check\n')
        (git/'HEAD').write_text(EXPECTED_COMMIT+'\n')
        self.assertEqual(_read_revision(self.repo),EXPECTED_COMMIT)

    def test_absolute_submodule_pointer_and_loose_ref(self):
        git=self.metadata(self.root/'metadata');(git/'refs/heads').mkdir(parents=True)
        (self.repo/'.git').write_text('gitdir: '+str(git)+'\n')
        (git/'HEAD').write_text('ref: refs/heads/main\n')
        (git/'refs/heads/main').write_text(EXPECTED_COMMIT+'\n')
        self.assertEqual(_read_revision(self.repo),EXPECTED_COMMIT)

    def test_packed_ref(self):
        git=self.metadata(self.repo/'.git');(git/'HEAD').write_text('ref: refs/heads/main\n')
        (git/'packed-refs').write_text('# pack-refs\n'+EXPECTED_COMMIT+' refs/heads/main\n^'+'0'*40+'\n')
        self.assertEqual(_read_revision(self.repo),EXPECTED_COMMIT)

    def test_worktree_common_ref_directory(self):
        git=self.metadata(self.root/'metadata/worktrees/test')
        (self.repo/'.git').write_text('gitdir: '+str(git)+'\n')
        (git/'HEAD').write_text('ref: refs/heads/main\n');(git/'commondir').write_text('../..\n')
        (self.root/'metadata/packed-refs').write_text(EXPECTED_COMMIT+' refs/heads/main\n')
        self.assertEqual(_read_revision(self.repo),EXPECTED_COMMIT)

    def test_bad_pointer_and_commit_rejected(self):
        for value in ('../somewhere','gitdir: \n','gitdir: /tmp\nextra'):
            (self.repo/'.git').write_text(value)
            with self.assertRaises(ValueError):_read_revision(self.repo)
        (self.repo/'.git').unlink();git=self.metadata(self.repo/'.git')
        for value in ('badcommit','ref: refs/../../secret','ref: refs\\heads\\main'):
            (git/'HEAD').write_text(value)
            with self.assertRaises(ValueError):_read_revision(self.repo)

    def test_unpinned_checkout_still_rejected(self):
        git=self.metadata(self.root/'metadata');(self.repo/'.git').write_text('gitdir: '+str(git))
        (git/'HEAD').write_text('0'*40)
        with self.assertRaisesRegex(ValueError,'revision changed'):
            scenario_resources('dog',repository=self.repo)


if __name__=='__main__':unittest.main()
