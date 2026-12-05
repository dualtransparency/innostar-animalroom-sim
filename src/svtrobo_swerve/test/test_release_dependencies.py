"""Release restore utilities with fake metadata and in-memory network fixtures."""
import contextlib
import hashlib
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import restore_release_dependencies as restore


class DependenciesTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup);self.root=Path(self.temp.name)

    def test_default_check_has_no_network_process_or_filesystem_mutation(self):
        before=list(self.root.rglob('*'))
        with patch.object(restore.subprocess,'run',side_effect=AssertionError('process')),patch.object(restore.urllib.request,'urlopen',side_effect=AssertionError('network')):
            with contextlib.redirect_stdout(io.StringIO()):code=restore.main(['--root',str(self.root)])
        self.assertEqual(code,1);self.assertEqual(before,list(self.root.rglob('*')))

    def test_explicit_download_pins_hash_and_is_idempotent(self):
        content=b'fixture binary';digest=hashlib.sha256(content).hexdigest();path=self.root/'lib.so';calls=[]
        def open_fake(url,timeout):calls.append(url);return io.BytesIO(content)
        restore._download_verified('https://fixture.invalid/sdk',path,digest,opener=open_fake)
        self.assertEqual(path.read_bytes(),content)
        restore._download_verified('https://fixture.invalid/sdk',path,digest,opener=lambda *a,**k:self.fail('no duplicate download'))
        self.assertEqual(len(calls),1)

    def test_corrupt_download_leaves_no_library_or_tempfile(self):
        path=self.root/'lib.so'
        with self.assertRaisesRegex(ValueError,'hash'):
            restore._download_verified('https://fixture.invalid/sdk',path,'0'*64,opener=lambda *a,**k:io.BytesIO(b'bad'))
        self.assertEqual(list(self.root.iterdir()),[])

    def test_existing_different_sdk_is_not_overwritten(self):
        path=self.root/'lib.so';path.write_bytes(b'preserve')
        with self.assertRaisesRegex(ValueError,'Existing SDK'):
            restore._download_verified('https://fixture.invalid/sdk',path,'0'*64,opener=lambda *a,**k:self.fail('must not fetch'))
        self.assertEqual(path.read_bytes(),b'preserve')

    def test_existing_unpinned_checkout_is_not_modified(self):
        repo=self.root/'external/innostar-animalroom-sim';(repo/'.git').mkdir(parents=True)
        (repo/'.git/HEAD').write_text('0'*40)
        with patch.object(restore.subprocess,'run',side_effect=AssertionError('process')):
            with self.assertRaisesRegex(ValueError,'differs from the pin'):restore.fetch_animalroom(self.root)
        self.assertEqual((repo/'.git/HEAD').read_text(),'0'*40)

    def test_dependency_symlink_cannot_write_outside_checkout(self):
        with tempfile.TemporaryDirectory() as other:
            (self.root/'external').symlink_to(other,target_is_directory=True)
            with self.assertRaisesRegex(ValueError,'outside'):restore.fetch_animalroom(self.root)


if __name__=='__main__':unittest.main()
