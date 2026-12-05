#!/usr/bin/env python3
"""Isolated shell behavior tests: temporary roots, mocked host tools, no sudo.

The production management script is NEVER executed directly. A temporary copy
has every /lib, /boot and /sys path redirected, its EUID check substituted, and
host-affecting commands supplied only by a per-test mocked PATH.
"""
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT if (ROOT/'manifest.json').is_file() else ROOT/'bundle'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


MOCK = r'''#!/usr/bin/env python3
import json,os,sys
from pathlib import Path
name=Path(sys.argv[0]).name;args=sys.argv[1:]
root=Path(os.environ['MOCK_ROOT']);state=root/'mock-state';state.mkdir(exist_ok=True)
with (root/'calls.jsonl').open('a') as f:f.write(json.dumps([name,args])+'\n')
stock=os.environ['MOCK_STOCK'];target=os.environ['MOCK_TARGET']
if name=='uname':print(os.environ['MOCK_KERNEL'])
elif name=='modinfo':
    if args[:2]==['-F','name']:print('peak_usb')
    elif args[:2]==['-F','vermagic']:print(os.environ['MOCK_MAGIC'])
    elif args and args[0]=='-k':
        print((state/'selection').read_text() if (state/'selection').exists() else (target if Path(target).exists() else stock))
    else:raise SystemExit(81)
elif name=='depmod':
    if os.environ.get('FAIL_DEPMOD_ONCE')=='1' and not (state/'depmod-failed').exists():
        (state/'depmod-failed').touch();raise SystemExit(42)
    (state/'selection').write_text(target if Path(target).exists() else stock)
elif name=='lsinitramfs':
    print('usr/lib/modules/'+os.environ['MOCK_KERNEL']+'/kernel/drivers/net/can/usb/peak_usb/peak_usb.ko')
elif name=='update-initramfs':
    initrd=Path(os.environ['MOCK_INITRD'])
    if os.environ.get('FAIL_INITRD_ONCE')=='1' and not (state/'initrd-failed').exists():
        (state/'initrd-failed').touch();initrd.write_text('partial rebuild');raise SystemExit(43)
    initrd.write_text('initrd selection: '+(state/'selection').read_text())
elif name=='mokutil':print(os.environ.get('MOCK_SECUREBOOT','SecureBoot disabled'))
else:raise SystemExit('FORBIDDEN real/runtime command: '+name)
'''


class BundleManageTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='dengo-module-bundle-test-')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.bundle = self.root/'bundle';self.bundle.mkdir()
        self.manifest = json.loads((BUNDLE/'manifest.json').read_text())
        self.kernel = self.manifest['kernel_release']
        self.stock = self.root/f'lib/modules/{self.kernel}/kernel/drivers/net/can/usb/peak_usb/peak_usb.ko'
        self.target = self.root/f'lib/modules/{self.kernel}/updates/dengo-logfix/peak_usb.ko'
        self.initrd = self.root/f'boot/initrd.img-{self.kernel}'
        self.loaded = self.root/'sys/module/peak_usb/srcversion'
        self.stock.parent.mkdir(parents=True)
        # Read-only copy of the installed file; all subsequent use is isolated.
        installed = Path(f'/lib/modules/{self.kernel}/kernel/drivers/net/can/usb/peak_usb/peak_usb.ko')
        shutil.copyfile(installed, self.stock)
        shutil.copyfile(BUNDLE/'peak_usb.ko', self.bundle/'peak_usb.ko')
        self.loaded.parent.mkdir(parents=True);self.loaded.write_text('loaded-module-must-not-change')
        self.manifest['stock_sha256'] = digest(self.stock)
        self.manifest['patched_sha256'] = digest(self.bundle/'peak_usb.ko')
        source = (BUNDLE/'manage-next-boot.sh').read_text()
        replacements = {
            '/lib/modules': str(self.root/'lib/modules'),
            '/boot/': str(self.root/'boot')+'/',
            '/sys/': str(self.root/'sys')+'/',
        }
        for before, after in replacements.items():
            source = source.replace(before, after)
        self.assertEqual(source.count('[[ "$EUID" == 0 ]]'), 1)
        source = source.replace('[[ "$EUID" == 0 ]]', '[[ "0" == 0 ]]')
        check = source
        for isolated in replacements.values():
            check = check.replace(isolated, '<isolated-root>')
        self.assertIsNone(re.search(r'/(?:lib|boot|sys)(?:/|\b)', check), check)
        self.script = self.bundle/'manage-next-boot.sh'
        self.script.write_text(source)
        self.refresh_manifest()
        self.bin = self.root/'bin';self.bin.mkdir()
        mock = self.bin/'mock-command';mock.write_text(MOCK);mock.chmod(0o755)
        mocked = ('uname','modinfo','depmod','lsinitramfs','update-initramfs','mokutil',
                  'sudo','insmod','rmmod','modprobe','reboot','shutdown','ip','systemctl')
        for name in mocked:
            (self.bin/name).symlink_to(mock)
        self.env = dict(os.environ, PATH=str(self.bin)+':/usr/bin:/bin',
                        MOCK_ROOT=str(self.root),MOCK_STOCK=str(self.stock),
                        MOCK_TARGET=str(self.target),MOCK_INITRD=str(self.initrd),
                        MOCK_KERNEL=self.kernel,MOCK_MAGIC=self.manifest['vermagic'])
        self.stock_hash = digest(self.stock)

    def refresh_manifest(self):
        (self.bundle/'manifest.json').write_text(json.dumps(self.manifest))
        rows = [f'{digest(self.bundle/name)}  {name}' for name in
                ('manifest.json','peak_usb.ko','manage-next-boot.sh')]
        (self.bundle/'SHA256SUMS').write_text('\n'.join(rows)+'\n')

    def seed_override(self):
        self.target.parent.mkdir(parents=True)
        shutil.copyfile(self.bundle/'peak_usb.ko', self.target)

    def seed_initrd(self):
        self.initrd.parent.mkdir(parents=True)
        self.initrd.write_text('original initrd')

    def invoke(self, action, **extra):
        result = subprocess.run(['/bin/bash', str(self.script), action], cwd=self.bundle,
                                env=dict(self.env, **extra),capture_output=True,text=True,timeout=20)
        self.assertEqual(digest(self.stock), self.stock_hash, 'stock module was modified')
        self.assertEqual(self.loaded.read_text(), 'loaded-module-must-not-change')
        self.assertFalse(self.target.with_suffix('.ko.tmp').exists())
        allowed = {'uname','modinfo','depmod','lsinitramfs','update-initramfs','mokutil'}
        self.assertTrue(all(row[0] in allowed for row in self.calls()), self.calls())
        return result

    def calls(self):
        path = self.root/'calls.jsonl'
        return [json.loads(row) for row in path.read_text().splitlines()] if path.exists() else []

    def selected(self):
        return (self.root/'mock-state/selection').read_text()

    def test_check_is_read_only(self):
        result = self.invoke('check')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(self.target.exists())
        self.assertNotIn('depmod', [row[0] for row in self.calls()])

    def test_checksum_mismatch_refused_before_stage(self):
        with (self.bundle/'peak_usb.ko').open('ab') as stream:stream.write(b'tamper')
        result = self.invoke('stage')
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(self.target.exists())
        self.assertNotIn('depmod', [row[0] for row in self.calls()])

    def test_unknown_override_refused(self):
        self.target.parent.mkdir(parents=True);self.target.write_bytes(b'unrelated override')
        result = self.invoke('stage')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.target.read_bytes(), b'unrelated override')
        self.assertNotIn('depmod', [row[0] for row in self.calls()])

    def test_symlink_override_refused(self):
        self.target.parent.mkdir(parents=True);self.target.symlink_to(self.bundle/'peak_usb.ko')
        result = self.invoke('rollback')
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue(self.target.is_symlink())

    def test_stage_then_rollback_and_initrd(self):
        self.seed_initrd()
        stage = self.invoke('stage')
        self.assertEqual(stage.returncode, 0, stage.stderr)
        self.assertEqual(digest(self.target), self.manifest['patched_sha256'])
        self.assertEqual(self.selected(), str(self.target))
        self.assertEqual(self.initrd.read_text(), 'initrd selection: '+str(self.target))
        undo = self.invoke('rollback')
        self.assertEqual(undo.returncode, 0, undo.stderr)
        self.assertFalse(self.target.exists())
        self.assertEqual(self.selected(), str(self.stock))
        self.assertEqual(self.initrd.read_text(), 'initrd selection: '+str(self.stock))

    def test_failed_stage_depmod_restores_stock(self):
        result = self.invoke('stage', FAIL_DEPMOD_ONCE='1')
        self.assertEqual(result.returncode, 42)
        self.assertFalse(self.target.exists())
        self.assertEqual(self.selected(), str(self.stock))

    def test_failed_stage_initrd_restores_stock(self):
        self.seed_initrd()
        result = self.invoke('stage', FAIL_INITRD_ONCE='1')
        self.assertEqual(result.returncode, 43)
        self.assertFalse(self.target.exists())
        self.assertEqual(self.selected(), str(self.stock))
        self.assertEqual(self.initrd.read_text(), 'initrd selection: '+str(self.stock))

    def test_failed_rollback_depmod_restores_override(self):
        self.seed_override()
        result = self.invoke('rollback', FAIL_DEPMOD_ONCE='1')
        self.assertEqual(result.returncode, 42)
        self.assertEqual(digest(self.target), self.manifest['patched_sha256'])
        self.assertEqual(self.selected(), str(self.target))

    def test_failed_rollback_initrd_restores_override(self):
        self.seed_override();self.seed_initrd()
        result = self.invoke('rollback', FAIL_INITRD_ONCE='1')
        self.assertEqual(result.returncode, 43)
        self.assertEqual(digest(self.target), self.manifest['patched_sha256'])
        self.assertEqual(self.selected(), str(self.target))
        self.assertEqual(self.initrd.read_text(), 'initrd selection: '+str(self.target))

    def test_secureboot_enabled_refuses_stage(self):
        (self.root/'sys/firmware/efi').mkdir(parents=True)
        result = self.invoke('stage', MOCK_SECUREBOOT='SecureBoot enabled')
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(self.target.exists())
        self.assertNotIn('depmod', [row[0] for row in self.calls()])


if __name__ == '__main__':
    unittest.main(verbosity=2)
